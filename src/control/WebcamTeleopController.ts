import { CONTROL_HZ } from '../sim/YamSimulator';
import { clampToArmWorkspace } from '../teleop/WristRetargeter';
import type { ControlCommand, Controller, SimState, Vec3 } from './types';
import type { YamIK } from './YamIK';

export interface TeleopControllerStatus {
  mode: 'holding' | 'active' | 'stale';
  clamped: boolean;
  ikErrorMm: number;
  clampedTarget: Vec3 | null;
  activeTarget: Vec3 | null;
  jumpTestActive: boolean;
}

const GRIPPER_OPEN = 0.037;
const MAX_TARGET_SPEED_MPS = 0.35; // m/s Cartesian target speed cap
const MAX_TARGET_STEP_M = MAX_TARGET_SPEED_MPS / CONTROL_HZ;
const MAX_JOINT_STEP_PER_TICK = 1.8 / CONTROL_HZ; // rad per 20 Hz tick
const MAX_ACCEPTABLE_IK_ERR_M = 0.025;
const TARGET_STALE_MS = 500;
const JUMP_TEST_DURATION_MS = 1400;

function clamp(v: number, min: number, max: number): number {
  return Math.min(Math.max(v, min), max);
}

function dist3(a: Vec3, b: Vec3): number {
  return Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
}

export class WebcamTeleopController implements Controller {
  public readonly name = 'webcam-teleop';
  private readonly ik: YamIK;

  private commandedJoints: number[];
  private gripperTarget: number;

  private rawTarget: Vec3 | null = null;
  private hasTarget = false;
  private lastTargetAtMs = 0;

  private clampedTarget: Vec3 | null = null;
  private activeTarget: Vec3 | null = null;
  private wasClamped = false;
  private lastIkErrorMm = 0;
  private mode: 'holding' | 'active' | 'stale' = 'holding';

  private jumpTestUntilMs = 0;
  private jumpTestToggle = false;
  private jumpTestTarget: Vec3 = [0.95, 0.85, -0.5];

  constructor(ik: YamIK, initialCommand: ControlCommand) {
    this.ik = ik;
    this.commandedJoints = [...initialCommand.jointTargets];
    this.gripperTarget = initialCommand.gripperTarget;
  }

  public setHoldCommand(command: ControlCommand): void {
    this.commandedJoints = [...command.jointTargets];
    this.gripperTarget = command.gripperTarget;
    this.activeTarget = null;
    this.jumpTestUntilMs = 0;
    this.mode = 'holding';
  }

  public holdFromState(state: SimState): void {
    this.commandedJoints = [...state.jointPositions];
    this.gripperTarget = state.gripperPosition;
    this.activeTarget = null;
    this.jumpTestUntilMs = 0;
    this.mode = 'holding';
  }

  public setTarget(targetPos: Vec3, timestampMs = performance.now()): void {
    this.rawTarget = [targetPos[0], targetPos[1], targetPos[2]];
    this.hasTarget = true;
    this.lastTargetAtMs = timestampMs;
  }

  public clearTarget(): void {
    this.hasTarget = false;
    this.rawTarget = null;
    this.activeTarget = null;
    this.clampedTarget = null;
    this.wasClamped = false;
    this.mode = 'holding';
  }

  public triggerJumpTest(): void {
    this.jumpTestToggle = !this.jumpTestToggle;
    // Deliberately extreme out-of-bounds coordinates on opposite sides of the table
    this.jumpTestTarget = this.jumpTestToggle
      ? [0.95, 0.85, -0.5]
      : [-0.5, -0.9, 0.9];
    this.jumpTestUntilMs = performance.now() + JUMP_TEST_DURATION_MS;
  }

  public getStatus(): TeleopControllerStatus {
    return {
      mode: this.mode,
      clamped: this.wasClamped,
      ikErrorMm: this.lastIkErrorMm,
      clampedTarget: this.clampedTarget ? [...this.clampedTarget] : null,
      activeTarget: this.activeTarget ? [...this.activeTarget] : null,
      jumpTestActive: performance.now() < this.jumpTestUntilMs,
    };
  }

  public compute(state: SimState): ControlCommand {
    const nowMs = performance.now();
    const jumpTestActive = nowMs < this.jumpTestUntilMs;

    if (!jumpTestActive && (!this.hasTarget || !this.rawTarget)) {
      this.mode = 'holding';
      this.activeTarget = null;
      this.clampedTarget = null;
      this.wasClamped = false;
      return {
        jointTargets: [...this.commandedJoints],
        gripperTarget: this.gripperTarget,
      };
    }

    if (!jumpTestActive && nowMs - this.lastTargetAtMs > TARGET_STALE_MS) {
      this.mode = 'stale';
      this.activeTarget = null;
      return {
        jointTargets: [...this.commandedJoints],
        gripperTarget: this.gripperTarget,
      };
    }

    const desiredRaw: Vec3 = jumpTestActive
      ? this.jumpTestTarget
      : this.rawTarget!;
    const clamped = clampToArmWorkspace(desiredRaw);
    this.wasClamped = dist3(desiredRaw, clamped) > 1e-4;
    this.clampedTarget = clamped;
    this.mode = 'active';
    this.gripperTarget = GRIPPER_OPEN;

    // Seed rate-limited goal from current TCP so resuming never snaps
    if (!this.activeTarget) {
      this.activeTarget = clampToArmWorkspace(state.eePosition);
    }

    const dx = clamped[0] - this.activeTarget[0];
    const dy = clamped[1] - this.activeTarget[1];
    const dz = clamped[2] - this.activeTarget[2];
    const dist = Math.hypot(dx, dy, dz);
    if (dist > MAX_TARGET_STEP_M && dist > 1e-6) {
      const scale = MAX_TARGET_STEP_M / dist;
      this.activeTarget = [
        this.activeTarget[0] + dx * scale,
        this.activeTarget[1] + dy * scale,
        this.activeTarget[2] + dz * scale,
      ];
    } else {
      this.activeTarget = [...clamped];
    }

    let sol = this.ik.solve(this.activeTarget, {
      initialJoints: this.commandedJoints,
      preferredJoint6: 0,
      maxIterations: 50,
    });
    if (sol.posError > 0.02) {
      sol = this.ik.solve(this.activeTarget, {
        initialJoints: this.commandedJoints,
        preferredJoint6: 0,
        maxIterations: 120,
      });
    }

    this.lastIkErrorMm = sol.posError * 1000;

    if (sol.posError <= MAX_ACCEPTABLE_IK_ERR_M) {
      for (let i = 0; i < 6; i++) {
        const diff = sol.joints[i] - this.commandedJoints[i];
        this.commandedJoints[i] += clamp(
          diff,
          -MAX_JOINT_STEP_PER_TICK,
          MAX_JOINT_STEP_PER_TICK
        );
      }
    }

    return {
      jointTargets: [...this.commandedJoints],
      gripperTarget: this.gripperTarget,
    };
  }
}