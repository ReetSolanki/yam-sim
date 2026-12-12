import type { ControlCommand, Controller, SimState, Vec3 } from './types';
import { computeDownwardTiltDeg, YamIK } from './YamIK';
import { CONTROL_HZ } from '../sim/YamSimulator';
import { validateCubePlacement } from '../sim/workspace';

export type PickPlaceState =
  | 'IDLE'
  | 'OPEN_GRIPPER'
  | 'APPROACH_CUBE'
  | 'DESCEND_TO_CUBE'
  | 'RECOVER_RETREAT'
  | 'CLOSE_GRIPPER'
  | 'LIFT_CUBE'
  | 'MOVE_TO_BIN'
  | 'LOWER_TO_BIN'
  | 'OPEN_TO_RELEASE'
  | 'RETREAT_FROM_BIN'
  | 'RETURN_HOME'
  | 'DONE'
  | 'TIMEOUT';

export interface GraspMetrics {
  maxSlipMm: number;
  maxDownwardSlipMm: number;
  droppedDuringCarry: boolean;
}

export interface PickPlaceStatus {
  state: PickPlaceState;
  stateElapsedS: number;
  stateTimeoutS: number;
  totalElapsedS: number;
  failureReason: string | null;
  grasp: GraspMetrics;
}

const STATE_TIMEOUTS_S: Record<PickPlaceState, number> = {
  IDLE: 0,
  OPEN_GRIPPER: 1.5,
  APPROACH_CUBE: 4.5,
  DESCEND_TO_CUBE: 3.5,
  RECOVER_RETREAT: 2.5,
  CLOSE_GRIPPER: 1.8,
  LIFT_CUBE: 3.5,
  MOVE_TO_BIN: 4.5,
  LOWER_TO_BIN: 3.0,
  OPEN_TO_RELEASE: 1.5,
  RETREAT_FROM_BIN: 3.0,
  RETURN_HOME: 4.5,
  DONE: 0,
  TIMEOUT: 0,
};

const GRIPPER_OPEN = 0.037;
const GRIPPER_CLOSE = 0.0;
const GRIPPER_OPEN_THRESHOLD = 0.032;
const GRIPPER_JAM_THRESHOLD = 0.026; // if forced below this during descend, retreat & re-open
const MAX_RECOVER_RETRIES = 2;

const APPROACH_Z = 0.115;
const GRASP_Z = 0.021; // fingertip pad center at cube center (0.020), tips ~4.5 mm above table
const LIFT_Z = 0.125;  // cube bottom at 0.105 m -> 3.6 cm above 0.069 m bin rim
const DROP_Z = 0.095;

const MAX_JOINT_STEP_PER_TICK = 1.6 / CONTROL_HZ; // rad per 20 Hz tick
const DESCEND_LIFT_SPEED = 0.11;                  // m/s average speed for gentle lift/lower
const TRANSIT_SPEED = 0.18;                       // m/s average speed for horizontal carry
const CLOSE_RAMP_TICKS = Math.round(0.40 * CONTROL_HZ);
const CLOSE_HOLD_TICKS = Math.round(0.80 * CONTROL_HZ);
const RELEASE_HOLD_TICKS = Math.round(0.55 * CONTROL_HZ);
const SETTLE_TICKS = 3;

function dist3(a: Vec3, b: Vec3): number {
  return Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
}

function lerp3(a: Vec3, b: Vec3, t: number): Vec3 {
  return [
    a[0] + (b[0] - a[0]) * t,
    a[1] + (b[1] - a[1]) * t,
    a[2] + (b[2] - a[2]) * t,
  ];
}

function smoothstep(t: number): number {
  const x = Math.min(Math.max(t, 0), 1);
  return x * x * (3 - 2 * x);
}

function clamp(v: number, min: number, max: number): number {
  return Math.min(Math.max(v, min), max);
}

export class PickPlaceController implements Controller {
  public readonly name = 'pick-place';
  private readonly ik: YamIK;
  private readonly homeJoints: number[];

  private state: PickPlaceState = 'IDLE';
  private pendingStart = false;
  private stateTicks = 0;
  private totalTicks = 0;
  private settleTicks = 0;
  private jamTicks = 0;
  private recoverRetries = 0;
  private failureReason: string | null = null;
  private quiet = false;

  private commandedJoints: number[] = [];
  private targetJoints: number[] = [];
  private gripperTarget = GRIPPER_OPEN;

  private pickXY: [number, number] = [0.32, -0.05];
  private pickYaw = 0;
  private graspJoint6 = 0;
  private binXY: [number, number] = [0.28, 0.24];

  private segStart: Vec3 = [0, 0, 0];
  private segEnd: Vec3 = [0, 0, 0];
  private segProgress = 1;
  private segSpeed = DESCEND_LIFT_SPEED;
  private segAlignCubeYaw: number | undefined = undefined;

  // Slip tracking during LIFT_CUBE -> MOVE_TO_BIN -> LOWER_TO_BIN
  private graspRefDist = 0;
  private graspRefDz = 0;
  private maxSlipMm = 0;
  private maxDownwardSlipMm = 0;
  private droppedDuringCarry = false;

  constructor(ik: YamIK, homeJoints: number[]) {
    this.ik = ik;
    this.homeJoints = [...homeJoints];
    this.commandedJoints = [...homeJoints];
    this.targetJoints = [...homeJoints];
  }

  public start(quiet = false): void {
    this.quiet = quiet;
    this.pendingStart = true;
    this.failureReason = null;
    this.stateTicks = 0;
    this.totalTicks = 0;
    this.settleTicks = 0;
    this.jamTicks = 0;
    this.recoverRetries = 0;
    this.maxSlipMm = 0;
    this.maxDownwardSlipMm = 0;
    this.droppedDuringCarry = false;
  }

  public reset(): void {
    this.pendingStart = false;
    this.state = 'IDLE';
    this.failureReason = null;
    this.stateTicks = 0;
    this.totalTicks = 0;
    this.settleTicks = 0;
    this.jamTicks = 0;
    this.recoverRetries = 0;
    this.maxSlipMm = 0;
    this.maxDownwardSlipMm = 0;
    this.droppedDuringCarry = false;
    this.commandedJoints = [...this.homeJoints];
    this.targetJoints = [...this.homeJoints];
    this.gripperTarget = GRIPPER_OPEN;
  }

  public isRunning(): boolean {
    return (
      this.pendingStart ||
      (this.state !== 'IDLE' && this.state !== 'DONE' && this.state !== 'TIMEOUT')
    );
  }

  public getStatus(): PickPlaceStatus {
    return {
      state: this.state,
      stateElapsedS: this.stateTicks / CONTROL_HZ,
      stateTimeoutS: STATE_TIMEOUTS_S[this.state],
      totalElapsedS: this.totalTicks / CONTROL_HZ,
      failureReason: this.failureReason,
      grasp: {
        maxSlipMm: this.maxSlipMm,
        maxDownwardSlipMm: this.maxDownwardSlipMm,
        droppedDuringCarry: this.droppedDuringCarry,
      },
    };
  }

  private updateCarrySlip(simState: SimState): void {
    const curDist = dist3(simState.cubePosition, simState.eePosition);
    const curDz = simState.cubePosition[2] - simState.eePosition[2];
    const radialDriftMm = Math.abs(curDist - this.graspRefDist) * 1000;
    const downwardSlipMm = Math.max(0, (this.graspRefDz - curDz) * 1000);
    const totalSlipMm = Math.hypot(radialDriftMm, downwardSlipMm);

    this.maxDownwardSlipMm = Math.max(this.maxDownwardSlipMm, downwardSlipMm);
    this.maxSlipMm = Math.max(this.maxSlipMm, totalSlipMm);

    if (curDist > 0.045 || downwardSlipMm > 25) {
      this.droppedDuringCarry = true;
    }
  }

  private transition(next: PickPlaceState, simState: SimState): void {
    const prev = this.state;
    this.state = next;
    this.stateTicks = 0;
    this.settleTicks = 0;
    this.jamTicks = 0;
    if (!this.quiet) {
        console.log(
        `[PickPlace] ${prev} -> ${next} (run t=${(this.totalTicks / CONTROL_HZ).toFixed(2)}s)`
      );
    }
    

    switch (next) {
      case 'OPEN_GRIPPER': {
        const check = validateCubePlacement(
          simState.cubePosition[0],
          simState.cubePosition[1]
        );
        if (!check.valid) {
          this.fail(`Cube outside pick zone (${check.reason})`);
          return;
        }
        this.gripperTarget = GRIPPER_OPEN;
        this.targetJoints = [...this.commandedJoints];
        break;
      }

      case 'APPROACH_CUBE': {
        this.pickXY = [simState.cubePosition[0], simState.cubePosition[1]];
        this.pickYaw = simState.cubeYaw;
        this.binXY = [simState.binPosition[0], simState.binPosition[1]];

        const check = validateCubePlacement(this.pickXY[0], this.pickXY[1]);
        if (!check.valid) {
          this.fail(`Cube outside pick zone (${check.reason})`);
          return;
        }

        this.gripperTarget = GRIPPER_OPEN;
        const approachPos: Vec3 = [this.pickXY[0], this.pickXY[1], APPROACH_Z];
        const sol = this.ik.solve(approachPos, {
          initialJoints: this.commandedJoints,
          alignCubeYaw: this.pickYaw,
          maxIterations: 120,
        });
        if (sol.posError > 0.015) {
          this.fail(
            `IK failed for APPROACH_CUBE (err ${(sol.posError * 1000).toFixed(1)} mm)`
          );
          return;
        }
        this.segEnd = approachPos;
        this.targetJoints = sol.joints;
        break;
      }

      case 'DESCEND_TO_CUBE':
        this.pickXY = [simState.cubePosition[0], simState.cubePosition[1]];
        this.pickYaw = simState.cubeYaw;
        this.gripperTarget = GRIPPER_OPEN;
        this.startCartesianSegment(
          [this.pickXY[0], this.pickXY[1], APPROACH_Z],
          [this.pickXY[0], this.pickXY[1], GRASP_Z],
          DESCEND_LIFT_SPEED,
          this.pickYaw
        );
        break;

      case 'RECOVER_RETREAT':
        this.gripperTarget = GRIPPER_OPEN;
        this.startCartesianSegment(
          [
            simState.eePosition[0],
            simState.eePosition[1],
            simState.eePosition[2],
          ],
          [simState.eePosition[0], simState.eePosition[1], APPROACH_Z],
          DESCEND_LIFT_SPEED
        );
        break;

      case 'CLOSE_GRIPPER':
        this.targetJoints = [...this.commandedJoints];
        break;

      case 'LIFT_CUBE':
        this.gripperTarget = GRIPPER_CLOSE;
        this.graspJoint6 = this.commandedJoints[5];
        this.graspRefDist = dist3(simState.cubePosition, simState.eePosition);
        this.graspRefDz = simState.cubePosition[2] - simState.eePosition[2];
        this.maxSlipMm = 0;
        this.maxDownwardSlipMm = 0;
        this.droppedDuringCarry = false;
        this.startCartesianSegment(
          [this.pickXY[0], this.pickXY[1], GRASP_Z],
          [this.pickXY[0], this.pickXY[1], LIFT_Z],
          DESCEND_LIFT_SPEED
        );
        break;

      case 'MOVE_TO_BIN':
        this.gripperTarget = GRIPPER_CLOSE;
        this.startCartesianSegment(
          [this.pickXY[0], this.pickXY[1], LIFT_Z],
          [this.binXY[0], this.binXY[1], LIFT_Z],
          TRANSIT_SPEED
        );
        break;

      case 'LOWER_TO_BIN':
        this.gripperTarget = GRIPPER_CLOSE;
        this.startCartesianSegment(
          [this.binXY[0], this.binXY[1], LIFT_Z],
          [this.binXY[0], this.binXY[1], DROP_Z],
          DESCEND_LIFT_SPEED
        );
        break;

      case 'OPEN_TO_RELEASE':
        this.gripperTarget = GRIPPER_OPEN;
        this.targetJoints = [...this.commandedJoints];
        break;

      case 'RETREAT_FROM_BIN':
        this.gripperTarget = GRIPPER_OPEN;
        this.startCartesianSegment(
          [this.binXY[0], this.binXY[1], DROP_Z],
          [this.binXY[0], this.binXY[1], LIFT_Z],
          TRANSIT_SPEED
        );
        break;

      case 'RETURN_HOME':
        this.gripperTarget = GRIPPER_OPEN;
        this.targetJoints = [...this.homeJoints];
        break;

      case 'DONE':
      case 'TIMEOUT':
      case 'IDLE':
        break;
    }
  }

  private fail(reason: string): void {
    this.state = 'TIMEOUT';
    this.failureReason = reason;
    if (!this.quiet) {
      console.warn(`[PickPlace] TIMEOUT: ${reason}`);
    }
  }

  private startCartesianSegment(
    start: Vec3,
    end: Vec3,
    speedMps: number,
    alignCubeYaw?: number
  ): void {
    this.segStart = start;
    this.segEnd = end;
    this.segProgress = 0;
    this.segSpeed = speedMps;
    this.segAlignCubeYaw = alignCubeYaw;
  }

  private stepJointRamp(leadBaseYaw = false): number {
    const yawDiff = this.targetJoints[0] - this.commandedJoints[0];
    const waitForBaseYaw = leadBaseYaw && Math.abs(yawDiff) > 0.25;

    let maxRemaining = 0;
    for (let i = 0; i < 6; i++) {
      if (waitForBaseYaw && i > 0) {
        maxRemaining = Math.max(
          maxRemaining,
          Math.abs(this.targetJoints[i] - this.commandedJoints[i])
        );
        continue;
      }
      const diff = this.targetJoints[i] - this.commandedJoints[i];
      const step = clamp(diff, -MAX_JOINT_STEP_PER_TICK, MAX_JOINT_STEP_PER_TICK);
      this.commandedJoints[i] += step;
      maxRemaining = Math.max(
        maxRemaining,
        Math.abs(this.targetJoints[i] - this.commandedJoints[i])
      );
    }
    return maxRemaining;
  }

  private stepCartesianMove(): void {
    const segLength = dist3(this.segStart, this.segEnd);
    const deltaProgress =
      segLength > 1e-5 ? this.segSpeed / CONTROL_HZ / segLength : 1;
    this.segProgress = Math.min(1, this.segProgress + deltaProgress);

    const eased = smoothstep(this.segProgress);
    const waypoint = lerp3(this.segStart, this.segEnd, eased);
    const sol = this.ik.solve(waypoint, {
      initialJoints: this.commandedJoints,
      alignCubeYaw: this.segAlignCubeYaw,
      preferredJoint6: this.graspJoint6,
      maxIterations: 40,
    });
    if (sol.posError < 0.02) {
      this.targetJoints = sol.joints;
    }
    this.stepJointRamp();
  }

  public compute(state: SimState): ControlCommand {
    if (this.pendingStart) {
      this.pendingStart = false;
      this.commandedJoints = [...state.jointPositions];
      this.targetJoints = [...state.jointPositions];
      this.transition('OPEN_GRIPPER', state);
    }

    if (this.state === 'IDLE' || this.state === 'DONE' || this.state === 'TIMEOUT') {
      return {
        jointTargets: [...this.commandedJoints],
        gripperTarget: this.gripperTarget,
      };
    }

    this.stateTicks += 1;
    this.totalTicks += 1;

    const timeoutS = STATE_TIMEOUTS_S[this.state];
    if (timeoutS > 0 && this.stateTicks / CONTROL_HZ >= timeoutS) {
      this.fail(`${this.state} exceeded ${timeoutS.toFixed(1)}s timeout`);
      return {
        jointTargets: [...this.commandedJoints],
        gripperTarget: this.gripperTarget,
      };
    }

    switch (this.state) {
      case 'OPEN_GRIPPER':
        if (
          state.gripperPosition >= GRIPPER_OPEN_THRESHOLD &&
          this.stateTicks >= 4
        ) {
          this.transition('APPROACH_CUBE', state);
        }
        break;

      case 'APPROACH_CUBE': {
        const remaining = this.stepJointRamp(true);
        const posErr = dist3(state.eePosition, this.segEnd);
        const tiltDeg = computeDownwardTiltDeg(state.eeZAxis);
        // Never descend unless the gripper is verified open
        const gripperOpen = state.gripperPosition >= GRIPPER_OPEN_THRESHOLD;
        if (remaining < 1e-3 && posErr < 0.012 && tiltDeg < 3.5 && gripperOpen) {
          this.settleTicks += 1;
          if (this.settleTicks >= SETTLE_TICKS) {
            this.transition('DESCEND_TO_CUBE', state);
          }
        } else {
          this.settleTicks = 0;
        }
        break;
      }

      case 'DESCEND_TO_CUBE': {
        // Detect if an obstacle forced the fingers closed; retreat and re-open instead of pushing the cube
        if (state.gripperPosition < GRIPPER_JAM_THRESHOLD) {
          this.jamTicks += 1;
          if (this.jamTicks >= 3) {
            if (this.recoverRetries < MAX_RECOVER_RETRIES) {
              this.recoverRetries += 1;
              this.transition('RECOVER_RETREAT', state);
            } else {
              this.fail('Gripper obstructed during descend');
            }
            break;
          }
        } else {
          this.jamTicks = 0;
        }

        this.stepCartesianMove();
        const posErr = dist3(state.eePosition, this.segEnd);
        if (this.segProgress >= 1 && posErr < 0.010) {
          this.settleTicks += 1;
          if (this.settleTicks >= SETTLE_TICKS) {
            this.transition('CLOSE_GRIPPER', state);
          }
        } else {
          this.settleTicks = 0;
        }
        break;
      }

      case 'RECOVER_RETREAT': {
        this.stepCartesianMove();
        const posErr = dist3(state.eePosition, this.segEnd);
        if (
          this.segProgress >= 1 &&
          posErr < 0.014 &&
          state.gripperPosition >= GRIPPER_OPEN_THRESHOLD
        ) {
          this.settleTicks += 1;
          if (this.settleTicks >= SETTLE_TICKS) {
            this.transition('APPROACH_CUBE', state);
          }
        } else {
          this.settleTicks = 0;
        }
        break;
      }

      case 'CLOSE_GRIPPER': {
        const ramp = Math.min(1, this.stateTicks / CLOSE_RAMP_TICKS);
        this.gripperTarget = GRIPPER_OPEN + (GRIPPER_CLOSE - GRIPPER_OPEN) * ramp;
        if (this.stateTicks >= CLOSE_HOLD_TICKS) {
          this.transition('LIFT_CUBE', state);
        }
        break;
      }

      case 'LIFT_CUBE': {
        this.stepCartesianMove();
        this.updateCarrySlip(state);
        const posErr = dist3(state.eePosition, this.segEnd);
        if (this.segProgress >= 1 && posErr < 0.014) {
          this.settleTicks += 1;
          if (this.settleTicks >= SETTLE_TICKS) {
            this.transition('MOVE_TO_BIN', state);
          }
        } else {
          this.settleTicks = 0;
        }
        break;
      }

      case 'MOVE_TO_BIN': {
        this.stepCartesianMove();
        this.updateCarrySlip(state);
        const posErr = dist3(state.eePosition, this.segEnd);
        if (this.segProgress >= 1 && posErr < 0.014) {
          this.settleTicks += 1;
          if (this.settleTicks >= SETTLE_TICKS) {
            this.transition('LOWER_TO_BIN', state);
          }
        } else {
          this.settleTicks = 0;
        }
        break;
      }

      case 'LOWER_TO_BIN': {
        this.stepCartesianMove();
        this.updateCarrySlip(state);
        const posErr = dist3(state.eePosition, this.segEnd);
        if (this.segProgress >= 1 && posErr < 0.014) {
          this.settleTicks += 1;
          if (this.settleTicks >= SETTLE_TICKS) {
            this.transition('OPEN_TO_RELEASE', state);
          }
        } else {
          this.settleTicks = 0;
        }
        break;
      }

      case 'OPEN_TO_RELEASE':
        if (
          state.gripperPosition >= GRIPPER_OPEN_THRESHOLD &&
          this.stateTicks >= RELEASE_HOLD_TICKS
        ) {
          this.transition('RETREAT_FROM_BIN', state);
        }
        break;

      case 'RETREAT_FROM_BIN': {
        this.stepCartesianMove();
        const posErr = dist3(state.eePosition, this.segEnd);
        if (this.segProgress >= 1 && posErr < 0.016) {
          this.settleTicks += 1;
          if (this.settleTicks >= SETTLE_TICKS) {
            this.transition('RETURN_HOME', state);
          }
        } else {
          this.settleTicks = 0;
        }
        break;
      }

      case 'RETURN_HOME': {
        const remaining = this.stepJointRamp();
        let maxJointErr = 0;
        for (let i = 0; i < 6; i++) {
          maxJointErr = Math.max(
            maxJointErr,
            Math.abs(this.homeJoints[i] - state.jointPositions[i])
          );
        }
        if (remaining < 1e-3 && maxJointErr < 0.04) {
          this.settleTicks += 1;
          if (this.settleTicks >= SETTLE_TICKS) {
            this.transition('DONE', state);
          }
        } else {
          this.settleTicks = 0;
        }
        break;
      }
    }

    return {
      jointTargets: [...this.commandedJoints],
      gripperTarget: this.gripperTarget,
    };
  }
}