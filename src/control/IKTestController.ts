import type { ControlCommand, Controller, SimState, Vec3 } from './types';
import { computeDownwardTiltDeg, YamIK } from './YamIK';
import { CONTROL_HZ } from '../sim/YamSimulator';

export type MarkerStatus = 'pending' | 'active' | 'pass' | 'fail';

export interface IKPointReport {
  index: number;
  target: Vec3;
  ikPosErrorMm: number;
  actualPosErrorMm: number;
  actualTiltDeg: number;
  passed: boolean;
}

export const IK_TEST_POINTS: Vec3[] = [
  [0.24, 0.00, 0.06],
  [0.32, 0.00, 0.05],
  [0.40, 0.00, 0.08],
  [0.30, -0.15, 0.05],
  [0.36, -0.20, 0.12],
  [0.22, -0.14, 0.16],
  [0.30, 0.12, 0.05],
  [0.28, 0.24, 0.14],
  [0.36, 0.14, 0.15],
  [0.26, -0.06, 0.17],
];

const MAX_JOINT_STEP_PER_TICK = 1.8 / CONTROL_HZ; // rad per 20 Hz tick
const SETTLE_TICKS_REQUIRED = 10;                 // 0.5 s steady at target
const POINT_TIMEOUT_TICKS = 3.5 * CONTROL_HZ;     // 3.5 s max per point
const POS_PASS_M = 0.01;                          // 1.0 cm check threshold
const TILT_PASS_DEG = 3.0;                        // pointing straight down

function dist3(a: Vec3, b: Vec3): number {
  return Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
}

export class IKTestController implements Controller {
  public readonly name = 'ik-test';
  private readonly ik: YamIK;
  private readonly gripperOpenTarget: number;

  private activeIndex = -1;
  private commandedJoints: number[] = [];
  private targetJoints: number[] = [];
  private currentIkPosError = 0;
  private ticksOnPoint = 0;
  private settleTicks = 0;
  private finished = false;
  private statuses: MarkerStatus[] = IK_TEST_POINTS.map(() => 'pending');
  private reports: IKPointReport[] = [];

  constructor(ik: YamIK, gripperOpenTarget = 0.035) {
    this.ik = ik;
    this.gripperOpenTarget = gripperOpenTarget;
  }

  public start(currentJoints: number[]): void {
    this.activeIndex = 0;
    this.commandedJoints = [...currentJoints];
    this.finished = false;
    this.reports = [];
    this.statuses = IK_TEST_POINTS.map(() => 'pending');
    this.preparePoint(0, currentJoints);
  }

  private preparePoint(index: number, seedJoints: number[]): void {
    const target = IK_TEST_POINTS[index];
    const sol = this.ik.solve(target, { initialJoints: seedJoints });
    this.targetJoints = sol.joints;
    this.currentIkPosError = sol.posError;
    this.ticksOnPoint = 0;
    this.settleTicks = 0;
    this.statuses[index] = 'active';
  }

  public getMarkers(): Array<{ pos: Vec3; status: MarkerStatus }> {
    return IK_TEST_POINTS.map((pos, i) => ({
      pos,
      status: this.statuses[i],
    }));
  }

  public getReports(): IKPointReport[] {
    return this.reports;
  }

  public isFinished(): boolean {
    return this.finished;
  }

  public getSummaryText(): string {
    const passed = this.reports.filter((r) => r.passed).length;
    if (this.finished) {
      const worstMm = Math.max(...this.reports.map((r) => r.actualPosErrorMm));
      const worstDeg = Math.max(...this.reports.map((r) => r.actualTiltDeg));
      return `Done: ${passed}/${IK_TEST_POINTS.length} passed (max ${worstMm.toFixed(1)} mm, ${worstDeg.toFixed(1)}°)`;
    }
    if (this.activeIndex >= 0) {
      return `Testing point ${this.activeIndex + 1}/${IK_TEST_POINTS.length} (${passed} passed)`;
    }
    return 'Idle';
  }

  public compute(state: SimState): ControlCommand {
    if (this.activeIndex < 0) {
      this.start(state.jointPositions);
    }

    if (this.finished) {
      return {
        jointTargets: [...this.commandedJoints],
        gripperTarget: this.gripperOpenTarget,
      };
    }

    let maxCmdRemaining = 0;
    for (let i = 0; i < 6; i++) {
      const diff = this.targetJoints[i] - this.commandedJoints[i];
      const step = Math.max(
        -MAX_JOINT_STEP_PER_TICK,
        Math.min(MAX_JOINT_STEP_PER_TICK, diff)
      );
      this.commandedJoints[i] += step;
      maxCmdRemaining = Math.max(
        maxCmdRemaining,
        Math.abs(this.targetJoints[i] - this.commandedJoints[i])
      );
    }

    this.ticksOnPoint += 1;

    let maxActualJointErr = 0;
    for (let i = 0; i < 6; i++) {
      maxActualJointErr = Math.max(
        maxActualJointErr,
        Math.abs(this.targetJoints[i] - state.jointPositions[i])
      );
    }

    const currentPosErr = dist3(state.eePosition, IK_TEST_POINTS[this.activeIndex]);
    if (maxCmdRemaining < 1e-3 && maxActualJointErr < 0.015 && currentPosErr < 0.008) {
      this.settleTicks += 1;
    } else {
      this.settleTicks = 0;
    }

    if (
      this.settleTicks >= SETTLE_TICKS_REQUIRED ||
      this.ticksOnPoint >= POINT_TIMEOUT_TICKS
    ) {
      const target = IK_TEST_POINTS[this.activeIndex];
      const actualPosErr = dist3(state.eePosition, target);
      const actualTiltDeg = computeDownwardTiltDeg(state.eeZAxis);
      const passed = actualPosErr <= POS_PASS_M && actualTiltDeg <= TILT_PASS_DEG;

      this.statuses[this.activeIndex] = passed ? 'pass' : 'fail';
      this.reports.push({
        index: this.activeIndex + 1,
        target,
        ikPosErrorMm: this.currentIkPosError * 1000,
        actualPosErrorMm: actualPosErr * 1000,
        actualTiltDeg,
        passed,
      });

      const nextIndex = this.activeIndex + 1;
      if (nextIndex < IK_TEST_POINTS.length) {
        this.activeIndex = nextIndex;
        this.preparePoint(nextIndex, this.commandedJoints);
      } else {
        this.finished = true;
        console.table(
          this.reports.map((r) => ({
            '#': r.index,
            target: `(${r.target.map((v) => v.toFixed(2)).join(', ')})`,
            'IK err (mm)': Number(r.ikPosErrorMm.toFixed(2)),
            'Actual err (mm)': Number(r.actualPosErrorMm.toFixed(2)),
            'Tilt (deg)': Number(r.actualTiltDeg.toFixed(2)),
            status: r.passed ? 'PASS' : 'FAIL',
          }))
        );
      }
    }

    return {
      jointTargets: [...this.commandedJoints],
      gripperTarget: this.gripperOpenTarget,
    };
  }
}