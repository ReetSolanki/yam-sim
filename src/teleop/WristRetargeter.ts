import type { Vec3 } from '../control/types';
import { WORKSPACE } from '../sim/workspace';
import { OneEuroFilter } from './OneEuroFilter';
import type { ArmPoseSample, PoseTrackingSnapshot } from './types';

export interface CameraHorizontalBasis {
  right: [number, number];   // unit vector in MuJoCo XY pointing screen-right
  forward: [number, number]; // unit vector in MuJoCo XY pointing into the screen
}

export type CalibrationPhase = 'uncalibrated' | 'calibrating' | 'ready';

export interface RetargetState {
  phase: CalibrationPhase;
  calibrationRemainingS: number;
  targetPos: Vec3 | null;
  inWorkspace: boolean;
  rightDepthTracked: boolean;
  deltaMeters: {
    right: number;
    forward: number;
    up: number;
  };
}

interface NeutralCalibration {
  right0: number;
  up0: number;
  rightDepth0: number;
  shoulderWidth0: number;
}

// 0.8s lead-in lets you lift your right hand off the trackpad before averaging 1.2s
const CALIBRATION_LEAD_IN_MS = 800;
const CALIBRATION_SAMPLE_MS = 1200;
const CALIBRATION_TOTAL_MS = CALIBRATION_LEAD_IN_MS + CALIBRATION_SAMPLE_MS;
const MIN_CALIBRATION_SAMPLES = 8;

// Center of YAM's downward-pointing workspace
const NEUTRAL_TARGET: Vec3 = [0.27, 0.0, 0.095];

// All three axes use 2D mirrored screen coords normalized by calibrated shoulder width:
// Left wrist -> Left/Right + Up/Down; Right wrist height -> Forward/Back depth
const RIGHT_GAIN_PER_SW = 0.52;
const UP_GAIN_PER_SW = 0.16;
const DEPTH_GAIN_PER_SW = 0.42;

export const TELEOP_Z_MIN = 0.021;
export const TELEOP_Z_MAX = 0.165;

function clamp(v: number, min: number, max: number): number {
  return Math.min(Math.max(v, min), max);
}

export function isInsideArmWorkspace(pos: Vec3): boolean {
  const [x, y, z] = pos;
  const r = Math.hypot(x, y);
  return (
    x >= WORKSPACE.reach.minX &&
    r >= WORKSPACE.reach.minRadius &&
    r <= WORKSPACE.reach.maxRadius &&
    z >= TELEOP_Z_MIN &&
    z <= TELEOP_Z_MAX
  );
}

export function clampToArmWorkspace(pos: Vec3): Vec3 {
  const { minX, minRadius, maxRadius } = WORKSPACE.reach;
  let x = Math.max(pos[0], minX);
  let y = pos[1];
  const z = clamp(pos[2], TELEOP_Z_MIN, TELEOP_Z_MAX);

  const r = Math.hypot(x, y);
  if (r > maxRadius) {
    const scale = maxRadius / r;
    x *= scale;
    y *= scale;
    if (x < minX) {
      x = minX;
      const maxY = Math.sqrt(Math.max(0, maxRadius * maxRadius - minX * minX));
      y = Math.sign(y) * maxY;
    }
  } else if (r < minRadius) {
    if (r < 1e-6) {
      x = Math.max(minX, minRadius);
      y = 0;
    } else {
      const scale = minRadius / r;
      x *= scale;
      y *= scale;
    }
  }

  return [x, y, z];
}

function extractUserCoords(sample: ArmPoseSample): {
  right: number;
  up: number;
  rightDepthHeight: number | null;
  shoulderWidth: number;
} {
  // Left wrist in mirrored screen space relative to left shoulder
  const right = sample.wristScreen.x - sample.shoulderScreen.x;
  const up = sample.shoulderScreen.y - sample.wristScreen.y;

  // Right wrist height relative to right shoulder (+high = deeper into table, -low = closer)
  const rightDepthHeight =
    sample.rightShoulderScreen && sample.rightWristScreen
      ? sample.rightShoulderScreen.y - sample.rightWristScreen.y
      : null;

  return {
    right,
    up,
    rightDepthHeight,
    shoulderWidth: sample.shoulderWidthScreen,
  };
}

export class WristRetargeter {
  private readonly rightFilter = new OneEuroFilter(0.8, 2.5, 1.0);
  private readonly upFilter = new OneEuroFilter(0.65, 2.0, 1.0);
  private readonly forwardFilter = new OneEuroFilter(0.7, 2.2, 1.0);

  private phase: CalibrationPhase = 'uncalibrated';
  private calibStartMs = 0;
  private calibCount = 0;
  private sumRight = 0;
  private sumUp = 0;
  private sumShoulderWidth = 0;
  private rightDepthCount = 0;
  private sumRightDepth = 0;

  private calibration: NeutralCalibration | null = null;
  private lastTarget: Vec3 | null = null;
  private lastDelta = { right: 0, forward: 0, up: 0 };
  private lastRightDepthTracked = false;

  private resetFilters(): void {
    this.rightFilter.reset();
    this.upFilter.reset();
    this.forwardFilter.reset();
  }

  public startCalibration(): void {
    this.phase = 'calibrating';
    this.calibStartMs = 0;
    this.calibCount = 0;
    this.sumRight = 0;
    this.sumUp = 0;
    this.sumShoulderWidth = 0;
    this.rightDepthCount = 0;
    this.sumRightDepth = 0;
    this.calibration = null;
    this.lastTarget = null;
    this.lastDelta = { right: 0, forward: 0, up: 0 };
    this.lastRightDepthTracked = false;
    this.resetFilters();
  }

  public reset(): void {
    this.phase = 'uncalibrated';
    this.calibStartMs = 0;
    this.calibCount = 0;
    this.calibration = null;
    this.lastTarget = null;
    this.lastDelta = { right: 0, forward: 0, up: 0 };
    this.lastRightDepthTracked = false;
    this.resetFilters();
  }

  public getState(): RetargetState {
    return {
      phase: this.phase,
      calibrationRemainingS: 0,
      targetPos: this.lastTarget ? [...this.lastTarget] : null,
      inWorkspace: this.lastTarget ? isInsideArmWorkspace(this.lastTarget) : false,
      rightDepthTracked: this.lastRightDepthTracked,
      deltaMeters: { ...this.lastDelta },
    };
  }

  public update(
    snapshot: PoseTrackingSnapshot,
    basis: CameraHorizontalBasis
  ): RetargetState {
    if (!snapshot.tracked || !snapshot.sample) {
      return {
        phase: this.phase,
        calibrationRemainingS:
          this.phase === 'calibrating' ? CALIBRATION_TOTAL_MS / 1000 : 0,
        targetPos: this.lastTarget ? [...this.lastTarget] : null,
        inWorkspace: this.lastTarget
          ? isInsideArmWorkspace(this.lastTarget)
          : false,
        rightDepthTracked: false,
        deltaMeters: { ...this.lastDelta },
      };
    }

    const sample = snapshot.sample;
    const coords = extractUserCoords(sample);

    if (this.phase === 'uncalibrated') {
      this.startCalibration();
    }

    if (this.phase === 'calibrating') {
      if (this.calibStartMs === 0) {
        this.calibStartMs = sample.timestampMs;
      }

      const elapsedMs = sample.timestampMs - this.calibStartMs;
      const remainingS = Math.max(0, (CALIBRATION_TOTAL_MS - elapsedMs) / 1000);

      if (elapsedMs >= CALIBRATION_LEAD_IN_MS) {
        this.sumRight += coords.right;
        this.sumUp += coords.up;
        this.sumShoulderWidth += coords.shoulderWidth;
        this.calibCount += 1;

        if (coords.rightDepthHeight !== null) {
          this.sumRightDepth += coords.rightDepthHeight;
          this.rightDepthCount += 1;
        }
      }

      if (
        elapsedMs >= CALIBRATION_TOTAL_MS &&
        this.calibCount >= MIN_CALIBRATION_SAMPLES
      ) {
        const sw0 = clamp(
          this.sumShoulderWidth / this.calibCount,
          0.16,
          0.55
        );
        this.calibration = {
          right0: this.sumRight / this.calibCount,
          up0: this.sumUp / this.calibCount,
          rightDepth0:
            this.rightDepthCount >= 4
              ? this.sumRightDepth / this.rightDepthCount
              : -0.35 * sw0,
          shoulderWidth0: sw0,
        };
        this.phase = 'ready';
        this.resetFilters();
        this.lastTarget = [...NEUTRAL_TARGET];
        this.lastDelta = { right: 0, forward: 0, up: 0 };
        this.lastRightDepthTracked = coords.rightDepthHeight !== null;
      } else {
        return {
          phase: 'calibrating',
          calibrationRemainingS: remainingS,
          targetPos: [...NEUTRAL_TARGET],
          inWorkspace: true,
          rightDepthTracked: coords.rightDepthHeight !== null,
          deltaMeters: { right: 0, forward: 0, up: 0 },
        };
      }
    }

    const cal = this.calibration;
    if (!cal) {
      return this.getState();
    }

    const sw = cal.shoulderWidth0;
    const tSec = sample.timestampMs / 1000;

    const rawRight = clamp(
      ((coords.right - cal.right0) / sw) * RIGHT_GAIN_PER_SW,
      -0.38,
      0.38
    );
    const rawUp = clamp(
      ((coords.up - cal.up0) / sw) * UP_GAIN_PER_SW,
      -0.08,
      0.085
    );

    const dRight = this.rightFilter.filter(rawRight, tSec);
    const dUp = this.upFilter.filter(rawUp, tSec);

    let dForward = this.lastDelta.forward;
    const rightDepthTracked = coords.rightDepthHeight !== null;
    if (rightDepthTracked) {
      const rawForward = clamp(
        ((coords.rightDepthHeight! - cal.rightDepth0) / sw) * DEPTH_GAIN_PER_SW,
        -0.24,
        0.24
      );
      dForward = this.forwardFilter.filter(rawForward, tSec);
    }

    const target: Vec3 = [
      NEUTRAL_TARGET[0] + basis.right[0] * dRight + basis.forward[0] * dForward,
      NEUTRAL_TARGET[1] + basis.right[1] * dRight + basis.forward[1] * dForward,
      Math.max(0.015, NEUTRAL_TARGET[2] + dUp),
    ];

    this.lastTarget = target;
    this.lastDelta = { right: dRight, forward: dForward, up: dUp };
    this.lastRightDepthTracked = rightDepthTracked;

    return {
      phase: 'ready',
      calibrationRemainingS: 0,
      targetPos: [...target],
      inWorkspace: isInsideArmWorkspace(target),
      rightDepthTracked,
      deltaMeters: { ...this.lastDelta },
    };
  }
}