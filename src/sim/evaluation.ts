import type { SimState, Vec3 } from '../control/types';

export interface SuccessCheckResult {
  success: boolean;
  cubeInBinXY: boolean;
  cubeInBinZ: boolean;
  cubeResting: boolean;
  gripperOpen: boolean;
  cubePosition: Vec3;
  binPosition: Vec3;
  cubeLinearSpeed: number;
  gripperPosition: number;
  reason: string;
}

const BIN_INNER_XY_LIMIT = 0.065; // inner cavity half-width is 0.070 m
const BIN_MIN_CUBE_Z = 0.018;     // resting on bin floor is z ~ 0.028 m
const BIN_MAX_CUBE_Z = 0.055;     // bin rim top is 0.069 m
const RESTING_SPEED_MAX = 0.02;   // m/s
const GRIPPER_OPEN_MIN = 0.030;   // m

export function checkPickPlaceSuccess(state: SimState): SuccessCheckResult {
  const [cx, cy, cz] = state.cubePosition;
  const [bx, by] = state.binPosition;

  const cubeInBinXY =
    Math.abs(cx - bx) <= BIN_INNER_XY_LIMIT &&
    Math.abs(cy - by) <= BIN_INNER_XY_LIMIT;
  const cubeInBinZ = cz >= BIN_MIN_CUBE_Z && cz <= BIN_MAX_CUBE_Z;
  const cubeResting = state.cubeLinearSpeed <= RESTING_SPEED_MAX;
  const gripperOpen = state.gripperPosition >= GRIPPER_OPEN_MIN;

  const success = cubeInBinXY && cubeInBinZ && cubeResting && gripperOpen;

  const issues: string[] = [];
  if (!cubeInBinXY) issues.push('cube outside bin XY');
  if (!cubeInBinZ) issues.push(`cube Z=${cz.toFixed(3)}m out of bin range`);
  if (!cubeResting) issues.push(`cube moving (${state.cubeLinearSpeed.toFixed(3)} m/s)`);
  if (!gripperOpen) issues.push(`gripper not open (${state.gripperPosition.toFixed(4)}m)`);

  return {
    success,
    cubeInBinXY,
    cubeInBinZ,
    cubeResting,
    gripperOpen,
    cubePosition: [...state.cubePosition],
    binPosition: [...state.binPosition],
    cubeLinearSpeed: state.cubeLinearSpeed,
    gripperPosition: state.gripperPosition,
    reason: success ? 'OK' : issues.join(', '),
  };
}