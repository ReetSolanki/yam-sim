export const CUBE_HALF_SIZE = 0.02;
export const CUBE_DROP_Z = 0.035; // 1.5 cm above resting z=0.020 so it lands right where clicked

export const WORKSPACE = {
  table: {
    minX: -0.20,
    maxX: 0.70,
    minY: -0.50,
    maxY: 0.50,
    edgeMargin: 0.03,
  },
  reach: {
    minRadius: 0.18,
    maxRadius: 0.38,
    minX: 0.08,
  },
  bin: {
    centerX: 0.28,
    centerY: 0.24,
    outerHalfSize: 0.08,
    clearance: 0.045, // cube half-size + gripper clearance around bin walls
  },
} as const;

export interface PlacementCheck {
  valid: boolean;
  reason?: string;
}

export function validateCubePlacement(x: number, y: number): PlacementCheck {
  const { table, reach, bin } = WORKSPACE;

  if (
    x < table.minX + table.edgeMargin ||
    x > table.maxX - table.edgeMargin ||
    y < table.minY + table.edgeMargin ||
    y > table.maxY - table.edgeMargin
  ) {
    return { valid: false, reason: 'Outside tabletop bounds' };
  }

  const radius = Math.hypot(x, y);
  if (radius < reach.minRadius) {
    return {
      valid: false,
      reason: `Too close to arm base (r=${radius.toFixed(2)}m < ${reach.minRadius.toFixed(2)}m)`,
    };
  }

  if (radius > reach.maxRadius) {
    return {
      valid: false,
      reason: `Out of arm reach (r=${radius.toFixed(2)}m > ${reach.maxRadius.toFixed(2)}m)`,
    };
  }

  if (x < reach.minX) {
    return {
      valid: false,
      reason: `Behind front workspace limit (x=${x.toFixed(2)}m < ${reach.minX.toFixed(2)}m)`,
    };
  }

  const binHalf = bin.outerHalfSize + bin.clearance;
  if (
    Math.abs(x - bin.centerX) <= binHalf &&
    Math.abs(y - bin.centerY) <= binHalf
  ) {
    return { valid: false, reason: 'Too close to bin' };
  }

  return { valid: true };
}