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

export interface SeededCubePose {
  x: number;
  y: number;
  yaw: number;
}

function mulberry32(seed: number): () => number {
  let a = seed >>> 0;
  return () => {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

export function sampleSeededCubePose(seed: number): SeededCubePose {
  const rand = mulberry32(seed);
  const { minX, maxRadius } = WORKSPACE.reach;

  for (let attempt = 0; attempt < 2000; attempt++) {
    const x = minX + rand() * (maxRadius - minX);
    const y = -maxRadius + rand() * (2 * maxRadius);
    if (validateCubePlacement(x, y).valid) {
      const yaw = (rand() * 2 - 1) * Math.PI;
      return { x, y, yaw };
    }
  }

  throw new Error(`Failed to sample valid cube pose for seed ${seed}`);
}