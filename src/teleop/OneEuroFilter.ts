import type { Vec3 } from '../control/types';

function smoothingFactor(dt: number, cutoffHz: number): number {
  const r = 2 * Math.PI * cutoffHz * dt;
  return r / (r + 1);
}

function lowPass(alpha: number, x: number, prev: number): number {
  return alpha * x + (1 - alpha) * prev;
}

export class OneEuroFilter {
  private readonly minCutoff: number;
  private readonly beta: number;
  private readonly dCutoff: number;

  private initialized = false;
  private lastTimestampS = 0;
  private xPrev = 0;
  private dxPrev = 0;

  constructor(minCutoff = 1.0, beta = 6.0, dCutoff = 1.0) {
    this.minCutoff = minCutoff;
    this.beta = beta;
    this.dCutoff = dCutoff;
  }

  public reset(): void {
    this.initialized = false;
    this.lastTimestampS = 0;
    this.xPrev = 0;
    this.dxPrev = 0;
  }

  public filter(x: number, timestampS: number): number {
    if (!this.initialized) {
      this.initialized = true;
      this.lastTimestampS = timestampS;
      this.xPrev = x;
      this.dxPrev = 0;
      return x;
    }

    const rawDt = timestampS - this.lastTimestampS;
    if (rawDt <= 1e-5) {
      return this.xPrev;
    }

    // Reset filter cleanly after a long tracking gap so stale velocity doesn't spike
    if (rawDt > 0.5) {
      this.lastTimestampS = timestampS;
      this.xPrev = x;
      this.dxPrev = 0;
      return x;
    }

    this.lastTimestampS = timestampS;

    const aD = smoothingFactor(rawDt, this.dCutoff);
    const dx = (x - this.xPrev) / rawDt;
    const dxHat = lowPass(aD, dx, this.dxPrev);

    const cutoff = this.minCutoff + this.beta * Math.abs(dxHat);
    const aX = smoothingFactor(rawDt, cutoff);
    const xHat = lowPass(aX, x, this.xPrev);

    this.xPrev = xHat;
    this.dxPrev = dxHat;
    return xHat;
  }
}

export class OneEuroFilter3D {
  private readonly fx: OneEuroFilter;
  private readonly fy: OneEuroFilter;
  private readonly fz: OneEuroFilter;

  constructor(minCutoff = 1.0, beta = 6.0, dCutoff = 1.0) {
    this.fx = new OneEuroFilter(minCutoff, beta, dCutoff);
    this.fy = new OneEuroFilter(minCutoff, beta, dCutoff);
    this.fz = new OneEuroFilter(minCutoff, beta, dCutoff);
  }

  public reset(): void {
    this.fx.reset();
    this.fy.reset();
    this.fz.reset();
  }

  public filter(v: Vec3, timestampS: number): Vec3 {
    return [
      this.fx.filter(v[0], timestampS),
      this.fy.filter(v[1], timestampS),
      this.fz.filter(v[2], timestampS),
    ];
  }
}