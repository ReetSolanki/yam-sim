import * as THREE from 'three';
import { GRASP_TCP_LOCAL_OFFSET, type Vec3 } from './types';
import type { ActuatorInfo } from '../sim/YamSimulator';
import type { MujocoData, MujocoModel, MujocoModule } from '../sim/mujocoLoader';

export interface IKOptions {
  initialJoints?: number[];
  alignCubeYaw?: number;   // align finger opening axis parallel to cube faces (nearest 90 deg)
  preferredJoint6?: number; // soft joint6 bias when alignCubeYaw is not set (defaults to 0)
  maxIterations?: number;
  posTolerance?: number;   // meters
  tiltToleranceDeg?: number;
}

export interface IKResult {
  joints: number[];
  converged: boolean;
  posError: number;        // meters
  tiltDeg: number;         // degrees from world -Z
  iterations: number;
  achievedPos: Vec3;
}

interface SitePose {
  pos: Vec3;
  rot: number[];           // row-major 3x3
  zAxis: Vec3;
}

function clamp(v: number, min: number, max: number): number {
  return Math.min(Math.max(v, min), max);
}

export function computeDownwardTiltDeg(zAxis: Vec3): number {
  const dot = clamp(-zAxis[2], -1, 1);
  return (Math.acos(dot) * 180) / Math.PI;
}

function buildDownwardRotationForOpeningAxis(phi: number): number[] {
  const c = Math.cos(phi);
  const s = Math.sin(phi);
  // grasp_site columns in world frame:
  // +Y (finger opening axis) = (c, s, 0)
  // +Z (pointing down)       = (0, 0, -1)
  // +X = Y x Z               = (-s, c, 0)  -> right-handed det = +1
  return [
    -s, c, 0,
     c, s, 0,
     0, 0, -1,
  ];
}

function downwardAxisAngleXY(zCur: Vec3): [number, number] {
  const cx = -zCur[1];
  const cy = zCur[0];
  const sinAngle = Math.hypot(cx, cy);
  const cosAngle = clamp(-zCur[2], -1, 1);

  if (sinAngle < 1e-8) {
    return cosAngle < 0 ? [Math.PI, 0] : [0, 0];
  }
  const angle = Math.atan2(sinAngle, cosAngle);
  const scale = angle / sinAngle;
  return [cx * scale, cy * scale];
}

function solve6x6(A: number[][], b: number[]): number[] | null {
  const n = 6;
  const M = A.map((row) => [...row]);
  const rhs = [...b];

  for (let col = 0; col < n; col++) {
    let pivotRow = col;
    let pivotAbs = Math.abs(M[col][col]);
    for (let row = col + 1; row < n; row++) {
      const val = Math.abs(M[row][col]);
      if (val > pivotAbs) {
        pivotAbs = val;
        pivotRow = row;
      }
    }

    if (pivotAbs < 1e-12) return null;

    if (pivotRow !== col) {
      [M[col], M[pivotRow]] = [M[pivotRow], M[col]];
      [rhs[col], rhs[pivotRow]] = [rhs[pivotRow], rhs[col]];
    }

    const pivot = M[col][col];
    for (let row = col + 1; row < n; row++) {
      const factor = M[row][col] / pivot;
      if (factor === 0) continue;
      for (let k = col; k < n; k++) {
        M[row][k] -= factor * M[col][k];
      }
      rhs[row] -= factor * rhs[col];
    }
  }

  const x = new Array<number>(n).fill(0);
  for (let row = n - 1; row >= 0; row--) {
    let sum = rhs[row];
    for (let col = row + 1; col < n; col++) {
      sum -= M[row][col] * x[col];
    }
    x[row] = sum / M[row][row];
  }
  return x;
}

export class YamIK {
  private readonly mujoco: MujocoModule;
  private readonly model: MujocoModel;
  private readonly scratchData: MujocoData;
  private readonly armActuators: ActuatorInfo[];
  private readonly graspSiteId: number;
  private readonly tmpMat = new THREE.Matrix4();
  private readonly tmpQuat = new THREE.Quaternion();

  constructor(
    mujoco: MujocoModule,
    model: MujocoModel,
    armActuators: ActuatorInfo[],
    graspSiteId: number
  ) {
    this.mujoco = mujoco;
    this.model = model;
    this.scratchData = new mujoco.MjData(model);
    this.armActuators = armActuators;
    this.graspSiteId = graspSiteId;
  }

  public forwardKinematics(joints: number[]): SitePose {
    for (let i = 0; i < 6; i++) {
      this.scratchData.qpos[this.armActuators[i].qposAdr] = joints[i];
    }
    this.mujoco.mj_kinematics(this.model, this.scratchData);

    const p = this.graspSiteId * 3;
    const m = this.graspSiteId * 9;
    const rot = [
      this.scratchData.site_xmat[m + 0] as number,
      this.scratchData.site_xmat[m + 1] as number,
      this.scratchData.site_xmat[m + 2] as number,
      this.scratchData.site_xmat[m + 3] as number,
      this.scratchData.site_xmat[m + 4] as number,
      this.scratchData.site_xmat[m + 5] as number,
      this.scratchData.site_xmat[m + 6] as number,
      this.scratchData.site_xmat[m + 7] as number,
      this.scratchData.site_xmat[m + 8] as number,
    ];

    const [ox, oy, oz] = GRASP_TCP_LOCAL_OFFSET;
    return {
      pos: [
        (this.scratchData.site_xpos[p + 0] as number) + rot[0] * ox + rot[1] * oy + rot[2] * oz,
        (this.scratchData.site_xpos[p + 1] as number) + rot[3] * ox + rot[4] * oy + rot[5] * oz,
        (this.scratchData.site_xpos[p + 2] as number) + rot[6] * ox + rot[7] * oy + rot[8] * oz,
      ],
      rot,
      zAxis: [rot[2], rot[5], rot[8]],
    };
  }

  private clampJoints(joints: number[]): number[] {
    return joints.map((v, i) =>
      clamp(v, this.armActuators[i].min, this.armActuators[i].max)
    );
  }

  private rotationErrorWorld(rDes: number[], rCur: number[]): Vec3 {
    const e00 = rDes[0] * rCur[0] + rDes[1] * rCur[1] + rDes[2] * rCur[2];
    const e01 = rDes[0] * rCur[3] + rDes[1] * rCur[4] + rDes[2] * rCur[5];
    const e02 = rDes[0] * rCur[6] + rDes[1] * rCur[7] + rDes[2] * rCur[8];

    const e10 = rDes[3] * rCur[0] + rDes[4] * rCur[1] + rDes[5] * rCur[2];
    const e11 = rDes[3] * rCur[3] + rDes[4] * rCur[4] + rDes[5] * rCur[5];
    const e12 = rDes[3] * rCur[6] + rDes[4] * rCur[7] + rDes[5] * rCur[8];

    const e20 = rDes[6] * rCur[0] + rDes[7] * rCur[1] + rDes[8] * rCur[2];
    const e21 = rDes[6] * rCur[3] + rDes[7] * rCur[4] + rDes[8] * rCur[5];
    const e22 = rDes[6] * rCur[6] + rDes[7] * rCur[7] + rDes[8] * rCur[8];

    this.tmpMat.set(
      e00, e01, e02, 0,
      e10, e11, e12, 0,
      e20, e21, e22, 0,
      0, 0, 0, 1
    );
    this.tmpQuat.setFromRotationMatrix(this.tmpMat);

    let { x, y, z, w } = this.tmpQuat;
    if (w < 0) {
      x = -x;
      y = -y;
      z = -z;
      w = -w;
    }

    const sinHalf = Math.hypot(x, y, z);
    if (sinHalf < 1e-8) {
      return [2 * x, 2 * y, 2 * z];
    }
    const angle = 2 * Math.atan2(sinHalf, w);
    const scale = angle / sinHalf;
    return [x * scale, y * scale, z * scale];
  }

  private computeResidual(
    q: number[],
    pose: SitePose,
    targetPos: Vec3,
    targetRot: number[] | null,
    wTilt: number,
    wYaw: number,
    preferredJoint6: number
  ): number[] {
    if (targetRot) {
      const rotErr = this.rotationErrorWorld(targetRot, pose.rot);
      return [
        targetPos[0] - pose.pos[0],
        targetPos[1] - pose.pos[1],
        targetPos[2] - pose.pos[2],
        wTilt * rotErr[0],
        wTilt * rotErr[1],
        wYaw * rotErr[2],
      ];
    }

    const [tx, ty] = downwardAxisAngleXY(pose.zAxis);
    return [
      targetPos[0] - pose.pos[0],
      targetPos[1] - pose.pos[1],
      targetPos[2] - pose.pos[2],
      wTilt * tx,
      wTilt * ty,
      0.03 * (preferredJoint6 - q[5]),
    ];
  }

  private solveFromSeed(
    targetPos: Vec3,
    targetRot: number[] | null,
    seed: number[],
    wTilt: number,
    wYaw: number,
    preferredJoint6: number,
    maxIterations: number,
    posTol: number,
    tiltTolDeg: number
  ): IKResult {
    const eps = 1e-4;
    const maxStep = 0.35;
    let q = this.clampJoints(seed);
    let pose = this.forwardKinematics(q);
    let r = this.computeResidual(q, pose, targetPos, targetRot, wTilt, wYaw, preferredJoint6);
    let cost = 0.5 * r.reduce((acc, v) => acc + v * v, 0);
    let lambda = 1e-3;
    let iterations = 0;

    for (let iter = 0; iter < maxIterations; iter++) {
      iterations = iter + 1;
      const posErr = Math.hypot(
        targetPos[0] - pose.pos[0],
        targetPos[1] - pose.pos[1],
        targetPos[2] - pose.pos[2]
      );
      const tiltDeg = computeDownwardTiltDeg(pose.zAxis);
      const yawErrOk = !targetRot || Math.abs(r[5]) < wYaw * 0.02;

      if (posErr < posTol && tiltDeg < tiltTolDeg && yawErrOk) {
        return {
          joints: q,
          converged: true,
          posError: posErr,
          tiltDeg,
          iterations,
          achievedPos: pose.pos,
        };
      }

      const J: number[][] = Array.from({ length: 6 }, () => new Array<number>(6).fill(0));
      for (let j = 0; j < 6; j++) {
        const qPert = [...q];
        const act = this.armActuators[j];
        const step = q[j] + eps <= act.max ? eps : -eps;
        qPert[j] = q[j] + step;

        const pertPose = this.forwardKinematics(qPert);
        const rPert = this.computeResidual(
          qPert,
          pertPose,
          targetPos,
          targetRot,
          wTilt,
          wYaw,
          preferredJoint6
        );
        for (let i = 0; i < 6; i++) {
          J[i][j] = (rPert[i] - r[i]) / step;
        }
      }

      const H: number[][] = Array.from({ length: 6 }, () => new Array<number>(6).fill(0));
      const g = new Array<number>(6).fill(0);
      for (let a = 0; a < 6; a++) {
        let gSum = 0;
        for (let k = 0; k < 6; k++) {
          gSum += J[k][a] * r[k];
        }
        g[a] = -gSum;

        for (let b = 0; b < 6; b++) {
          let hSum = 0;
          for (let k = 0; k < 6; k++) {
            hSum += J[k][a] * J[k][b];
          }
          H[a][b] = hSum + (a === b ? lambda : 0);
        }
      }

      const dq = solve6x6(H, g);
      if (!dq) {
        lambda = Math.min(lambda * 10, 1e2);
        continue;
      }

      const qCand = q.map((val, j) =>
        clamp(
          val + clamp(dq[j], -maxStep, maxStep),
          this.armActuators[j].min,
          this.armActuators[j].max
        )
      );

      const candPose = this.forwardKinematics(qCand);
      const rCand = this.computeResidual(
        qCand,
        candPose,
        targetPos,
        targetRot,
        wTilt,
        wYaw,
        preferredJoint6
      );
      const candCost = 0.5 * rCand.reduce((acc, v) => acc + v * v, 0);

      if (candCost < cost) {
        q = qCand;
        pose = candPose;
        r = rCand;
        cost = candCost;
        lambda = Math.max(lambda * 0.5, 1e-6);
      } else {
        lambda = Math.min(lambda * 4.0, 1e2);
      }
    }

    const finalPosErr = Math.hypot(
      targetPos[0] - pose.pos[0],
      targetPos[1] - pose.pos[1],
      targetPos[2] - pose.pos[2]
    );
    const finalTiltDeg = computeDownwardTiltDeg(pose.zAxis);
    return {
      joints: q,
      converged: finalPosErr < 0.005 && finalTiltDeg < 2.0,
      posError: finalPosErr,
      tiltDeg: finalTiltDeg,
      iterations,
      achievedPos: pose.pos,
    };
  }

  public solve(targetPos: Vec3, options: IKOptions = {}): IKResult {
    const wTilt = 0.35;
    const wYaw = 0.25;
    const preferredJoint6 = options.preferredJoint6 ?? 0;
    const maxIterations = options.maxIterations ?? 80;
    const posTol = options.posTolerance ?? 0.0005;
    const tiltTolDeg = options.tiltToleranceDeg ?? 0.5;
    const baseYaw = Math.atan2(targetPos[1], targetPos[0]);

    let targetRot: number[] | null = null;
    if (options.alignCubeYaw !== undefined) {
      // Find the natural finger-opening direction at joint6 = 0 for this azimuth,
      // then snap to the nearest cube face normal (cubeYaw + k * pi/2) so |joint6| <= 45 deg.
      const naturalPose = this.forwardKinematics([baseYaw, 1.55, 1.45, -1.47, 0, 0]);
      const naturalPhi = Math.atan2(naturalPose.rot[4], naturalPose.rot[1]);
      const k = Math.round((naturalPhi - options.alignCubeYaw) / (Math.PI / 2));
      const alignedPhi = options.alignCubeYaw + k * (Math.PI / 2);
      targetRot = buildDownwardRotationForOpeningAxis(alignedPhi);
    }

    const seeds: number[][] = [];
    if (options.initialJoints) {
      seeds.push(options.initialJoints);
    }
    seeds.push(
      [baseYaw, 1.55, 1.45, -1.47, 0, preferredJoint6],
      [baseYaw, 1.90, 1.30, -0.97, 0, preferredJoint6],
      [baseYaw, 2.25, 1.15, -0.47, 0, preferredJoint6],
      [baseYaw, 1.35, 1.05, -1.27, 0, preferredJoint6]
    );

    let best: IKResult | null = null;
    for (const seed of seeds) {
      const result = this.solveFromSeed(
        targetPos,
        targetRot,
        seed,
        wTilt,
        wYaw,
        preferredJoint6,
        maxIterations,
        posTol,
        tiltTolDeg
      );

      if (
        !best ||
        result.posError + result.tiltDeg * 0.002 <
          best.posError + best.tiltDeg * 0.002
      ) {
        best = result;
      }

      if (result.converged) {
        return result;
      }
    }

    return best as IKResult;
  }
}