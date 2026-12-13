import {
  FilesetResolver,
  PoseLandmarker,
  type Landmark,
  type NormalizedLandmark,
} from '@mediapipe/tasks-vision';
import type { ArmPoseSample, Point3D, PoseTrackingSnapshot } from './types';

// BlazePose 33-landmark indices (anatomical left/right)
const LM_LEFT_SHOULDER = 11;
const LM_RIGHT_SHOULDER = 12;
const LM_LEFT_ELBOW = 13;
const LM_RIGHT_ELBOW = 14;
const LM_LEFT_WRIST = 15;
const LM_RIGHT_WRIST = 16;
const LM_LEFT_HIP = 23;
const LM_RIGHT_HIP = 24;

const TORSO_EDGES: Array<[number, number]> = [
  [LM_LEFT_SHOULDER, LM_RIGHT_SHOULDER],
  [LM_LEFT_SHOULDER, LM_LEFT_HIP],
  [LM_RIGHT_SHOULDER, LM_RIGHT_HIP],
  [LM_LEFT_HIP, LM_RIGHT_HIP],
];

const RIGHT_ARM_EDGES: Array<[number, number]> = [
  [LM_RIGHT_SHOULDER, LM_RIGHT_ELBOW],
  [LM_RIGHT_ELBOW, LM_RIGHT_WRIST],
];

const LEFT_ARM_EDGES: Array<[number, number]> = [
  [LM_LEFT_SHOULDER, LM_LEFT_ELBOW],
  [LM_LEFT_ELBOW, LM_LEFT_WRIST],
];

const MIN_VISIBILITY = 0.45;
const MIN_RIGHT_VISIBILITY = 0.35;
const WASM_BASE_PATH = '/mediapipe/wasm';
const POSE_MODEL_PATH = '/models/mediapipe/pose_landmarker_lite.task';

function toMirroredScreenPoint(lm: NormalizedLandmark): Point3D {
  return {
    x: 1 - lm.x,
    y: lm.y,
    z: lm.z,
  };
}

function toWorldPoint(lm: Landmark | undefined, fallback: NormalizedLandmark): Point3D {
  if (!lm) {
    return { x: fallback.x, y: fallback.y, z: fallback.z };
  }
  return { x: lm.x, y: lm.y, z: lm.z };
}

export type PoseSnapshotListener = (snapshot: PoseTrackingSnapshot) => void;

export class PoseTracker {
  private landmarker: PoseLandmarker | null = null;
  private initPromise: Promise<void> | null = null;

  private running = false;
  private rafId: number | null = null;
  private videoEl: HTMLVideoElement | null = null;
  private canvasEl: HTMLCanvasElement | null = null;
  private listener: PoseSnapshotListener | null = null;

  private lastVideoTime = -1;
  private lastTimestampMs = 0;
  private smoothedFps = 0;
  private lastInferWallMs = 0;

  private latestSnapshot: PoseTrackingSnapshot = {
    tracked: false,
    fps: 0,
    sample: null,
  };

  public async ensureInitialized(): Promise<void> {
    if (this.landmarker) return;
    if (this.initPromise) return this.initPromise;

    this.initPromise = (async () => {
      const vision = await FilesetResolver.forVisionTasks(WASM_BASE_PATH);
      try {
        this.landmarker = await PoseLandmarker.createFromOptions(vision, {
          baseOptions: {
            modelAssetPath: POSE_MODEL_PATH,
            delegate: 'GPU',
          },
          runningMode: 'VIDEO',
          numPoses: 1,
          minPoseDetectionConfidence: 0.5,
          minPosePresenceConfidence: 0.5,
          minTrackingConfidence: 0.5,
        });
      } catch (gpuErr) {
        console.warn('[PoseTracker] GPU delegate failed, falling back to CPU:', gpuErr);
        this.landmarker = await PoseLandmarker.createFromOptions(vision, {
          baseOptions: {
            modelAssetPath: POSE_MODEL_PATH,
            delegate: 'CPU',
          },
          runningMode: 'VIDEO',
          numPoses: 1,
          minPoseDetectionConfidence: 0.5,
          minPosePresenceConfidence: 0.5,
          minTrackingConfidence: 0.5,
        });
      }
    })().catch((err) => {
      this.initPromise = null;
      throw err;
    });

    return this.initPromise;
  }

  public start(
    videoEl: HTMLVideoElement,
    canvasEl: HTMLCanvasElement,
    listener?: PoseSnapshotListener
  ): void {
    this.stop();
    this.videoEl = videoEl;
    this.canvasEl = canvasEl;
    this.listener = listener ?? null;
    this.running = true;
    this.lastVideoTime = -1;
    this.lastInferWallMs = 0;
    this.smoothedFps = 0;
    this.rafId = requestAnimationFrame(this.loop);
  }

  public stop(): void {
    this.running = false;
    if (this.rafId !== null) {
      cancelAnimationFrame(this.rafId);
      this.rafId = null;
    }
    if (this.canvasEl) {
      const ctx = this.canvasEl.getContext('2d');
      ctx?.clearRect(0, 0, this.canvasEl.width, this.canvasEl.height);
    }
    this.videoEl = null;
    this.canvasEl = null;
    this.listener = null;
    this.latestSnapshot = { tracked: false, fps: 0, sample: null };
  }

  public dispose(): void {
    this.stop();
    if (this.landmarker) {
      this.landmarker.close();
      this.landmarker = null;
    }
    this.initPromise = null;
  }

  public getLatestSnapshot(): PoseTrackingSnapshot {
    return this.latestSnapshot;
  }

  private loop = (): void => {
    if (!this.running) return;
    this.rafId = requestAnimationFrame(this.loop);

    const video = this.videoEl;
    const canvas = this.canvasEl;
    const landmarker = this.landmarker;
    if (!video || !canvas || !landmarker) return;
    if (video.readyState < 2 || video.videoWidth === 0 || video.videoHeight === 0) {
      return;
    }
    if (video.currentTime === this.lastVideoTime) {
      return;
    }
    this.lastVideoTime = video.currentTime;

    if (canvas.width !== video.videoWidth || canvas.height !== video.videoHeight) {
      canvas.width = video.videoWidth;
      canvas.height = video.videoHeight;
    }

    const nowMs = performance.now();
    const timestampMs = Math.max(Math.round(nowMs), this.lastTimestampMs + 1);
    this.lastTimestampMs = timestampMs;

    if (this.lastInferWallMs > 0) {
      const dt = (nowMs - this.lastInferWallMs) / 1000;
      if (dt > 0.001) {
        const instFps = 1 / dt;
        this.smoothedFps =
          this.smoothedFps === 0 ? instFps : this.smoothedFps * 0.85 + instFps * 0.15;
      }
    }
    this.lastInferWallMs = nowMs;

    const result = landmarker.detectForVideo(video, timestampMs);
    const landmarks = result.landmarks?.[0];
    const worldLandmarks = result.worldLandmarks?.[0];

    const sample = this.extractLeftArm(landmarks, worldLandmarks, nowMs);
    this.drawOverlay(
      canvas,
      landmarks,
      sample !== null,
      sample?.rightWristScreen !== null && sample?.rightWristScreen !== undefined
    );

    this.latestSnapshot = {
      tracked: sample !== null,
      fps: this.smoothedFps,
      sample,
    };
    this.listener?.(this.latestSnapshot);

    if ('close' in result && typeof result.close === 'function') {
      result.close();
    }
  };

  private extractLeftArm(
    landmarks: NormalizedLandmark[] | undefined,
    worldLandmarks: Landmark[] | undefined,
    timestampMs: number
  ): ArmPoseSample | null {
    if (!landmarks || landmarks.length <= LM_RIGHT_WRIST) return null;

    const sh = landmarks[LM_LEFT_SHOULDER];
    const rSh = landmarks[LM_RIGHT_SHOULDER];
    const el = landmarks[LM_LEFT_ELBOW];
    const wr = landmarks[LM_LEFT_WRIST];
    const rWr = landmarks[LM_RIGHT_WRIST];
    if (!sh || !el || !wr) return null;

    // Require left shoulder + wrist visibility; allow elbow to dip near bottom edge
    const vis = Math.min(sh.visibility ?? 1, wr.visibility ?? 1);
    if (vis < MIN_VISIBILITY) return null;

    const shoulderWidthScreen =
      rSh && (rSh.visibility ?? 1) >= 0.3
        ? Math.hypot(sh.x - rSh.x, sh.y - rSh.y)
        : 0.30;

    const rightVisible =
      Boolean(rSh && rWr) &&
      Math.min(rSh!.visibility ?? 1, rWr!.visibility ?? 1) >= MIN_RIGHT_VISIBILITY;

    return {
      timestampMs,
      shoulderScreen: toMirroredScreenPoint(sh),
      elbowScreen: toMirroredScreenPoint(el),
      wristScreen: toMirroredScreenPoint(wr),
      shoulderWidthScreen,
      rightShoulderScreen: rightVisible ? toMirroredScreenPoint(rSh!) : null,
      rightWristScreen: rightVisible ? toMirroredScreenPoint(rWr!) : null,
      shoulderWorld: toWorldPoint(worldLandmarks?.[LM_LEFT_SHOULDER], sh),
      elbowWorld: toWorldPoint(worldLandmarks?.[LM_LEFT_ELBOW], el),
      wristWorld: toWorldPoint(worldLandmarks?.[LM_LEFT_WRIST], wr),
      visibility: vis,
    };
  }

  private drawOverlay(
    canvas: HTMLCanvasElement,
    landmarks: NormalizedLandmark[] | undefined,
    leftArmTracked: boolean,
    rightArmTracked: boolean
  ): void {
    const ctx = canvas.getContext('2d');
    if (!ctx) return;

    const w = canvas.width;
    const h = canvas.height;
    ctx.clearRect(0, 0, w, h);

    if (!landmarks || landmarks.length <= LM_RIGHT_HIP) return;

    const drawEdges = (
      edges: Array<[number, number]>,
      color: string,
      lineWidth: number
    ): void => {
      ctx.strokeStyle = color;
      ctx.lineWidth = lineWidth;
      ctx.lineCap = 'round';
      for (const [aIdx, bIdx] of edges) {
        const a = landmarks[aIdx];
        const b = landmarks[bIdx];
        if (!a || !b) continue;
        if ((a.visibility ?? 1) < 0.3 || (b.visibility ?? 1) < 0.3) continue;
        ctx.beginPath();
        ctx.moveTo(a.x * w, a.y * h);
        ctx.lineTo(b.x * w, b.y * h);
        ctx.stroke();
      }
    };

    const drawJoint = (
      idx: number,
      radius: number,
      fill: string,
      stroke?: string,
      label?: string
    ): void => {
      const lm = landmarks[idx];
      if (!lm || (lm.visibility ?? 1) < 0.3) return;
      const px = lm.x * w;
      const py = lm.y * h;

      ctx.beginPath();
      ctx.arc(px, py, radius, 0, Math.PI * 2);
      ctx.fillStyle = fill;
      ctx.fill();
      if (stroke) {
        ctx.lineWidth = 2.5;
        ctx.strokeStyle = stroke;
        ctx.stroke();
      }

      if (label) {
        ctx.save();
        ctx.translate(px, py);
        ctx.scale(-1, 1);
        ctx.font = 'bold 13px ui-monospace, SFMono-Regular, Menlo, monospace';
        ctx.fillStyle = '#0b1017';
        ctx.fillText(label, 9, -7);
        ctx.fillStyle = '#ffffff';
        ctx.fillText(label, 8, -8);
        ctx.restore();
      }
    };

    drawEdges(TORSO_EDGES, 'rgba(159, 176, 198, 0.55)', 3);
    drawEdges(
      RIGHT_ARM_EDGES,
      rightArmTracked ? '#ffd166' : 'rgba(140, 155, 175, 0.45)',
      4
    );
    drawEdges(
      LEFT_ARM_EDGES,
      leftArmTracked ? '#35d07f' : '#ff7875',
      5
    );

    const rightColor = rightArmTracked ? '#ffd166' : '#8c9baf';
    drawJoint(LM_RIGHT_SHOULDER, 5, rightColor, '#0b1017');
    drawJoint(LM_RIGHT_ELBOW, 5, rightColor, '#0b1017');
    drawJoint(
      LM_RIGHT_WRIST,
      8,
      rightColor,
      '#0b1017',
      rightArmTracked ? 'R-DEPTH' : 'R'
    );

    const leftColor = leftArmTracked ? '#35d07f' : '#ff7875';
    drawJoint(LM_LEFT_SHOULDER, 6, leftColor, '#0b1017', 'L-SH');
    drawJoint(LM_LEFT_ELBOW, 6, leftColor, '#0b1017', 'L-EL');
    drawJoint(LM_LEFT_WRIST, 9, '#00e5ff', '#ffffff', 'L-WR');
  }
}