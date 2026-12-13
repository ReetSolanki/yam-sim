export interface Point3D {
  x: number;
  y: number;
  z: number;
}

export interface ArmPoseSample {
  timestampMs: number;
  // Normalized image coords in mirrored screen space:
  // x: 0 (screen left) -> 1 (screen right)
  // y: 0 (top) -> 1 (bottom)
  // z: MediaPipe camera-space relative depth (smaller = closer to camera)
  shoulderScreen: Point3D;
  elbowScreen: Point3D;
  wristScreen: Point3D;
  shoulderWidthScreen: number;
  // Right arm (mirrored screen space) used as a 2D vertical depth throttle
  rightShoulderScreen: Point3D | null;
  rightWristScreen: Point3D | null;
  // MediaPipe metric world landmarks (meters, origin near hip midpoint)
  shoulderWorld: Point3D;
  elbowWorld: Point3D;
  wristWorld: Point3D;
  visibility: number;
}

export interface PoseTrackingSnapshot {
  tracked: boolean;
  fps: number;
  sample: ArmPoseSample | null;
}