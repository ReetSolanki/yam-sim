export type Vec3 = [number, number, number];

export interface SimState {
  time: number;
  jointPositions: number[]; // 6 arm joints (rad)
  gripperPosition: number;  // left_finger slide position (m)
  cubePosition: Vec3;       // cube center (x, y, z) in MuJoCo world frame (m)
}

export interface ControlCommand {
  jointTargets: number[];   // 6 arm joint targets (rad)
  gripperTarget: number;    // gripper actuator target (m)
}

export interface Controller {
  readonly name: string;
  compute(state: SimState): ControlCommand;
}