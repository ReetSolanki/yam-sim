export type Vec3 = [number, number, number];

// Offset from yam_grasp_site to the actual center between the finger grip pads
// (in yam_grasp_site local frame: +X = link_6 -Y, +Y = link_6 +X, +Z = link_6 +Z)
export const GRASP_TCP_LOCAL_OFFSET: Vec3 = [0.044, 0, -0.0047];

export interface SimState {
  time: number;
  jointPositions: number[]; // 6 arm joints (rad)
  gripperPosition: number;  // left_finger slide position (m)
  cubePosition: Vec3;       // cube center (x, y, z) in MuJoCo world frame (m)
  cubeYaw: number;          // cube yaw around world Z (rad)
  cubeLinearSpeed: number;  // cube linear speed (m/s)
  binPosition: Vec3;        // bin body origin (x, y, z) in MuJoCo world frame (m)
  eePosition: Vec3;         // fingertip TCP world position (m)
  eeZAxis: Vec3;            // yam_grasp_site local +Z axis in world frame (finger pointing direction)
}

export interface ControlCommand {
  jointTargets: number[];   // 6 arm joint targets (rad)
  gripperTarget: number;    // gripper actuator target (m)
}

export interface Controller {
  readonly name: string;
  compute(state: SimState): ControlCommand;
}