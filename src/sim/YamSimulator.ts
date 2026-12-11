import type { ControlCommand, Controller, SimState, Vec3 } from '../control/types';
import type { LoadedSimulation, MujocoData, MujocoModel, MujocoModule } from './mujocoLoader';
import { CUBE_DROP_Z } from './workspace';

export interface ActuatorInfo {
  index: number;
  name: string;
  label: string;
  min: number;
  max: number;
  qposAdr: number;
  isGripper: boolean;
}

export const CONTROL_HZ = 20;
const CONTROL_DT = 1 / CONTROL_HZ;

function clamp(value: number, min: number, max: number): number {
  return Math.min(Math.max(value, min), max);
}

export class YamSimulator {
  public readonly mujoco: MujocoModule;
  public readonly model: MujocoModel;
  public readonly data: MujocoData;
  public readonly dt: number;
  public readonly armActuators: ActuatorInfo[];
  public readonly gripperActuator: ActuatorInfo;
  public readonly graspSiteId: number;

  private readonly homeKeyId: number;
  private readonly cubeQposAdr: number;
  private readonly cubeDofAdr: number;
  private simTime = 0;
  private physicsAccumulator = 0;
  private nextControlTime = 0;
  private controlTickCount = 0;

  constructor(loaded: LoadedSimulation) {
    this.mujoco = loaded.mujoco;
    this.model = loaded.model;
    this.data = loaded.data;
    this.dt = this.model.opt.timestep;

    this.homeKeyId = this.mujoco.mj_name2id(
      this.model,
      this.mujoco.mjtObj.mjOBJ_KEY.value,
      'home'
    );

    const cubeJointId = this.mujoco.mj_name2id(
      this.model,
      this.mujoco.mjtObj.mjOBJ_JOINT.value,
      'cube_freejoint'
    );
    if (cubeJointId < 0) {
      throw new Error('Missing cube_freejoint in scene MJCF');
    }
    this.cubeQposAdr = this.model.jnt_qposadr[cubeJointId] as number;
    this.cubeDofAdr = this.model.jnt_dofadr[cubeJointId] as number;

    this.graspSiteId = this.mujoco.mj_name2id(
      this.model,
      this.mujoco.mjtObj.mjOBJ_SITE.value,
      'yam_grasp_site'
    );
    if (this.graspSiteId < 0) {
      throw new Error('Missing yam_grasp_site in scene MJCF');
    }

    const actuators = this.readActuators();
    const gripper = actuators.find((a) => a.isGripper);
    const arm = actuators.filter((a) => !a.isGripper);

    if (arm.length !== 6 || !gripper) {
      throw new Error(
        `Expected 6 arm actuators and 1 gripper actuator, found ${arm.length} arm and ${gripper ? 1 : 0} gripper`
      );
    }

    this.armActuators = arm;
    this.gripperActuator = gripper;
  }

  private readActuators(): ActuatorInfo[] {
    const result: ActuatorInfo[] = [];
    const objActuator = this.mujoco.mjtObj.mjOBJ_ACTUATOR.value;

    for (let i = 0; i < this.model.nu; i++) {
      const name =
        this.mujoco.mj_id2name(this.model, objActuator, i) || `actuator_${i}`;
      const label = name.replace(/^yam_/, '');
      const jntId = this.model.actuator_trnid[i * 2] as number;
      const qposAdr = this.model.jnt_qposadr[jntId] as number;
      const isCtrlLimited = Boolean(this.model.actuator_ctrllimited[i]);

      let min: number;
      let max: number;
      if (isCtrlLimited) {
        min = this.model.actuator_ctrlrange[i * 2] as number;
        max = this.model.actuator_ctrlrange[i * 2 + 1] as number;
      } else {
        min = this.model.jnt_range[jntId * 2] as number;
        max = this.model.jnt_range[jntId * 2 + 1] as number;
      }

      result.push({
        index: i,
        name,
        label,
        min,
        max,
        qposAdr,
        isGripper: label === 'gripper',
      });
    }

    return result;
  }

  public getHomeCommand(): ControlCommand {
    return {
      jointTargets: this.armActuators.map(
        (a) => this.data.ctrl[a.index] as number
      ),
      gripperTarget: this.data.ctrl[this.gripperActuator.index] as number,
    };
  }

  public resetToHome(): ControlCommand {
    if (this.homeKeyId >= 0) {
      this.mujoco.mj_resetDataKeyframe(this.model, this.data, this.homeKeyId);
    }
    this.mujoco.mj_forward(this.model, this.data);
    this.simTime = 0;
    this.physicsAccumulator = 0;
    this.nextControlTime = 0;
    this.controlTickCount = 0;
    return this.getHomeCommand();
  }

  public placeCubeAt(x: number, y: number, z = CUBE_DROP_Z): void {
    const qAdr = this.cubeQposAdr;
    this.data.qpos[qAdr + 0] = x;
    this.data.qpos[qAdr + 1] = y;
    this.data.qpos[qAdr + 2] = z;
    this.data.qpos[qAdr + 3] = 1;
    this.data.qpos[qAdr + 4] = 0;
    this.data.qpos[qAdr + 5] = 0;
    this.data.qpos[qAdr + 6] = 0;

    const vAdr = this.cubeDofAdr;
    for (let i = 0; i < 6; i++) {
      this.data.qvel[vAdr + i] = 0;
    }

    this.mujoco.mj_forward(this.model, this.data);
  }

  public dropCubeAt(x: number, y: number, z: number): ControlCommand {
    const cmd = this.resetToHome();
    this.placeCubeAt(x, y, z);
    return cmd;
  }

  public getCubePosition(): Vec3 {
    const adr = this.cubeQposAdr;
    return [
      this.data.qpos[adr + 0] as number,
      this.data.qpos[adr + 1] as number,
      this.data.qpos[adr + 2] as number,
    ];
  }

  public getEndEffectorPose(): { position: Vec3; zAxis: Vec3 } {
    const p = this.graspSiteId * 3;
    const m = this.graspSiteId * 9;
    return {
      position: [
        this.data.site_xpos[p + 0] as number,
        this.data.site_xpos[p + 1] as number,
        this.data.site_xpos[p + 2] as number,
      ],
      // Column 2 of row-major 3x3 site_xmat = local +Z axis in world frame
      zAxis: [
        this.data.site_xmat[m + 2] as number,
        this.data.site_xmat[m + 5] as number,
        this.data.site_xmat[m + 8] as number,
      ],
    };
  }

  public getState(): SimState {
    const ee = this.getEndEffectorPose();
    return {
      time: this.simTime,
      jointPositions: this.armActuators.map(
        (a) => this.data.qpos[a.qposAdr] as number
      ),
      gripperPosition: this.data.qpos[this.gripperActuator.qposAdr] as number,
      cubePosition: this.getCubePosition(),
      eePosition: ee.position,
      eeZAxis: ee.zAxis,
    };
  }

  public getControlTickCount(): number {
    return this.controlTickCount;
  }

  private applyCommand(command: ControlCommand): void {
    for (let i = 0; i < this.armActuators.length; i++) {
      const act = this.armActuators[i];
      const target = clamp(command.jointTargets[i], act.min, act.max);
      this.data.ctrl[act.index] = target;
    }

    const g = this.gripperActuator;
    this.data.ctrl[g.index] = clamp(command.gripperTarget, g.min, g.max);
  }

  public step(realDt: number, controller: Controller): void {
    const clampedDt = Math.min(Math.max(realDt, 0), 0.05);
    this.physicsAccumulator += clampedDt;

    while (this.physicsAccumulator >= this.dt) {
      if (this.simTime + 1e-9 >= this.nextControlTime) {
        const command = controller.compute(this.getState());
        this.applyCommand(command);
        this.controlTickCount += 1;
        this.nextControlTime += CONTROL_DT;
      }

      this.mujoco.mj_step(this.model, this.data);
      this.simTime += this.dt;
      this.physicsAccumulator -= this.dt;
    }
  }
}