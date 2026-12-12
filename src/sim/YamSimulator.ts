import {
  GRASP_TCP_LOCAL_OFFSET,
  type ControlCommand,
  type Controller,
  type SimState,
  type Vec3,
} from '../control/types';
import type { LoadedSimulation, MujocoData, MujocoModel, MujocoModule } from './mujocoLoader';
import { CUBE_DROP_Z, sampleSeededCubePose, type SeededCubePose } from './workspace';

export interface ActuatorInfo {
  index: number;
  name: string;
  label: string;
  min: number;
  max: number;
  qposAdr: number;
  isGripper: boolean;
}

export interface SeededResetResult {
  seed: number;
  cubePose: SeededCubePose;
  homeCommand: ControlCommand;
}

export type ControlTickCallback = (
  state: SimState,
  command: ControlCommand
) => void;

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
  public readonly stepsPerControlTick: number;
  public readonly armActuators: ActuatorInfo[];
  public readonly gripperActuator: ActuatorInfo;
  public readonly graspSiteId: number;

  private readonly homeKeyId: number;
  private readonly cubeQposAdr: number;
  private readonly cubeDofAdr: number;
  private readonly binBodyId: number;
  private simTime = 0;
  private physicsAccumulator = 0;
  private nextControlTime = 0;
  private controlTickCount = 0;

  constructor(loaded: LoadedSimulation) {
    this.mujoco = loaded.mujoco;
    this.model = loaded.model;
    this.data = loaded.data;
    this.dt = this.model.opt.timestep;
    this.stepsPerControlTick = Math.max(1, Math.round(CONTROL_DT / this.dt));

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

    this.binBodyId = this.mujoco.mj_name2id(
      this.model,
      this.mujoco.mjtObj.mjOBJ_BODY.value,
      'bin'
    );
    if (this.binBodyId < 0) {
      throw new Error('Missing bin body in scene MJCF');
    }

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

  public getAppliedCommand(): ControlCommand {
    return this.getHomeCommand();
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

  public reset(seed: number): SeededResetResult {
    const homeCommand = this.resetToHome();
    const cubePose = sampleSeededCubePose(seed);
    this.placeCubeAt(cubePose.x, cubePose.y, 0.022, cubePose.yaw);

    // Briefly settle the cube onto the tabletop while holding home pose
    const settleSteps = Math.round(0.15 / this.dt);
    for (let i = 0; i < settleSteps; i++) {
      this.mujoco.mj_step(this.model, this.data);
    }
    this.mujoco.mj_forward(this.model, this.data);

    this.simTime = 0;
    this.physicsAccumulator = 0;
    this.nextControlTime = 0;
    this.controlTickCount = 0;

    return { seed, cubePose, homeCommand };
  }

  public placeCubeAt(x: number, y: number, z = CUBE_DROP_Z, yaw = 0): void {
    const qAdr = this.cubeQposAdr;
    const halfYaw = yaw * 0.5;
    this.data.qpos[qAdr + 0] = x;
    this.data.qpos[qAdr + 1] = y;
    this.data.qpos[qAdr + 2] = z;
    this.data.qpos[qAdr + 3] = Math.cos(halfYaw);
    this.data.qpos[qAdr + 4] = 0;
    this.data.qpos[qAdr + 5] = 0;
    this.data.qpos[qAdr + 6] = Math.sin(halfYaw);

    const vAdr = this.cubeDofAdr;
    for (let i = 0; i < 6; i++) {
      this.data.qvel[vAdr + i] = 0;
    }

    this.mujoco.mj_forward(this.model, this.data);
  }

  public dropCubeAt(x: number, y: number, z: number, yaw = 0): ControlCommand {
    const cmd = this.resetToHome();
    this.placeCubeAt(x, y, z, yaw);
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

  public getCubeYaw(): number {
    const adr = this.cubeQposAdr;
    const w = this.data.qpos[adr + 3] as number;
    const x = this.data.qpos[adr + 4] as number;
    const y = this.data.qpos[adr + 5] as number;
    const z = this.data.qpos[adr + 6] as number;
    return Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
  }

  public getCubeLinearSpeed(): number {
    const v = this.cubeDofAdr;
    return Math.hypot(
      this.data.qvel[v + 0] as number,
      this.data.qvel[v + 1] as number,
      this.data.qvel[v + 2] as number
    );
  }

  public getBinPosition(): Vec3 {
    const adr = this.binBodyId * 3;
    return [
      this.data.xpos[adr + 0] as number,
      this.data.xpos[adr + 1] as number,
      this.data.xpos[adr + 2] as number,
    ];
  }

  public getEndEffectorPose(): { position: Vec3; zAxis: Vec3 } {
    const p = this.graspSiteId * 3;
    const m = this.graspSiteId * 9;
    const [ox, oy, oz] = GRASP_TCP_LOCAL_OFFSET;

    const m0 = this.data.site_xmat[m + 0] as number;
    const m1 = this.data.site_xmat[m + 1] as number;
    const m2 = this.data.site_xmat[m + 2] as number;
    const m3 = this.data.site_xmat[m + 3] as number;
    const m4 = this.data.site_xmat[m + 4] as number;
    const m5 = this.data.site_xmat[m + 5] as number;
    const m6 = this.data.site_xmat[m + 6] as number;
    const m7 = this.data.site_xmat[m + 7] as number;
    const m8 = this.data.site_xmat[m + 8] as number;

    return {
      position: [
        (this.data.site_xpos[p + 0] as number) + m0 * ox + m1 * oy + m2 * oz,
        (this.data.site_xpos[p + 1] as number) + m3 * ox + m4 * oy + m5 * oz,
        (this.data.site_xpos[p + 2] as number) + m6 * ox + m7 * oy + m8 * oz,
      ],
      zAxis: [m2, m5, m8],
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
      cubeYaw: this.getCubeYaw(),
      cubeLinearSpeed: this.getCubeLinearSpeed(),
      binPosition: this.getBinPosition(),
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

  // Advances exactly one 20 Hz control tick (25 MuJoCo steps at dt=0.002s) for headless benchmarks
  public stepControlTick(controller: Controller): {
    state: SimState;
    command: ControlCommand;
  } {
    const state = this.getState();
    const command = controller.compute(state);
    this.applyCommand(command);
    this.controlTickCount += 1;

    for (let i = 0; i < this.stepsPerControlTick; i++) {
      this.mujoco.mj_step(this.model, this.data);
      this.simTime += this.dt;
    }
    this.nextControlTime = this.simTime;

    return { state, command };
  }

  public step(
    realDt: number,
    controller: Controller,
    onControlTick?: ControlTickCallback
  ): void {
    const clampedDt = Math.min(Math.max(realDt, 0), 0.05);
    this.physicsAccumulator += clampedDt;

    while (this.physicsAccumulator >= this.dt) {
      if (this.simTime + 1e-9 >= this.nextControlTime) {
        const state = this.getState();
        const command = controller.compute(state);
        this.applyCommand(command);
        this.controlTickCount += 1;
        this.nextControlTime += CONTROL_DT;
        onControlTick?.(state, command);
      }

      this.mujoco.mj_step(this.model, this.data);
      this.simTime += this.dt;
      this.physicsAccumulator -= this.dt;
    }
  }
}