import type { ControlCommand, Controller, SimState } from './types';

export interface RangeLimit {
  min: number;
  max: number;
}

function clamp(value: number, min: number, max: number): number {
  return Math.min(Math.max(value, min), max);
}

export class ManualController implements Controller {
  public readonly name = 'manual';
  private readonly jointLimits: RangeLimit[];
  private readonly gripperLimit: RangeLimit;
  private jointTargets: number[];
  private gripperTarget: number;

  constructor(
    jointLimits: RangeLimit[],
    gripperLimit: RangeLimit,
    initialCommand: ControlCommand
  ) {
    this.jointLimits = jointLimits;
    this.gripperLimit = gripperLimit;
    this.jointTargets = initialCommand.jointTargets.map((v, i) =>
      clamp(v, jointLimits[i].min, jointLimits[i].max)
    );
    this.gripperTarget = clamp(
      initialCommand.gripperTarget,
      gripperLimit.min,
      gripperLimit.max
    );
  }

  public setJointTarget(index: number, value: number): void {
    const limit = this.jointLimits[index];
    if (!limit) return;
    this.jointTargets[index] = clamp(value, limit.min, limit.max);
  }

  public setGripperTarget(value: number): void {
    this.gripperTarget = clamp(
      value,
      this.gripperLimit.min,
      this.gripperLimit.max
    );
  }

  public setCommand(command: ControlCommand): void {
    this.jointTargets = command.jointTargets.map((v, i) =>
      clamp(v, this.jointLimits[i].min, this.jointLimits[i].max)
    );
    this.gripperTarget = clamp(
      command.gripperTarget,
      this.gripperLimit.min,
      this.gripperLimit.max
    );
  }

  public getCommand(): ControlCommand {
    return {
      jointTargets: [...this.jointTargets],
      gripperTarget: this.gripperTarget,
    };
  }

  public compute(_state: SimState): ControlCommand {
    return this.getCommand();
  }
}