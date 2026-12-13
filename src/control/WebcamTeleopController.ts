import type { ControlCommand, Controller, SimState } from './types';

export class WebcamTeleopController implements Controller {
  public readonly name = 'webcam-teleop';
  private holdCommand: ControlCommand;

  constructor(initialCommand: ControlCommand) {
    this.holdCommand = {
      jointTargets: [...initialCommand.jointTargets],
      gripperTarget: initialCommand.gripperTarget,
    };
  }

  public setHoldCommand(command: ControlCommand): void {
    this.holdCommand = {
      jointTargets: [...command.jointTargets],
      gripperTarget: command.gripperTarget,
    };
  }

  public holdFromState(state: SimState): void {
    this.holdCommand = {
      jointTargets: [...state.jointPositions],
      gripperTarget: state.gripperPosition,
    };
  }

  public compute(_state: SimState): ControlCommand {
    return {
      jointTargets: [...this.holdCommand.jointTargets],
      gripperTarget: this.holdCommand.gripperTarget,
    };
  }
}