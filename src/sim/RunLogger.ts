import type { ControlCommand, SimState, Vec3 } from '../control/types';
import type { SuccessCheckResult } from './evaluation';

export interface RunStepLog {
  t: number;
  fsmState: string;
  jointAngles: number[];
  gripperPosition: number;
  cubePosition: Vec3;
  binPosition: Vec3;
  action: {
    jointTargets: number[];
    gripperTarget: number;
  };
}

export interface RunLog {
  seed: number | null;
  controllerName: string;
  controlHz: number;
  startedAt: string;
  durationS: number;
  finalFsmState: string;
  failureReason: string | null;
  maxSlipMm: number;
  result: SuccessCheckResult | null;
  steps: RunStepLog[];
}

export class RunLogger {
  private readonly seed: number | null;
  private readonly controllerName: string;
  private readonly controlHz: number;
  private readonly startedAt: string;
  private readonly steps: RunStepLog[] = [];

  constructor(
    seed: number | null,
    controllerName: string,
    controlHz: number
  ) {
    this.seed = seed;
    this.controllerName = controllerName;
    this.controlHz = controlHz;
    this.startedAt = new Date().toISOString();
  }

  public recordStep(
    state: SimState,
    command: ControlCommand,
    fsmState: string
  ): void {
    this.steps.push({
      t: Number(state.time.toFixed(4)),
      fsmState,
      jointAngles: state.jointPositions.map((v) => Number(v.toFixed(5))),
      gripperPosition: Number(state.gripperPosition.toFixed(5)),
      cubePosition: [
        Number(state.cubePosition[0].toFixed(5)),
        Number(state.cubePosition[1].toFixed(5)),
        Number(state.cubePosition[2].toFixed(5)),
      ],
      binPosition: [
        Number(state.binPosition[0].toFixed(5)),
        Number(state.binPosition[1].toFixed(5)),
        Number(state.binPosition[2].toFixed(5)),
      ],
      action: {
        jointTargets: command.jointTargets.map((v) => Number(v.toFixed(5))),
        gripperTarget: Number(command.gripperTarget.toFixed(5)),
      },
    });
  }

  public finalize(
    finalFsmState: string,
    failureReason: string | null,
    maxSlipMm: number,
    result: SuccessCheckResult
  ): RunLog {
    const durationS =
      this.steps.length > 0 ? this.steps[this.steps.length - 1].t : 0;
    return {
      seed: this.seed,
      controllerName: this.controllerName,
      controlHz: this.controlHz,
      startedAt: this.startedAt,
      durationS: Number(durationS.toFixed(3)),
      finalFsmState,
      failureReason,
      maxSlipMm: Number(maxSlipMm.toFixed(2)),
      result,
      steps: this.steps,
    };
  }
}

export function downloadJson(filename: string, data: unknown): void {
  const blob = new Blob([JSON.stringify(data, null, 2)], {
    type: 'application/json',
  });
  const url = URL.createObjectURL(blob);
  const a = document.createElement('a');
  a.href = url;
  a.download = filename;
  a.click();
  URL.revokeObjectURL(url);
}