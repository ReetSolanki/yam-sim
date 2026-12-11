import type { ControlCommand, SimState } from '../control/types';
import type { PickPlaceStatus } from '../control/PickPlaceController';
import type { ActuatorInfo } from '../sim/YamSimulator';

interface SliderRow {
  input: HTMLInputElement;
  targetEl: HTMLSpanElement;
  actualEl: HTMLSpanElement;
}

export interface ControlPanelCallbacks {
  onJointChange: (jointIndex: number, value: number) => void;
  onGripperChange: (value: number) => void;
  onResetHome: () => void;
  onDropTable: () => void;
  onDropBin: () => void;
  onRunIKTest: () => void;
  onRunPickPlace: () => void;
  onRunGraspTest: () => void;
  onManualMode: () => void;
}

export class ControlPanel {
  private readonly jointRows: SliderRow[] = [];
  private readonly gripperRow: SliderRow;
  private readonly fsmStatusEl: HTMLDivElement;
  private readonly testStatusEl: HTMLDivElement;

  constructor(
    container: HTMLElement,
    armActuators: ActuatorInfo[],
    gripperActuator: ActuatorInfo,
    initialCommand: ControlCommand,
    callbacks: ControlPanelCallbacks
  ) {
    container.innerHTML = '';

    const header = document.createElement('div');
    header.className = 'panel-header';
    header.innerHTML = `
      <span>YAM Control</span>
      <button type="button" class="btn-reset">Reset Home</button>
    `;
    (header.querySelector('.btn-reset') as HTMLButtonElement)
      .addEventListener('click', () => callbacks.onResetHome());
    container.appendChild(header);

    const mainRow = document.createElement('div');
    mainRow.className = 'panel-actions';
    mainRow.innerHTML = `
      <button type="button" class="btn-pick" data-action="pick-place">Pick &amp; Place</button>
      <button type="button" class="btn-action" data-action="manual">Manual Sliders</button>
    `;
    (mainRow.querySelector('[data-action="pick-place"]') as HTMLButtonElement)
      .addEventListener('click', () => callbacks.onRunPickPlace());
    (mainRow.querySelector('[data-action="manual"]') as HTMLButtonElement)
      .addEventListener('click', () => callbacks.onManualMode());
    container.appendChild(mainRow);

    this.fsmStatusEl = document.createElement('div');
    this.fsmStatusEl.className = 'fsm-status fsm-idle';
    this.fsmStatusEl.textContent = 'State: IDLE';
    container.appendChild(this.fsmStatusEl);

    const toolsRow = document.createElement('div');
    toolsRow.className = 'panel-actions';
    toolsRow.innerHTML = `
      <button type="button" class="btn-primary" data-action="grasp-test">Grasp Stress (6x)</button>
      <button type="button" class="btn-action" data-action="ik-test">10-Pt IK Test</button>
    `;
    (toolsRow.querySelector('[data-action="grasp-test"]') as HTMLButtonElement)
      .addEventListener('click', () => callbacks.onRunGraspTest());
    (toolsRow.querySelector('[data-action="ik-test"]') as HTMLButtonElement)
      .addEventListener('click', () => callbacks.onRunIKTest());
    container.appendChild(toolsRow);

    this.testStatusEl = document.createElement('div');
    this.testStatusEl.className = 'ik-status';
    this.testStatusEl.textContent = 'Tests: Ready';
    container.appendChild(this.testStatusEl);

    const jointsGroup = document.createElement('div');
    jointsGroup.className = 'panel-group';

    armActuators.forEach((act, idx) => {
      const row = this.createSliderRow(
        act.label,
        act.min,
        act.max,
        0.01,
        initialCommand.jointTargets[idx],
        'rad',
        (val) => callbacks.onJointChange(idx, val)
      );
      this.jointRows.push(row.controls);
      jointsGroup.appendChild(row.element);
    });
    container.appendChild(jointsGroup);

    const divider = document.createElement('div');
    divider.className = 'panel-divider';
    container.appendChild(divider);

    const gripperRow = this.createSliderRow(
      gripperActuator.label,
      gripperActuator.min,
      gripperActuator.max,
      0.0005,
      initialCommand.gripperTarget,
      'm',
      (val) => callbacks.onGripperChange(val)
    );
    this.gripperRow = gripperRow.controls;
    container.appendChild(gripperRow.element);

    const dropRow = document.createElement('div');
    dropRow.className = 'panel-actions';
    dropRow.style.marginTop = '10px';
    dropRow.style.marginBottom = '0';
    dropRow.innerHTML = `
      <button type="button" class="btn-action" data-action="table">Reset Cube</button>
      <button type="button" class="btn-action" data-action="bin">Drop in Bin</button>
    `;
    (dropRow.querySelector('[data-action="table"]') as HTMLButtonElement)
      .addEventListener('click', () => callbacks.onDropTable());
    (dropRow.querySelector('[data-action="bin"]') as HTMLButtonElement)
      .addEventListener('click', () => callbacks.onDropBin());
    container.appendChild(dropRow);
  }

  private createSliderRow(
    label: string,
    min: number,
    max: number,
    step: number,
    initialValue: number,
    unit: string,
    onChange: (value: number) => void
  ): { element: HTMLDivElement; controls: SliderRow } {
    const precision = unit === 'm' ? 4 : 2;
    const wrapper = document.createElement('div');
    wrapper.className = 'slider-row';

    const top = document.createElement('div');
    top.className = 'slider-label-row';

    const nameEl = document.createElement('span');
    nameEl.className = 'slider-name';
    nameEl.textContent = label;

    const valuesEl = document.createElement('span');
    valuesEl.className = 'slider-values';

    const targetEl = document.createElement('span');
    targetEl.className = 'val-target';
    targetEl.textContent = `tgt ${initialValue.toFixed(precision)}`;

    const actualEl = document.createElement('span');
    actualEl.className = 'val-actual';
    actualEl.textContent = `act ${initialValue.toFixed(precision)} ${unit}`;

    valuesEl.append(targetEl, ' / ', actualEl);
    top.append(nameEl, valuesEl);

    const input = document.createElement('input');
    input.type = 'range';
    input.min = String(min);
    input.max = String(max);
    input.step = String(step);
    input.value = String(initialValue);

    input.addEventListener('input', () => {
      const value = Number(input.value);
      targetEl.textContent = `tgt ${value.toFixed(precision)}`;
      onChange(value);
    });

    const limits = document.createElement('div');
    limits.className = 'slider-limits';
    limits.innerHTML = `<span>${min.toFixed(precision)}</span><span>${max.toFixed(precision)} ${unit}</span>`;

    wrapper.append(top, input, limits);
    return {
      element: wrapper,
      controls: { input, targetEl, actualEl },
    };
  }

  public setFSMStatus(status: PickPlaceStatus): void {
    let cls = 'fsm-running';
    if (status.state === 'IDLE') cls = 'fsm-idle';
    else if (status.state === 'DONE') cls = 'fsm-done';
    else if (status.state === 'TIMEOUT') cls = 'fsm-timeout';

    this.fsmStatusEl.className = `fsm-status ${cls}`;
    if (status.state === 'TIMEOUT' && status.failureReason) {
      this.fsmStatusEl.textContent = `TIMEOUT: ${status.failureReason}`;
    } else if (status.state === 'DONE') {
      this.fsmStatusEl.textContent =
        `State: DONE (${status.totalElapsedS.toFixed(1)}s, slip ${status.grasp.maxSlipMm.toFixed(1)} mm)`;
    } else if (status.state === 'IDLE') {
      this.fsmStatusEl.textContent = 'State: IDLE';
    } else {
      this.fsmStatusEl.textContent =
        `State: ${status.state} (${status.stateElapsedS.toFixed(1)}/${status.stateTimeoutS.toFixed(1)}s)`;
    }
  }

  public setTestStatus(text: string): void {
    this.testStatusEl.textContent = text;
  }

  public setTargets(command: ControlCommand): void {
    command.jointTargets.forEach((val, idx) => {
      const row = this.jointRows[idx];
      if (!row) return;
      row.input.value = String(val);
      row.targetEl.textContent = `tgt ${val.toFixed(2)}`;
    });

    this.gripperRow.input.value = String(command.gripperTarget);
    this.gripperRow.targetEl.textContent = `tgt ${command.gripperTarget.toFixed(4)}`;
  }

  public updateActuals(state: SimState): void {
    state.jointPositions.forEach((val, idx) => {
      const row = this.jointRows[idx];
      if (!row) return;
      row.actualEl.textContent = `act ${val.toFixed(2)} rad`;
    });

    this.gripperRow.actualEl.textContent = `act ${state.gripperPosition.toFixed(4)} m`;
  }
}