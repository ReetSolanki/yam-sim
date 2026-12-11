import type { ControlCommand, SimState } from '../control/types';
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
  onManualMode: () => void;
}

export class ControlPanel {
  private readonly jointRows: SliderRow[] = [];
  private readonly gripperRow: SliderRow;
  private readonly ikStatusEl: HTMLDivElement;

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

    const ikRow = document.createElement('div');
    ikRow.className = 'panel-actions';
    ikRow.innerHTML = `
      <button type="button" class="btn-primary" data-action="ik-test">Run 10-Pt IK Test</button>
      <button type="button" class="btn-action" data-action="manual">Manual Sliders</button>
    `;
    (ikRow.querySelector('[data-action="ik-test"]') as HTMLButtonElement)
      .addEventListener('click', () => callbacks.onRunIKTest());
    (ikRow.querySelector('[data-action="manual"]') as HTMLButtonElement)
      .addEventListener('click', () => callbacks.onManualMode());
    container.appendChild(ikRow);

    this.ikStatusEl = document.createElement('div');
    this.ikStatusEl.className = 'ik-status';
    this.ikStatusEl.textContent = 'IK Test: Ready';
    container.appendChild(this.ikStatusEl);

    const dropRow = document.createElement('div');
    dropRow.className = 'panel-actions';
    dropRow.innerHTML = `
      <button type="button" class="btn-action" data-action="table">Drop on Table</button>
      <button type="button" class="btn-action" data-action="bin">Drop in Bin</button>
    `;
    (dropRow.querySelector('[data-action="table"]') as HTMLButtonElement)
      .addEventListener('click', () => callbacks.onDropTable());
    (dropRow.querySelector('[data-action="bin"]') as HTMLButtonElement)
      .addEventListener('click', () => callbacks.onDropBin());
    container.appendChild(dropRow);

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

  public setIKStatus(text: string): void {
    this.ikStatusEl.textContent = `IK Test: ${text}`;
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