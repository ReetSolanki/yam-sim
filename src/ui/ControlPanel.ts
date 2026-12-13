import type { ControlCommand, SimState } from '../control/types';
import type { PickPlaceStatus } from '../control/PickPlaceController';
import type { SuccessCheckResult } from '../sim/evaluation';
import { TASKS, type TaskId } from '../sim/tasks';
import type { ActuatorInfo } from '../sim/YamSimulator';

interface SliderRow {
  input: HTMLInputElement;
  targetEl: HTMLSpanElement;
  actualEl: HTMLSpanElement;
}

export interface ControlPanelCallbacks {
  onTaskChange: (taskId: TaskId) => void;
  onResetSeed: (seed: number) => void;
  onJointChange: (jointIndex: number, value: number) => void;
  onGripperChange: (value: number) => void;
  onResetHome: () => void;
  onRunIKTest: () => void;
  onRunPickPlace: () => void;
  onRunBenchmark100: () => void;
  onDownloadLog: () => void;
  onManualMode: () => void;
}

export class ControlPanel {
  private readonly jointRows: SliderRow[] = [];
  private readonly gripperRow: SliderRow;
  private readonly taskSelect: HTMLSelectElement;
  private readonly task1Container: HTMLDivElement;
  private readonly task2Container: HTMLDivElement;
  private readonly seedInput: HTMLInputElement;
  private readonly fsmStatusEl: HTMLDivElement;
  private readonly evalStatusEl: HTMLDivElement;
  private readonly benchmarkBtn: HTMLButtonElement;
  private readonly downloadBtn: HTMLButtonElement;

  constructor(
    container: HTMLElement,
    armActuators: ActuatorInfo[],
    gripperActuator: ActuatorInfo,
    initialCommand: ControlCommand,
    initialSeed: number,
    initialTask: TaskId,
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

    // Task selector
    const taskRow = document.createElement('div');
    taskRow.className = 'task-row';
    const taskLabel = document.createElement('label');
    taskLabel.className = 'field-label';
    taskLabel.textContent = 'Task';
    this.taskSelect = document.createElement('select');
    this.taskSelect.className = 'task-select';
    TASKS.forEach((task) => {
      const opt = document.createElement('option');
      opt.value = task.id;
      opt.textContent = task.label;
      opt.disabled = !task.implemented;
      this.taskSelect.appendChild(opt);
    });
    this.taskSelect.value = initialTask;
    this.taskSelect.addEventListener('change', () => {
      callbacks.onTaskChange(this.taskSelect.value as TaskId);
    });
    taskRow.append(taskLabel, this.taskSelect);
    container.appendChild(taskRow);

    // Task 1 container (existing Pick & Place UI unchanged)
    this.task1Container = document.createElement('div');
    this.task1Container.className = 'task-section';
    container.appendChild(this.task1Container);

    const seedRow = document.createElement('div');
    seedRow.className = 'seed-row';
    seedRow.innerHTML = `
      <span class="field-label">Seed</span>
      <input type="number" class="seed-input" min="0" step="1" value="${initialSeed}" />
      <button type="button" class="btn-action" data-action="reset-seed">Reset(seed)</button>
    `;
    this.seedInput = seedRow.querySelector('.seed-input') as HTMLInputElement;
    (seedRow.querySelector('[data-action="reset-seed"]') as HTMLButtonElement)
      .addEventListener('click', () => {
        const parsed = Math.max(0, Math.floor(Number(this.seedInput.value) || 0));
        this.seedInput.value = String(parsed);
        callbacks.onResetSeed(parsed);
      });
    this.task1Container.appendChild(seedRow);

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
    this.task1Container.appendChild(mainRow);

    this.fsmStatusEl = document.createElement('div');
    this.fsmStatusEl.className = 'fsm-status fsm-idle';
    this.fsmStatusEl.textContent = 'State: IDLE';
    this.task1Container.appendChild(this.fsmStatusEl);

    const benchRow = document.createElement('div');
    benchRow.className = 'panel-actions';
    benchRow.innerHTML = `
      <button type="button" class="btn-primary" data-action="bench-100">Run 100 Seeds</button>
      <button type="button" class="btn-action" data-action="download-log" disabled>Download Log</button>
    `;
    this.benchmarkBtn = benchRow.querySelector(
      '[data-action="bench-100"]'
    ) as HTMLButtonElement;
    this.downloadBtn = benchRow.querySelector(
      '[data-action="download-log"]'
    ) as HTMLButtonElement;
    this.benchmarkBtn.addEventListener('click', () =>
      callbacks.onRunBenchmark100()
    );
    this.downloadBtn.addEventListener('click', () => callbacks.onDownloadLog());
    this.task1Container.appendChild(benchRow);

    this.evalStatusEl = document.createElement('div');
    this.evalStatusEl.className = 'ik-status';
    this.evalStatusEl.textContent = 'Result: Waiting for run';
    this.task1Container.appendChild(this.evalStatusEl);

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
    this.task1Container.appendChild(jointsGroup);

    const divider = document.createElement('div');
    divider.className = 'panel-divider';
    this.task1Container.appendChild(divider);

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
    this.task1Container.appendChild(gripperRow.element);

    const ikBtn = document.createElement('button');
    ikBtn.type = 'button';
    ikBtn.className = 'btn-action btn-full';
    ikBtn.textContent = 'Run 10-Pt IK Check';
    ikBtn.addEventListener('click', () => callbacks.onRunIKTest());
    this.task1Container.appendChild(ikBtn);

    // Task 2 container (empty placeholder panel for Step 2)
    this.task2Container = document.createElement('div');
    this.task2Container.className = 'task-section task2-panel';
    this.task2Container.innerHTML = `
      <div class="task2-empty">Webcam Teleop panel ready.</div>
    `;
    container.appendChild(this.task2Container);

    this.setActiveTask(initialTask);
  }

  public getTask2Container(): HTMLDivElement {
    return this.task2Container;
  }

  public setActiveTask(taskId: TaskId): void {
    this.taskSelect.value = taskId;
    this.task1Container.hidden = taskId !== 'pick_place_bin';
    this.task2Container.hidden = taskId !== 'webcam_teleop';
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

  public setSeed(seed: number): void {
    this.seedInput.value = String(seed);
  }

  public setBenchmarkRunning(running: boolean): void {
    this.benchmarkBtn.textContent = running ? 'Stop Benchmark' : 'Run 100 Seeds';
  }

  public setLogAvailable(available: boolean): void {
    this.downloadBtn.disabled = !available;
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

  public setEvalStatus(
    text: string,
    tone: 'neutral' | 'pass' | 'fail' = 'neutral'
  ): void {
    this.evalStatusEl.className =
      tone === 'pass'
        ? 'ik-status eval-pass'
        : tone === 'fail'
          ? 'ik-status eval-fail'
          : 'ik-status';
    this.evalStatusEl.textContent = text;
  }

  public setRunSuccessResult(
    result: SuccessCheckResult,
    stepCount: number
  ): void {
    if (result.success) {
      this.setEvalStatus(`SUCCESS (${stepCount} logged ticks)`, 'pass');
    } else {
      this.setEvalStatus(`FAIL: ${result.reason}`, 'fail');
    }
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