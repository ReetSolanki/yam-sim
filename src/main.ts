import './style.css';
import { loadYamSimulation } from './sim/mujocoLoader';
import { CONTROL_HZ, YamSimulator } from './sim/YamSimulator';
import { validateCubePlacement, WORKSPACE } from './sim/workspace';
import type { Controller, SimState } from './control/types';
import { ManualController } from './control/ManualController';
import { computeDownwardTiltDeg, YamIK } from './control/YamIK';
import { IKTestController } from './control/IKTestController';
import { PickPlaceController } from './control/PickPlaceController';
import { MujocoRenderer } from './render/MujocoRenderer';
import { ControlPanel } from './ui/ControlPanel';

interface HudNotice {
  text: string;
  isError: boolean;
  expiresAt: number;
}

interface GraspTrialSpec {
  label: string;
  x: number;
  y: number;
  yawDeg: number;
}

interface GraspTrialResult {
  trial: number;
  label: string;
  pos: string;
  yawDeg: number;
  maxSlipMm: number;
  dropSlipMm: number;
  inBin: boolean;
  passed: boolean;
  note: string;
}

const GRASP_STRESS_TRIALS: GraspTrialSpec[] = [
  { label: 'center-0deg', x: 0.30, y: -0.05, yawDeg: 0 },
  { label: 'outer-30deg', x: 0.35, y: -0.08, yawDeg: 30 },
  { label: 'inner-45deg', x: 0.20, y: -0.04, yawDeg: 45 },
  { label: 'far-right-20deg', x: 0.26, y: -0.23, yawDeg: 20 },
  { label: 'left-front--35deg', x: 0.14, y: 0.16, yawDeg: -35 },
  { label: 'near-bin-60deg', x: 0.33, y: 0.06, yawDeg: 60 },
];

function isCubeInBin(state: SimState): boolean {
  const [cx, cy, cz] = state.cubePosition;
  const { centerX, centerY } = WORKSPACE.bin;
  const innerLimit = 0.068; // 7 cm inner half-width minus small margin
  return (
    Math.abs(cx - centerX) <= innerLimit &&
    Math.abs(cy - centerY) <= innerLimit &&
    cz >= 0.015 &&
    cz <= 0.065
  );
}

async function init(): Promise<void> {
  const viewport = document.getElementById('viewport');
  const hud = document.getElementById('hud');
  const panelEl = document.getElementById('panel');

  if (!viewport || !panelEl) {
    throw new Error('Missing #viewport or #panel element');
  }

  try {
    const loaded = await loadYamSimulation();
    const sim = new YamSimulator(loaded);
    const homeCmd = sim.resetToHome();

    const manualController = new ManualController(
      sim.armActuators.map((a) => ({ min: a.min, max: a.max })),
      { min: sim.gripperActuator.min, max: sim.gripperActuator.max },
      homeCmd
    );

    const ik = new YamIK(sim.mujoco, sim.model, sim.armActuators, sim.graspSiteId);
    const ikTestController = new IKTestController(ik);
    const pickPlaceController = new PickPlaceController(ik, homeCmd.jointTargets);
    let activeController: Controller = manualController;

    const renderer = new MujocoRenderer(viewport, sim.mujoco, sim.model);

    // 6-trial grasp stress test state
    let graspStressActive = false;
    let graspTrialIdx = 0;
    let graspPhase: 'settle' | 'run' = 'settle';
    let graspResults: GraspTrialResult[] = [];

    const cancelGraspStress = (): void => {
      graspStressActive = false;
    };

    const startGraspTrial = (idx: number): void => {
      const spec = GRASP_STRESS_TRIALS[idx];
      const cmd = sim.dropCubeAt(
        spec.x,
        spec.y,
        0.024,
        (spec.yawDeg * Math.PI) / 180
      );
      pickPlaceController.reset();
      manualController.setCommand(cmd);
      activeController = manualController;
      graspTrialIdx = idx;
      graspPhase = 'settle';
      panel.setTestStatus(
        `Grasp ${idx + 1}/${GRASP_STRESS_TRIALS.length}: ${spec.label}`
      );
    };

    const switchToManual = (cmd?: ReturnType<YamSimulator['resetToHome']>): void => {
      cancelGraspStress();
      const targetCmd = cmd ?? {
        jointTargets: sim.getState().jointPositions,
        gripperTarget: sim.getState().gripperPosition,
      };
      pickPlaceController.reset();
      activeController = manualController;
      manualController.setCommand(targetCmd);
      panel.setTargets(targetCmd);
      panel.setFSMStatus(pickPlaceController.getStatus());
      renderer.setIKMarkers([]);
    };

    const panel = new ControlPanel(
      panelEl,
      sim.armActuators,
      sim.gripperActuator,
      homeCmd,
      {
        onJointChange: (idx, val) => {
          if (activeController !== manualController || graspStressActive) {
            switchToManual();
          }
          manualController.setJointTarget(idx, val);
        },
        onGripperChange: (val) => {
          if (activeController !== manualController || graspStressActive) {
            switchToManual();
          }
          manualController.setGripperTarget(val);
        },
        onResetHome: () => {
          switchToManual(sim.resetToHome());
          panel.setTestStatus('Tests: Ready');
        },
        onDropTable: () => {
          switchToManual(sim.dropCubeAt(0.32, -0.05, 0.16));
        },
        onDropBin: () => {
          switchToManual(sim.dropCubeAt(0.28, 0.24, 0.18));
        },
        onRunIKTest: () => {
          cancelGraspStress();
          pickPlaceController.reset();
          panel.setFSMStatus(pickPlaceController.getStatus());
          sim.resetToHome();
          ikTestController.start(sim.getState().jointPositions);
          activeController = ikTestController;
          renderer.setIKMarkers(ikTestController.getMarkers());
        },
        onRunPickPlace: () => {
          cancelGraspStress();
          renderer.setIKMarkers([]);
          pickPlaceController.start();
          activeController = pickPlaceController;
        },
        onRunGraspTest: () => {
          renderer.setIKMarkers([]);
          graspResults = [];
          graspStressActive = true;
          startGraspTrial(0);
        },
        onManualMode: () => {
          switchToManual();
        },
      }
    );

    let notice: HudNotice = {
      text: 'Click "Grasp Stress (6x)" to measure slip across rotated & edge placements',
      isError: false,
      expiresAt: Number.POSITIVE_INFINITY,
    };

    renderer.setTableClickHandler((x, y) => {
      const check = validateCubePlacement(x, y);
      if (check.valid) {
        if (
          graspStressActive ||
          (activeController === pickPlaceController && pickPlaceController.isRunning())
        ) {
          switchToManual();
        }
        sim.placeCubeAt(x, y);
        const msg = `Placed cube at (${x.toFixed(3)}, ${y.toFixed(3)}) m`;
        notice = { text: msg, isError: false, expiresAt: performance.now() + 3000 };
      } else {
        renderer.flashRejectedPoint(x, y);
        const msg = `Rejected (${x.toFixed(3)}, ${y.toFixed(3)}): ${check.reason}`;
        notice = { text: msg, isError: true, expiresAt: performance.now() + 3000 };
      }
    });

    let lastTime = performance.now();

    const animate = (now: number): void => {
      requestAnimationFrame(animate);

      const frameDt = (now - lastTime) / 1000;
      lastTime = now;

      sim.step(frameDt, activeController);

      const state = sim.getState();

      // Advance 6-trial grasp stress test
      if (graspStressActive) {
        if (graspPhase === 'settle' && state.time >= 0.25) {
          graspPhase = 'run';
          pickPlaceController.start();
          activeController = pickPlaceController;
        } else if (graspPhase === 'run') {
          const fsm = pickPlaceController.getStatus();
          if (fsm.state === 'DONE' || fsm.state === 'TIMEOUT') {
            const spec = GRASP_STRESS_TRIALS[graspTrialIdx];
            const inBin = isCubeInBin(state);
            const slipOk =
              !fsm.grasp.droppedDuringCarry && fsm.grasp.maxSlipMm <= 5.0;
            const passed = fsm.state === 'DONE' && inBin && slipOk;
            graspResults.push({
              trial: graspTrialIdx + 1,
              label: spec.label,
              pos: `(${spec.x.toFixed(2)}, ${spec.y.toFixed(2)})`,
              yawDeg: spec.yawDeg,
              maxSlipMm: Number(fsm.grasp.maxSlipMm.toFixed(2)),
              dropSlipMm: Number(fsm.grasp.maxDownwardSlipMm.toFixed(2)),
              inBin,
              passed,
              note:
                fsm.failureReason ??
                (fsm.grasp.droppedDuringCarry
                  ? 'dropped'
                  : !inBin
                    ? 'missed bin'
                    : slipOk
                      ? 'PASS'
                      : 'excess slip'),
            });

            if (graspTrialIdx + 1 < GRASP_STRESS_TRIALS.length) {
              startGraspTrial(graspTrialIdx + 1);
            } else {
              graspStressActive = false;
              const passCount = graspResults.filter((r) => r.passed).length;
              const worstSlip = Math.max(...graspResults.map((r) => r.maxSlipMm));
              panel.setTestStatus(
                `Grasp: ${passCount}/${graspResults.length} passed (max slip ${worstSlip.toFixed(1)} mm)`
              );
              console.table(graspResults);
            }
          }
        }
      }

      panel.updateActuals(state);
      if (activeController !== manualController) {
        panel.setTargets(sim.getAppliedCommand());
      }
      renderer.updateTcpMarker(state.eePosition, state.eeZAxis);

      if (activeController === ikTestController) {
        renderer.setIKMarkers(ikTestController.getMarkers());
        panel.setTestStatus(`IK: ${ikTestController.getSummaryText()}`);
      } else if (activeController === pickPlaceController) {
        panel.setFSMStatus(pickPlaceController.getStatus());
      }

      if (hud) {
        const rate =
          state.time > 0.25 ? sim.getControlTickCount() / state.time : CONTROL_HZ;
        const [cx, cy, cz] = state.cubePosition;
        const tiltDeg = computeDownwardTiltDeg(state.eeZAxis);
        const fsm = pickPlaceController.getStatus();

        const stateColor =
          fsm.state === 'DONE'
            ? '#6ef0ab'
            : fsm.state === 'TIMEOUT'
              ? '#ff7875'
              : activeController === pickPlaceController
                ? '#82b8ff'
                : '#b7c4d6';

        const slipTag =
          activeController === pickPlaceController
            ? ` • Slip: ${fsm.grasp.maxSlipMm.toFixed(1)} mm`
            : '';

        const stateLine =
          activeController === pickPlaceController
            ? `<div class="hud-state" style="color:${stateColor}">STATE: ${fsm.state}` +
              (fsm.stateTimeoutS > 0
                ? ` (${fsm.stateElapsedS.toFixed(1)}s / ${fsm.stateTimeoutS.toFixed(1)}s)`
                : ` (total ${fsm.totalElapsedS.toFixed(1)}s)`) +
              `${slipTag}` +
              (fsm.failureReason ? ` — ${fsm.failureReason}` : '') +
              `</div>`
            : '';

        const activeNotice = now < notice.expiresAt ? notice : null;
        const statusHtml = activeNotice
          ? `<div class="hud-status ${activeNotice.isError ? 'hud-error' : 'hud-ok'}">${activeNotice.text}</div>`
          : '';

        hud.innerHTML =
          `<div>Ctrl: ${rate.toFixed(1)} Hz (${activeController.name}) • ` +
          `Cube: (${cx.toFixed(3)}, ${cy.toFixed(3)}, ${cz.toFixed(3)}) m • ` +
          `Tilt: ${tiltDeg.toFixed(1)}°</div>${stateLine}${statusHtml}`;
      }

      renderer.sync(sim.data);
      renderer.render();
    };

    renderer.sync(sim.data);
    renderer.render();
    requestAnimationFrame(animate);
  } catch (error) {
    console.error('Failed to initialize YAM simulation:', error);
    if (hud) {
      hud.textContent = 'Failed to load YAM — check the console.';
    }
  }
}

init();