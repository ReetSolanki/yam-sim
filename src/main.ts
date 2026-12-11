import './style.css';
import { loadYamSimulation } from './sim/mujocoLoader';
import { CONTROL_HZ, YamSimulator } from './sim/YamSimulator';
import { validateCubePlacement } from './sim/workspace';
import type { Controller } from './control/types';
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

    const switchToManual = (cmd?: ReturnType<YamSimulator['resetToHome']>): void => {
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
          if (activeController !== manualController) {
            switchToManual();
          }
          manualController.setJointTarget(idx, val);
        },
        onGripperChange: (val) => {
          if (activeController !== manualController) {
            switchToManual();
          }
          manualController.setGripperTarget(val);
        },
        onResetHome: () => {
          switchToManual(sim.resetToHome());
          panel.setIKStatus('Ready');
        },
        onDropTable: () => {
          switchToManual(sim.dropCubeAt(0.32, -0.05, 0.16));
        },
        onDropBin: () => {
          switchToManual(sim.dropCubeAt(0.28, 0.24, 0.18));
        },
        onRunIKTest: () => {
          pickPlaceController.reset();
          panel.setFSMStatus(pickPlaceController.getStatus());
          sim.resetToHome();
          ikTestController.start(sim.getState().jointPositions);
          activeController = ikTestController;
          renderer.setIKMarkers(ikTestController.getMarkers());
        },
        onRunPickPlace: () => {
          renderer.setIKMarkers([]);
          pickPlaceController.start();
          activeController = pickPlaceController;
        },
        onManualMode: () => {
          switchToManual();
        },
      }
    );

    let notice: HudNotice = {
      text: 'Click inside the green zone to place the cube, then click "Pick & Place"',
      isError: false,
      expiresAt: Number.POSITIVE_INFINITY,
    };

    renderer.setTableClickHandler((x, y) => {
      const check = validateCubePlacement(x, y);
      if (check.valid) {
        if (activeController === pickPlaceController && pickPlaceController.isRunning()) {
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
      panel.updateActuals(state);
      if (activeController !== manualController) {
        panel.setTargets(sim.getAppliedCommand());
      }
      renderer.updateTcpMarker(state.eePosition, state.eeZAxis);

      if (activeController === ikTestController) {
        renderer.setIKMarkers(ikTestController.getMarkers());
        panel.setIKStatus(ikTestController.getSummaryText());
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

        const stateLine =
          activeController === pickPlaceController
            ? `<div class="hud-state" style="color:${stateColor}">STATE: ${fsm.state}` +
              (fsm.stateTimeoutS > 0
                ? ` (${fsm.stateElapsedS.toFixed(1)}s / ${fsm.stateTimeoutS.toFixed(1)}s)`
                : ` (total ${fsm.totalElapsedS.toFixed(1)}s)`) +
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