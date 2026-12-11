import './style.css';
import { loadYamSimulation } from './sim/mujocoLoader';
import { CONTROL_HZ, YamSimulator } from './sim/YamSimulator';
import { validateCubePlacement } from './sim/workspace';
import type { Controller } from './control/types';
import { ManualController } from './control/ManualController';
import { computeDownwardTiltDeg, YamIK } from './control/YamIK';
import { IKTestController } from './control/IKTestController';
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
    let activeController: Controller = manualController;

    const renderer = new MujocoRenderer(viewport, sim.mujoco, sim.model);

    const switchToManual = (cmd?: ReturnType<YamSimulator['resetToHome']>): void => {
      const targetCmd = cmd ?? {
        jointTargets: sim.getState().jointPositions,
        gripperTarget: sim.getState().gripperPosition,
      };
      activeController = manualController;
      manualController.setCommand(targetCmd);
      panel.setTargets(targetCmd);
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
          sim.resetToHome();
          ikTestController.start(sim.getState().jointPositions);
          activeController = ikTestController;
          renderer.setIKMarkers(ikTestController.getMarkers());
        },
        onManualMode: () => {
          switchToManual();
        },
      }
    );

    let notice: HudNotice = {
      text: 'Click "Run 10-Pt IK Test" to verify IK reach & downward pose',
      isError: false,
      expiresAt: Number.POSITIVE_INFINITY,
    };

    renderer.setTableClickHandler((x, y) => {
      const check = validateCubePlacement(x, y);
      if (check.valid) {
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
      renderer.updateTcpMarker(state.eePosition, state.eeZAxis);

      if (activeController === ikTestController) {
        renderer.setIKMarkers(ikTestController.getMarkers());
        panel.setIKStatus(ikTestController.getSummaryText());
      }

      if (hud) {
        const rate =
          state.time > 0.25 ? sim.getControlTickCount() / state.time : CONTROL_HZ;
        const [ex, ey, ez] = state.eePosition;
        const tiltDeg = computeDownwardTiltDeg(state.eeZAxis);
        const activeNotice = now < notice.expiresAt ? notice : null;
        const statusHtml = activeNotice
          ? `<div class="hud-status ${activeNotice.isError ? 'hud-error' : 'hud-ok'}">${activeNotice.text}</div>`
          : '';
        hud.innerHTML =
          `<div>Ctrl: ${rate.toFixed(1)} Hz (${activeController.name}) • ` +
          `TCP: (${ex.toFixed(3)}, ${ey.toFixed(3)}, ${ez.toFixed(3)}) m • ` +
          `Tilt: ${tiltDeg.toFixed(1)}°</div>${statusHtml}`;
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