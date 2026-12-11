import './style.css';
import { loadYamSimulation } from './sim/mujocoLoader';
import { CONTROL_HZ, YamSimulator } from './sim/YamSimulator';
import { validateCubePlacement } from './sim/workspace';
import { ManualController } from './control/ManualController';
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

    const controller = new ManualController(
      sim.armActuators.map((a) => ({ min: a.min, max: a.max })),
      { min: sim.gripperActuator.min, max: sim.gripperActuator.max },
      homeCmd
    );

    const syncResetUI = (cmd: ReturnType<YamSimulator['resetToHome']>): void => {
      controller.setCommand(cmd);
      panel.setTargets(cmd);
    };

    const panel = new ControlPanel(
      panelEl,
      sim.armActuators,
      sim.gripperActuator,
      homeCmd,
      {
        onJointChange: (idx, val) => controller.setJointTarget(idx, val),
        onGripperChange: (val) => controller.setGripperTarget(val),
        onResetHome: () => syncResetUI(sim.resetToHome()),
        onDropTable: () => syncResetUI(sim.dropCubeAt(0.32, -0.05, 0.16)),
        onDropBin: () => syncResetUI(sim.dropCubeAt(0.28, 0.24, 0.18)),
      }
    );

    const renderer = new MujocoRenderer(viewport, sim.mujoco, sim.model);

    let notice: HudNotice = {
      text: 'Click inside the green zone on the table to place the cube',
      isError: false,
      expiresAt: Number.POSITIVE_INFINITY,
    };

    renderer.setTableClickHandler((x, y) => {
      const check = validateCubePlacement(x, y);
      if (check.valid) {
        sim.placeCubeAt(x, y);
        const msg = `Placed cube at (${x.toFixed(3)}, ${y.toFixed(3)}) m`;
        console.log(msg);
        notice = { text: msg, isError: false, expiresAt: performance.now() + 3000 };
      } else {
        renderer.flashRejectedPoint(x, y);
        const msg = `Rejected (${x.toFixed(3)}, ${y.toFixed(3)}): ${check.reason}`;
        console.warn(msg);
        notice = { text: msg, isError: true, expiresAt: performance.now() + 3000 };
      }
    });

    console.log(
      `Scene loaded: nq=${sim.model.nq}, nu=${sim.model.nu}, ngeom=${sim.model.ngeom}`
    );

    let lastTime = performance.now();

    const animate = (now: number): void => {
      requestAnimationFrame(animate);

      const frameDt = (now - lastTime) / 1000;
      lastTime = now;

      sim.step(frameDt, controller);

      const state = sim.getState();
      panel.updateActuals(state);

      if (hud) {
        const rate = state.time > 0.25 ? sim.getControlTickCount() / state.time : CONTROL_HZ;
        const [cx, cy, cz] = state.cubePosition;
        const activeNotice = now < notice.expiresAt ? notice : null;
        const statusHtml = activeNotice
          ? `<div class="hud-status ${activeNotice.isError ? 'hud-error' : 'hud-ok'}">${activeNotice.text}</div>`
          : '';
        hud.innerHTML =
          `<div>Ctrl: ${rate.toFixed(1)} Hz (${controller.name}) • ` +
          `Cube: (${cx.toFixed(3)}, ${cy.toFixed(3)}, ${cz.toFixed(3)}) m</div>${statusHtml}`;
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