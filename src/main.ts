import './style.css';
import { loadYamSimulation } from './sim/mujocoLoader';
import { CONTROL_HZ, YamSimulator } from './sim/YamSimulator';
import { validateCubePlacement } from './sim/workspace';
import { checkPickPlaceSuccess, type SuccessCheckResult } from './sim/evaluation';
import { downloadJson, RunLogger, type RunLog } from './sim/RunLogger';
import type { TaskId } from './sim/tasks';
import type { Controller } from './control/types';
import { ManualController } from './control/ManualController';
import { computeDownwardTiltDeg, YamIK } from './control/YamIK';
import { IKTestController } from './control/IKTestController';
import { PickPlaceController } from './control/PickPlaceController';
import { WebcamTeleopController } from './control/WebcamTeleopController';
import { MujocoRenderer } from './render/MujocoRenderer';
import { ControlPanel } from './ui/ControlPanel';
import { WebcamManager } from './teleop/WebcamManager';
import { PoseTracker } from './teleop/PoseTracker';
import { clampToArmWorkspace, WristRetargeter } from './teleop/WristRetargeter';
import { TeleopPanel } from './ui/TeleopPanel';

interface HudNotice {
  text: string;
  isError: boolean;
  expiresAt: number;
}

interface BenchmarkSeedRow {
  seed: number;
  cubeX: number;
  cubeY: number;
  yawDeg: number;
  fsmState: string;
  durationS: number;
  maxSlipMm: number;
  success: boolean;
  reason: string;
}

interface BenchmarkSummary {
  totalRuns: number;
  passed: number;
  passRatePct: number;
  avgDurationS: number;
  maxSlipMm: number;
  elapsedWallS: number;
  rows: BenchmarkSeedRow[];
  failedLogs: RunLog[];
}

declare global {
  interface Window {
    __lastRunLog?: RunLog;
    __lastBenchmark?: BenchmarkSummary;
  }
}

const BENCHMARK_SEEDS = 100;
const MAX_TICKS_PER_RUN = 25 * CONTROL_HZ; // 25 s hard cap per episode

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
    let activeTask: TaskId = 'pick_place_bin';
    let currentSeed: number | null = 1;

    const initialReset = sim.reset(currentSeed);
    const homeCmd = initialReset.homeCommand;

    const manualController = new ManualController(
      sim.armActuators.map((a) => ({ min: a.min, max: a.max })),
      { min: sim.gripperActuator.min, max: sim.gripperActuator.max },
      homeCmd
    );

    const ik = new YamIK(sim.mujoco, sim.model, sim.armActuators, sim.graspSiteId);
    const ikTestController = new IKTestController(ik);
    const pickPlaceController = new PickPlaceController(ik, homeCmd.jointTargets);
    const teleopController = new WebcamTeleopController(ik, homeCmd);
    let activeController: Controller = manualController;

    const renderer = new MujocoRenderer(viewport, sim.mujoco, sim.model);

    let activeLogger: RunLogger | null = null;
    let lastRunLog: RunLog | null = null;
    let benchmarkRunning = false;
    let benchmarkCancelRequested = false;

    const finalizeLiveRun = (
      fsmState: string,
      failureReason: string | null,
      maxSlipMm: number
    ): void => {
      if (!activeLogger) return;
      const result: SuccessCheckResult = checkPickPlaceSuccess(sim.getState());
      lastRunLog = activeLogger.finalize(
        fsmState,
        failureReason,
        maxSlipMm,
        result
      );
      activeLogger = null;
      window.__lastRunLog = lastRunLog;
      panel.setLogAvailable(true);
      panel.setRunSuccessResult(result, lastRunLog.steps.length);
      console.log(
        `[RunLog] seed=${lastRunLog.seed} result=${result.success ? 'SUCCESS' : 'FAIL'} ` +
          `(${result.reason}), ticks=${lastRunLog.steps.length}, slip=${lastRunLog.maxSlipMm} mm`
      );
    };

    const switchToManual = (cmd?: ReturnType<YamSimulator['resetToHome']>): void => {
      benchmarkCancelRequested = true;
      activeLogger = null;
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

    const runBenchmark100 = async (): Promise<void> => {
      if (benchmarkRunning) {
        benchmarkCancelRequested = true;
        return;
      }

      benchmarkRunning = true;
      benchmarkCancelRequested = false;
      activeLogger = null;
      renderer.setIKMarkers([]);
      panel.setBenchmarkRunning(true);

      const wallStart = performance.now();
      const rows: BenchmarkSeedRow[] = [];
      const failedLogs: RunLog[] = [];
      let passed = 0;
      let totalDurationS = 0;
      let worstSlipMm = 0;

      for (let seed = 1; seed <= BENCHMARK_SEEDS; seed++) {
        if (benchmarkCancelRequested) break;

        currentSeed = seed;
        panel.setSeed(seed);
        const resetInfo = sim.reset(seed);
        const logger = new RunLogger(
          seed,
          pickPlaceController.name,
          CONTROL_HZ
        );

        pickPlaceController.reset();
        pickPlaceController.start(true);
        activeController = pickPlaceController;

        for (let tick = 0; tick < MAX_TICKS_PER_RUN; tick++) {
          const { state, command } = sim.stepControlTick(pickPlaceController);
          const fsm = pickPlaceController.getStatus();
          logger.recordStep(state, command, fsm.state);
          if (fsm.state === 'DONE' || fsm.state === 'TIMEOUT') {
            break;
          }
        }

        const finalState = sim.getState();
        const fsm = pickPlaceController.getStatus();
        const evalResult = checkPickPlaceSuccess(finalState);
        const runLog = logger.finalize(
          fsm.state,
          fsm.failureReason,
          fsm.grasp.maxSlipMm,
          evalResult
        );

        lastRunLog = runLog;
        window.__lastRunLog = runLog;
        panel.setLogAvailable(true);

        if (evalResult.success) {
          passed += 1;
        } else {
          failedLogs.push(runLog);
        }

        totalDurationS += runLog.durationS;
        worstSlipMm = Math.max(worstSlipMm, runLog.maxSlipMm);

        rows.push({
          seed,
          cubeX: Number(resetInfo.cubePose.x.toFixed(3)),
          cubeY: Number(resetInfo.cubePose.y.toFixed(3)),
          yawDeg: Number(((resetInfo.cubePose.yaw * 180) / Math.PI).toFixed(1)),
          fsmState: fsm.state,
          durationS: runLog.durationS,
          maxSlipMm: runLog.maxSlipMm,
          success: evalResult.success,
          reason: fsm.failureReason ?? evalResult.reason,
        });

        panel.setFSMStatus(fsm);
        panel.setEvalStatus(
          `Benchmark: ${seed}/${BENCHMARK_SEEDS} (${passed} passed)`
        );
        panel.updateActuals(finalState);
        panel.setTargets(sim.getAppliedCommand());
        renderer.updateTcpMarker(finalState.eePosition, finalState.eeZAxis);
        renderer.sync(sim.data);
        renderer.render();

        await new Promise<void>((resolve) => window.setTimeout(resolve, 0));
      }

      const elapsedWallS = (performance.now() - wallStart) / 1000;
      const completed = rows.length;
      const passRatePct = completed > 0 ? (passed / completed) * 100 : 0;
      const avgDurationS = completed > 0 ? totalDurationS / completed : 0;

      const summary: BenchmarkSummary = {
        totalRuns: completed,
        passed,
        passRatePct: Number(passRatePct.toFixed(1)),
        avgDurationS: Number(avgDurationS.toFixed(2)),
        maxSlipMm: Number(worstSlipMm.toFixed(2)),
        elapsedWallS: Number(elapsedWallS.toFixed(2)),
        rows,
        failedLogs,
      };
      window.__lastBenchmark = summary;

      benchmarkRunning = false;
      panel.setBenchmarkRunning(false);

      if (benchmarkCancelRequested) {
        panel.setEvalStatus(
          `Stopped at ${completed}/${BENCHMARK_SEEDS} (${passed} passed)`,
          'neutral'
        );
      } else {
        const metGoal = passed >= 95;
        panel.setEvalStatus(
          `100-Run: ${passed}/${completed} (${passRatePct.toFixed(0)}%) • max slip ${worstSlipMm.toFixed(1)} mm`,
          metGoal ? 'pass' : 'fail'
        );
        console.log(
          `[Benchmark] ${passed}/${completed} succeeded (${passRatePct.toFixed(1)}%) ` +
            `in ${elapsedWallS.toFixed(1)}s wall time (avg sim ${avgDurationS.toFixed(1)}s, max slip ${worstSlipMm.toFixed(2)} mm)`
        );
        const failures = rows.filter((r) => !r.success);
        if (failures.length > 0) {
          console.warn(`Failed seeds (${failures.length}):`);
          console.table(failures);
        } else {
          console.log('Zero failures across all 100 seeded runs!');
        }
      }
    };

    const panel = new ControlPanel(
      panelEl,
      sim.armActuators,
      sim.gripperActuator,
      homeCmd,
      currentSeed,
      activeTask,
      {
        onTaskChange: (taskId) => {
          activeTask = taskId;
          panel.setActiveTask(taskId);

          if (taskId === 'webcam_teleop') {
            benchmarkCancelRequested = true;
            activeLogger = null;
            pickPlaceController.reset();
            panel.setFSMStatus(pickPlaceController.getStatus());
            renderer.setIKMarkers([]);
            teleopController.clearTarget();
            teleopController.holdFromState(sim.getState());
            activeController = teleopController;
            void startTeleopCamera();
            notice = {
              text: 'Switched to Task 2: Webcam Teleop',
              isError: false,
              expiresAt: performance.now() + 3000,
            };
          } else {
            teleopController.clearTarget();
            stopTeleopCamera();
            switchToManual();
            notice = {
              text: 'Switched to Task 1: Pick & Place into Bin',
              isError: false,
              expiresAt: performance.now() + 3000,
            };
          }
        },
        onResetSeed: (seed) => {
          benchmarkCancelRequested = true;
          currentSeed = seed;
          const res = sim.reset(seed);
          switchToManual(res.homeCommand);
          const msg =
            `reset(${seed}) -> cube (${res.cubePose.x.toFixed(3)}, ` +
            `${res.cubePose.y.toFixed(3)}) m, yaw ${((res.cubePose.yaw * 180) / Math.PI).toFixed(1)}°`;
          console.log(msg);
          panel.setEvalStatus(`Seed ${seed} ready`);
          notice = { text: msg, isError: false, expiresAt: performance.now() + 4000 };
        },
        onJointChange: (idx, val) => {
          if (activeController !== manualController || benchmarkRunning) {
            switchToManual();
          }
          manualController.setJointTarget(idx, val);
        },
        onGripperChange: (val) => {
          if (activeController !== manualController || benchmarkRunning) {
            switchToManual();
          }
          manualController.setGripperTarget(val);
        },
        onResetHome: () => {
          currentSeed = null;
          const resetCmd = sim.resetToHome();
          if (activeTask === 'webcam_teleop') {
            teleopController.setHoldCommand(resetCmd);
            activeController = teleopController;
          } else {
            switchToManual(resetCmd);
            panel.setEvalStatus('Result: Reset home');
          }
        },
        onRunIKTest: () => {
          benchmarkCancelRequested = true;
          activeLogger = null;
          pickPlaceController.reset();
          panel.setFSMStatus(pickPlaceController.getStatus());
          sim.resetToHome();
          ikTestController.start(sim.getState().jointPositions);
          activeController = ikTestController;
          renderer.setIKMarkers(ikTestController.getMarkers());
        },
        onRunPickPlace: () => {
          if (benchmarkRunning) return;
          renderer.setIKMarkers([]);
          activeLogger = new RunLogger(
            currentSeed,
            pickPlaceController.name,
            CONTROL_HZ
          );
          panel.setEvalStatus('Running pick & place...');
          pickPlaceController.start(false);
          activeController = pickPlaceController;
        },
        onRunBenchmark100: () => {
          void runBenchmark100();
        },
        onDownloadLog: () => {
          if (!lastRunLog) return;
          const seedTag = lastRunLog.seed !== null ? `seed-${lastRunLog.seed}` : 'manual';
          downloadJson(`yam-run-${seedTag}.json`, lastRunLog);
        },
        onManualMode: () => {
          switchToManual();
        },
      }
    );

    const webcam = new WebcamManager();
    const poseTracker = new PoseTracker();
    const wristRetargeter = new WristRetargeter();

    const startTeleopCamera = async (): Promise<void> => {
      teleopPanel.setRetryVisible(false);
      teleopPanel.setStatus('Status: Starting camera & pose model...', 'paused');
      wristRetargeter.startCalibration();
      teleopController.clearTarget();
      try {
        await Promise.all([
          webcam.start(teleopPanel.getVideoElement()),
          poseTracker.ensureInitialized(),
        ]);
        if (activeTask !== 'webcam_teleop') {
          poseTracker.stop();
          webcam.stop();
          return;
        }
        teleopPanel.syncCanvasSize();
        poseTracker.start(
          teleopPanel.getVideoElement(),
          teleopPanel.getCanvasElement(),
          (snapshot) => {
            if (activeTask !== 'webcam_teleop') return;
            const retarget = wristRetargeter.update(
              snapshot,
              renderer.getCameraHorizontalBasis()
            );

            const ready =
              snapshot.tracked &&
              retarget.phase === 'ready' &&
              retarget.targetPos !== null;

            if (ready && retarget.targetPos) {
              teleopController.setTarget(retarget.targetPos, performance.now());
            } else {
              teleopController.clearTarget();
            }

            const ctrlStatus = teleopController.getStatus();
            const dotPos = ctrlStatus.jumpTestActive
              ? ctrlStatus.clampedTarget
              : retarget.targetPos
                ? clampToArmWorkspace(retarget.targetPos)
                : null;
            renderer.setTeleopTarget(
              dotPos,
              !ctrlStatus.jumpTestActive && retarget.inWorkspace
            );
            teleopPanel.updateReadout(snapshot, retarget, ctrlStatus);

            if (ctrlStatus.jumpTestActive) {
              teleopPanel.setStatus('Status: Active (jump safety test)', 'paused');
            } else if (!snapshot.tracked) {
              teleopPanel.setStatus('Status: Tracking lost (arm held)', 'lost');
            } else if (retarget.phase === 'calibrating') {
              teleopPanel.setStatus(
                `Status: Calibrating — hold neutral (${retarget.calibrationRemainingS.toFixed(1)}s)`,
                'paused'
              );
            } else {
              teleopPanel.setStatus('Status: Active', 'active');
            }
          }
        );
      } catch (err) {
        const message =
          err instanceof Error ? err.message : 'Camera or MediaPipe init failed';
        console.warn('[Teleop] Init error:', err);
        poseTracker.stop();
        webcam.stop();
        teleopController.clearTarget();
        renderer.setTeleopTarget(null);
        teleopPanel.setStatus(`Status: Tracking lost (${message})`, 'lost');
        teleopPanel.setRetryVisible(true);
      }
    };

    const stopTeleopCamera = (): void => {
      poseTracker.stop();
      webcam.stop();
      wristRetargeter.reset();
      teleopController.clearTarget();
      renderer.setTeleopTarget(null);
      teleopPanel.clearOverlay();
      teleopPanel.setRetryVisible(false);
      teleopPanel.setStatus('Status: Camera stopped', 'neutral');
    };

    const teleopPanel = new TeleopPanel(panel.getTask2Container(), {
      onRetryCamera: () => {
        if (activeTask === 'webcam_teleop') {
          void startTeleopCamera();
        }
      },
      onRecalibrate: () => {
        if (activeTask === 'webcam_teleop') {
          teleopController.clearTarget();
          wristRetargeter.startCalibration();
          teleopPanel.setStatus(
            'Status: Calibrating — hold neutral (2.0s)',
            'paused'
          );
        }
      },
      onTestJump: () => {
        if (activeTask === 'webcam_teleop') {
          teleopController.triggerJumpTest();
        }
      },
    });

    window.addEventListener('beforeunload', () => {
      poseTracker.dispose();
      webcam.stop();
    });

    let notice: HudNotice = {
      text: 'Use the Task selector to switch between Task 1 and Task 2',
      isError: false,
      expiresAt: Number.POSITIVE_INFINITY,
    };

    renderer.setTableClickHandler((x, y) => {
      if (benchmarkRunning) return;
      const check = validateCubePlacement(x, y);
      if (check.valid) {
        if (
          activeController === pickPlaceController &&
          pickPlaceController.isRunning()
        ) {
          switchToManual();
        }
        currentSeed = null;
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

      if (benchmarkRunning) {
        return;
      }

      sim.step(frameDt, activeController, (tickState, tickCmd) => {
        if (activeController === pickPlaceController && activeLogger) {
          activeLogger.recordStep(
            tickState,
            tickCmd,
            pickPlaceController.getStatus().state
          );
        }
      });

      const state = sim.getState();

      if (activeController === pickPlaceController && activeLogger) {
        const fsm = pickPlaceController.getStatus();
        if (fsm.state === 'DONE' || fsm.state === 'TIMEOUT') {
          finalizeLiveRun(fsm.state, fsm.failureReason, fsm.grasp.maxSlipMm);
        }
      }

      panel.updateActuals(state);
      if (activeController !== manualController) {
        panel.setTargets(sim.getAppliedCommand());
      }
      renderer.updateTcpMarker(state.eePosition, state.eeZAxis);

      if (activeController === ikTestController) {
        renderer.setIKMarkers(ikTestController.getMarkers());
        panel.setEvalStatus(`IK: ${ikTestController.getSummaryText()}`);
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
              ` • Slip: ${fsm.grasp.maxSlipMm.toFixed(1)} mm` +
              (fsm.failureReason ? ` — ${fsm.failureReason}` : '') +
              `</div>`
            : '';

        const activeNotice = now < notice.expiresAt ? notice : null;
        const statusHtml = activeNotice
          ? `<div class="hud-status ${activeNotice.isError ? 'hud-error' : 'hud-ok'}">${activeNotice.text}</div>`
          : '';

        const seedTag = currentSeed !== null ? `Seed: ${currentSeed} • ` : '';
        hud.innerHTML =
          `<div>${seedTag}Ctrl: ${rate.toFixed(1)} Hz (${activeController.name}) • ` +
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