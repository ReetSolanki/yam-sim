# yam-sim

Browser-based pick-and-place simulator for the **I2RT YAM** 6-DOF robot arm built with **MuJoCo WASM**, **Three.js**, and **TypeScript**. Runs entirely client-side with 500 Hz physics and a decoupled 20 Hz control loop.

## Features

- **Pure Contact Grasping:** Physics-based MuJoCo contacts (`noslip_iterations="3"`) with no weld or attach hacks.
- **Custom Damped Least-Squares IK:** Solves downward-pointing poses for YAM's fingertip TCP (4.4 cm pad offset) and aligns the gripper parallel to the cube's faces.
- **Pick-and-Place FSM:** 20 Hz state machine with smoothstep Cartesian paths, base-yaw-first approach, per-state timeouts, and automatic jammed-gripper recovery (`RECOVER_RETREAT`).
- **Interactive Workspace:** Click inside the green reachable zone to place the cube, or control all 6 joints and the gripper directly via live sliders.
- **Evaluation & Logging:** Deterministic `reset(seed)`, code-based bin success check, 20 Hz trajectory JSON export, 10-point IK check, and a 100-seed benchmark runner.

## Quick Start

```bash
npm install
npm run dev
```

Open `[http://127.0.0.1:5173/](http://127.0.0.1:5173/)`. To type-check:

```bash
npx tsc --noEmit
```

## Controls

- **Click Table (Green Zone):** Drop the cube at any reachable tabletop position.
- **Pick & Place:** Run the autonomous pick-and-place pipeline on the current cube.
- **Seed + Reset(seed):** Deterministically spawn the cube at a reproducible `(x, y, yaw)`.
- **Run 100 Seeds:** Benchmark seeds `1..100` at 20 Hz / 500 Hz and print pass rate, slip, and failure details to the console.
- **Download Log:** Export the latest run's 20 Hz states, actions, and evaluation result as JSON.
- **Manual Sliders / Run 10-Pt IK Check:** Direct joint control or automated 10-point IK verification.

## Project Structure

```text
public/models/i2rt_yam/
  yam.xml                   # I2RT YAM arm model & meshes
  pick_place.xml            # Standalone scene (table, cube, bin, contact tuning)
src/
  sim/
    mujocoLoader.ts         # MuJoCo WASM initialization & asset loader
    YamSimulator.ts         # 500 Hz physics / 20 Hz control loop & reset(seed)
    workspace.ts            # Reachability bounds & seeded pose sampling
    evaluation.ts           # Code-based bin success evaluation
    RunLogger.ts            # 20 Hz episode logger & JSON export
  control/
    YamIK.ts                # Damped Least-Squares IK solver
    PickPlaceController.ts  # Pick-and-place FSM with timeouts & recovery
    IKTestController.ts     # 10-point IK verification controller
    ManualController.ts     # Slider-driven controller
  render/
    MujocoRenderer.ts       # Three.js viewport, workspace overlay & raycasting
  ui/
    ControlPanel.ts         # Controls, status badges & live joint sliders
  main.ts                   # App entry point & 100-seed benchmark runner
```