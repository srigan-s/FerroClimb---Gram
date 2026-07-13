# FerroClimb implementation checklist

The repository is developed in phases. `[x]` means verified in the current environment; `[~]` means implemented but requires Ubuntu/ROS 2 to verify.

## Phase 1 — Repository and build

- [x] Create workspace and package layout.
- [x] Define typed messages and services.
- [x] Add Ubuntu setup/build scripts and CI.
- [ ] Build with `colcon` (blocked locally: ROS 2/colcon are not installed on this Windows host).

## Phase 2 — Robot simulation

- [~] Add modular 18-DOF Xacro robot, sensors, ros2_control, steel world, RViz, and launch.
- [ ] Verify Gazebo/RViz runtime on Ubuntu 24.04 with ROS 2 Jazzy.

## Phase 3 — Kinematics and walking

- [~] Implement FK/IK, smooth trajectories, stand/tripod/ripple controller, and tests.

## Phase 4 — Adhesion

- [~] Implement finite-load, contact- and orientation-gated adhesion state and configuration. Physics-rate magnetic contact wrenches remain future work; the current world has one bounded model-level approach wrench.

## Phase 5 — Stability and safety

- [~] Implement support-region library, estimator, markers, and latched safety supervisor.

## Phase 6 — Wall transition

- [~] Implement explicit guarded floor-to-wall transition FSM.

## Phase 7 — Fault recovery

- [x] Verify the deterministic headless fault/recovery regression scenario.
- [~] Verify ROS/Gazebo fault injection, detection, hold/recovery/abort behavior, and measured metrics.

## Phase 8 — Telemetry and presentation

- [x] Build and type-check the React/Vite dashboard.
- [x] Execute Python syntax compilation and the headless mission/telemetry report path.
- [~] Record CSV/JSON and rosbag telemetry, analysis plots, ROS bridge, and visualization in a Jazzy run.

## Verification record

- Environment inspected 2026-07-13: empty Git repository; Node.js and Git available; ROS 2, colcon, CMake, a C++ compiler, and an installed Python interpreter are absent.
- Portable Python 3.12 syntax compilation: PASS.
- Headless reference mission: PASS (success, 50 ms deterministic detection latency, 2.7 s recovery, 0 emergency stops).
- Frontend `npm run typecheck`: PASS; `npm run build`: PASS.
- XML/package/Xacro/SDF well-formedness check: PASS.
- ROS/Gazebo build and runtime: BLOCKED by missing local Ubuntu/ROS toolchain; CI is configured for Ubuntu 24.04/Jazzy.
