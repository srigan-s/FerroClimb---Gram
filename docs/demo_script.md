# Two-minute interview demonstration

## Before the interview

On Ubuntu 24.04 with ROS 2 Jazzy and Gazebo Harmonic installed:

```bash
source /opt/ros/jazzy/setup.bash
cd <repo>/ros2_ws
colcon build
source install/setup.bash
ros2 launch ferroclimb_bringup demo.launch.py
```

Optionally start `dashboard/bridge/bridge.py` and the Vite frontend in separate terminals.

## Narration

**0:00–0:20 — Architecture.** Point out the primitive six-leg model, steel floor/wall, foot frames, IMU, and active-surface frame. Explain that mission coordination, estimation, control, safety, adhesion, and telemetry are separate nodes.

**0:20–0:45 — Floor gait.** Watch the robot move toward the wall while the leg controller cycles in tripod mode. Be explicit that net floor traction is supplied by one bounded Gazebo-side approach wrench; the analytical IK, smooth quintic trajectories, and release guards remain observable controller behavior.

**0:45–1:15 — Transition logic.** Show `/gait/transition_state` advancing through individual placement and verification states. Explain why gravity is projected in a surface-relative frame instead of assuming body Z is vertical. Do not present the current magnetic state model as a validated physical wall climb.

**1:15–1:40 — Injected failure.** During `INJECT_TEST_FAILURE`, the mission calls `/faults/inject` for `middle_right_magnet`. The foot card turns red, its failure reason becomes observable, the estimator removes it from reliable support, and safety enters recovery. No additional foot is released.

**1:40–1:55 — Recovery.** The robot holds on the remaining valid support region, clears/repositions the failed contact, verifies its adhesion/load, and continues at reduced speed. If support were unsafe, the same path would hold or latch an e-stop instead.

**1:55–2:00 — Evidence.** Open the generated CSV/JSON and plots. Stress that every displayed number comes from recorded topics, and that the adhesion model is explicitly an engineering approximation—not hardware validation.

## Useful inspection commands

```bash
ros2 topic echo /safety/state
ros2 topic echo /adhesion/states
ros2 topic echo /stability/state
ros2 topic echo /gait/transition_state
```
