# FerroClimb

**Fault-Tolerant Magnetic Hexapod Autonomy Testbed**

FerroClimb is a ROS 2 Jazzy portfolio project for a meter-scale, 18-DOF hexapod that approaches a steel wall, transfers support from floor to wall, climbs, detects a disabled magnetic foot, and recovers without releasing another foot from an unsafe support configuration.

This repository contains executable control and safety logic—not a rendered-only animation. Kinematics, finite adhesion loads, support-region validation, fault injection, recovery sequencing, telemetry, and safety decisions are implemented as testable components. The current adhesion integration uses a documented constrained-contact approximation and is **not validated hardware physics**.

> Demo media: run the two-minute procedure in [docs/demo_script.md](docs/demo_script.md), then replace `docs/images/demo.gif` with a captured run. No fabricated simulation capture is included.

## Architecture

```mermaid
flowchart LR
  GZ[Gazebo Harmonic\nsteel floor + wall] --> SEN[IMU, joints, foot contacts]
  SEN --> EST[State estimator\nsurface-relative frame]
  EST --> STAB[Stability validator]
  STAB --> GAIT[Guarded gait + transition FSM]
  GAIT --> CTRL[ros2_control trajectories]
  CTRL --> ROBOT[18-DOF hexapod]
  ROBOT --> GZ
  ADH[Finite-load adhesion manager] --> STAB
  MISSION[Mission manager] --> GAIT
  FAULT[Fault injector] --> ADH
  SAFE[Safety supervisor] -. monitors .-> EST
  SAFE -. monitors .-> STAB
  SAFE -. monitors .-> ADH
  SAFE -. gates .-> GAIT
  TEL[Telemetry] -. records .-> EST
  TEL -. records .-> STAB
  TEL -. records .-> SAFE
  TEL -. records .-> MISSION
```

The safety supervisor is deliberately a separate C++ node. It can reduce speed, hold, enter recovery, or latch an emergency stop based on stale data, support count, stability margin, slip, adhesion utilization, tilt, joint limits, and heartbeat age.

## Packages and node graph

| Package | Main responsibility | Nodes / libraries |
|---|---|---|
| `ferroclimb_interfaces` | Typed boundaries | 5 messages, 5 services |
| `ferroclimb_description` | Modular six-leg Xacro | 18 joints, IMU, six contact sensors, ros2_control |
| `ferroclimb_simulation` | Steel world and adhesion state | `adhesion_manager` |
| `ferroclimb_estimation` | Complementary attitude and support estimate | `state_estimator_node` |
| `ferroclimb_control` | IK/FK, stability, trajectories, transition FSM | `gait_controller_node`, reusable C++ libraries |
| `ferroclimb_safety` | Independent threshold policy and e-stop latch | `safety_supervisor_node` |
| `ferroclimb_mission` | Mission sequence and controlled fault injection | `mission_manager`, `fault_injector` |
| `ferroclimb_telemetry` | Observed CSV/JSON metrics | `telemetry_recorder` |
| `ferroclimb_bringup` | Full graph | `demo.launch.py` |

Key topics are `/adhesion/states`, `/stability/state`, `/mission/state`, `/safety/state`, `/gait/state`, `/gait/transition_state`, `/estimation/odometry`, `/joint_states`, and `/imu/data`. Services include `/adhesion/set`, `/mission/command`, `/faults/inject`, and `/safety/reset_emergency_stop`.

## Adhesion model

An attachment is accepted only when contact exists, distance is at most 12 mm, and the attachment axis is within 20° of the surface normal. Normal and shear force are independently finite. A conservative utilization is

$$u = \max\left(\frac{|F_n|}{F_{n,\max}},\frac{\|F_t\|}{F_{t,\max}}\right).$$

At the configured slip threshold, the foot becomes unreliable and is excluded from the support region. Every rejection includes an observable reason. Parameters live in `ferroclimb_simulation/config/adhesion.yaml`.

Gazebo supplies rigid-body collision and friction. The default world defines exactly one bounded model wrench that moves the robot in world +X toward the wall without setting pose or velocity. It is configured in the SDF, so motion does not depend on a ROS timer, odometry, mission state, or bridge startup. The adhesion manager publishes finite-capacity contact state for the autonomy and fault-management demonstration; per-foot magnetic attraction is not yet coupled back into Gazebo physics. See [docs/adhesion_model.md](docs/adhesion_model.md).

## Stability mathematics

Reliable contacts are projected into an orthonormal active-surface basis. Their 2-D convex hull is the support polygon $P$. The center of mass $c$ is projected along gravity $g$ onto the surface plane $(o,n)$:

$$c_p = c + t g, \qquad t = \frac{(o-c)\cdot n}{g\cdot n}.$$

For each counter-clockwise polygon edge $a_i \rightarrow b_i$, signed inward distance is

$$d_i = \frac{(b_i-a_i) \times (c_p-a_i)}{\|b_i-a_i\|}.$$

The stability margin is $m=\min_i d_i$. A move is allowed only when the predicted polygon after release has at least three reliable contacts and $m \ge m_{required}$. Slipping or overloaded magnets are removed before the hull is formed. The same calculation is used on horizontal and vertical surfaces through the active-surface frame.

## Control and recovery

The controller supports stand, tripod, ripple, approach, transition, climb, recovery, and controlled-stop modes. Each candidate release is checked before motion. Quintic interpolation produces zero velocity and acceleration at swing endpoints; analytical IK rejects unreachable or out-of-limit targets.

The transition is explicit: approach → align → front-foot placement/verification → center-of-mass shift → middle-foot placement → body rotation → support transfer → vertical verification → climb. A failed guard holds the current state; a fault or timeout moves to recovery/failure rather than skipping ahead.

During the standard fault test, `middle_right_magnet` is disabled through `/faults/inject`. The foot is marked slipping/unreliable, safety enters `RECOVERY`, additional releases stop, and the mission holds on five contacts. The fault is cleared, attachment is reverified, and climbing resumes at caution speed. See [docs/control_design.md](docs/control_design.md).

## Install and build (Ubuntu 24.04 / WSL2)

```bash
git clone <repository-url> ferroclimb
cd ferroclimb
bash scripts/setup_ubuntu.sh
source /opt/ros/jazzy/setup.bash
cd ros2_ws
colcon build --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
source install/setup.bash
```

For WSL2, enable WSLg (Windows 11), update the WSL kernel, and give the distribution adequate memory. When the workspace is under `/mnt/c`, use the normal copied install shown above; `--symlink-install` can leave stale or missing data-file links on the Windows-mounted filesystem. Software rendering can be selected with `LIBGL_ALWAYS_SOFTWARE=1` when GPU forwarding is unreliable.

## Run

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
ros2 launch ferroclimb_bringup demo.launch.py
```

Headless simulator and no rosbag:

```bash
ros2 launch ferroclimb_bringup demo.launch.py gui:=false record:=false
```

ROS-independent regression scenario (clearly labels output `HEADLESS_REFERENCE`):

```bash
PYTHONPATH=ros2_ws/src/ferroclimb_mission python3 -m ferroclimb_mission.core --output run_outputs/headless
python3 scripts/analyze_run.py run_outputs/headless
```

Manual fault injection:

```bash
ros2 service call /faults/inject ferroclimb_interfaces/srv/InjectFault \
  "{component: 'front_left_magnet', fault_type: 'disabled', magnitude: 0.0, duration: 0.0}"
```

## Test

```bash
cd ros2_ws
colcon build
colcon test --event-handlers console_direct+
colcon test-result --verbose

cd ../dashboard/frontend
npm install
npm run typecheck
npm run build
```

CI performs the Jazzy build and tests on Ubuntu 24.04. This Windows checkout cannot run them without WSL/ROS; the limitation is recorded in `PLAN.md` rather than presenting unexecuted tests as passing.

## Telemetry and dashboard

The launch records a rosbag under `run_outputs/latest` and the telemetry node writes a CSV plus JSON report from observed topics. `scripts/analyze_run.py` generates stability/support/load plots, estimator error when available, and an event JSON file. Values printed from a run are measured; this README intentionally contains no invented example result.

Run the optional dashboard after the ROS graph starts:

```bash
python3 dashboard/bridge/bridge.py
cd dashboard/frontend && npm install && npm run dev
```

The browser binds to a loopback-only WebSocket, consumes live ROS messages, and sends validated mission/fault service requests. It never manipulates Gazebo directly.

## Design trade-offs and limitations

- Primitive geometry makes contacts and frame relationships inspectable, but does not represent a manufacturable leg.
- The complementary filter is deterministic and explainable; position drift is not globally corrected.
- Support polygons are quasi-static. Dynamic tipping moments and compliant contact require a wrench-cone model.
- Adhesion is a constrained-contact approximation, not a validated electromagnetic model or real hardware safety case.
- Magnetic attraction is currently an observable finite-load state model, not a field solution or a physics constraint; contact-normal feedback and equal/opposite reaction-wrench validation remain future work.
- The guaranteed floor approach uses one bounded, simulation-only body wrench because the primitive feet and Coulomb contact do not produce repeatable open-loop traction. It provides a real physics force, not pose animation, but physical wall transfer and climbing still require a physics-rate whole-body/adhesion plugin.
- Ground truth is reserved for evaluation and is not wired into controller input.
- A ceiling transition and thermal magnet model are future work.

See [architecture](docs/architecture.md), [control design](docs/control_design.md), [adhesion model](docs/adhesion_model.md), and the [demo script](docs/demo_script.md).
