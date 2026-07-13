# Architecture

FerroClimb separates simulation, estimation, control, safety, mission, and recording so a simulated sensor cannot silently bypass a safety decision.

```mermaid
flowchart TB
  subgraph Simulation_and_sensors
    W[Steel world] --> C[Foot contacts]
    R[Robot + ros2_control] --> I[IMU and joints]
    A[Adhesion manager] --> L[Per-foot loads and reliability]
  end
  C --> E[State estimation]
  I --> E
  L --> E
  E --> S[Surface frame and support estimate]
  S --> V[Stability validator]
  V --> G[Gait planner and transition FSM]
  G --> J[Joint controller]
  J --> R
  M[Mission manager] --> G
  F[Fault injector] --> A
  X[Safety supervisor] -. monitors every layer .-> A
  X -.-> E
  X -.-> V
  X -. gates .-> G
  T[Telemetry] -. records every layer .-> A
  T -.-> E
  T -.-> V
  T -.-> X
  T -.-> M
```

## Surface-relative representation

`active_surface` has origin on the current contact plane, normal $n$, tangent $t_x$, and $t_y=n\times t_x$. The projected-gravity direction is computed in the tangent plane. On the floor, $n$ is vertical; on the wall it is horizontal. Control and support geometry therefore do not encode “robot Z is up.”

## Data ownership

- Gazebo owns collision geometry and simulated sensor truth.
- Estimation owns controller-visible attitude and support reliability.
- Control owns foot targets and joint trajectories.
- Safety alone owns the e-stop latch.
- Mission requests behavior but cannot override a rejected control/safety guard.
- Ground truth, when bridged, is consumed only by telemetry for error calculation.

All safety-relevant decisions publish a level/reason or per-foot failure reason. Sensor callbacks retain timestamps; stale data invalidates estimation or escalates safety.
