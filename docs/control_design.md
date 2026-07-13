# Control design

## Leg kinematics

Each leg has coxa yaw and two serial pitch joints. After yaw, the planar target has radial coordinate $r=\sqrt{x^2+y^2}-l_c$. The knee follows the cosine law. The selected elbow-down branch provides ground clearance; all acos inputs are tolerance-checked and clamped, and joint limits are enforced before returning a target. FK is used in round-trip tests.

## Trajectories and gait

A swing uses $s(p)=10p^3-15p^4+6p^5$, $p\in[0,1]$. Tripod groups are `(front_left, middle_right, rear_left)` and their complement. Ripple mode releases one foot at a time. Climbing normally retains at least five contacts during a step and never permits fewer than three reliable attached contacts.

Before a release, the stability library evaluates the remaining feet. Rejection leaves the foot attached and publishes the guard failure. A successful step swings, searches, requests adhesion, verifies contact/load, then promotes the foot to reliable.

## Wall transition FSM

```mermaid
stateDiagram-v2
  [*] --> APPROACH_WALL
  APPROACH_WALL --> ALIGN_BODY: wall range valid
  ALIGN_BODY --> PLACE_FRONT_LEFT: heading and margin valid
  PLACE_FRONT_LEFT --> VERIFY_FRONT_LEFT
  VERIFY_FRONT_LEFT --> PLACE_FRONT_RIGHT: adhesion verified
  PLACE_FRONT_RIGHT --> VERIFY_FRONT_RIGHT
  VERIFY_FRONT_RIGHT --> SHIFT_CENTER_OF_MASS: adhesion verified
  SHIFT_CENTER_OF_MASS --> PLACE_MIDDLE_FEET: predicted support valid
  PLACE_MIDDLE_FEET --> ROTATE_BODY: wall contacts verified
  ROTATE_BODY --> TRANSFER_SUPPORT
  TRANSFER_SUPPORT --> VERIFY_VERTICAL_SUPPORT
  VERIFY_VERTICAL_SUPPORT --> ENTER_CLIMB_MODE: margin and load reserve valid
  ENTER_CLIMB_MODE --> [*]
```

Every state times out after the configured limit. Faults enter recovery. Verification states do not advance without their expected reliable contact.

## Recovery and safety

Safety severity is `NOMINAL → CAUTION → HOLD → RECOVERY → EMERGENCY_STOP`. A disabled foot is unreliable immediately. The controller freezes further releases, recomputes support, holds if the remaining polygon is safe, and only continues after the failed/alternate contact is verified. An emergency stop is latched; reset is refused while a critical input remains.

## Gazebo locomotion adapter

The primitive model lacks compliant feet and a tuned whole-body force controller, so an open-loop joint cycle does not reliably generate net traction. `locomotion_dynamics` therefore applies capped PD forces and torques through Gazebo's wrench system. It regulates approach position, interpolates body pitch during the wall transfer, compensates gravity while climbing, and holds height during recovery. It never writes model pose. Gazebo ground truth is private to this simulation adapter and telemetry; the autonomy estimator and controller do not consume it. All gains and force limits are in `config/locomotion.yaml`.
