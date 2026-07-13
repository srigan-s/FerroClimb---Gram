# Adhesion model

The model treats each magnetic foot as a finite-capacity surface contact, not an infinite weld.

## Attachment gates

An attach request succeeds only if the foot reports contact, its gap is below `attachment_distance_threshold`, and its attachment axis is within `attachment_angle_threshold_deg` of the ferromagnetic surface normal. Steel test surfaces carry a custom SDF tag. A disabled magnet always rejects attachment.

## Loads and slip

Normal attraction is capped by `maximum_normal_force`; tangent load is compared with `maximum_shear_force`. The larger normalized component is published as load utilization. At `slip_threshold`, the contact reports slip and is excluded from stability support. Configuration is centralized in `config/adhesion.yaml`.

## Simulation boundary

Gazebo Harmonic provides collision, gravity, rigid-body dynamics, and Coulomb friction. The adhesion manager publishes per-foot contact, requested/active state, finite load capacity, utilization, slip, and fault state for autonomy. It does **not** currently apply those per-foot magnetic loads to Gazebo physics.

This separation is intentional for the current approach demo. Harmonic's `/wrench/persistent` endpoint appends every received command permanently, so it is unsafe for a high-rate controller that expects newer values or zero commands to replace older ones. The world instead contains exactly one bounded model-level persistent wrench for deterministic movement toward the wall. A future magnetic-contact implementation should store the latest bounded command inside a physics-step Gazebo system, expire stale commands, and apply one wrench per contact per step.

Consequently, this is an autonomy and fault-management testbed, not evidence that a specific magnet can support the robot or that the current model can physically climb. It has not been validated against electromagnetic or electro-permanent magnet hardware. Future work should estimate contact wrench directly from physics, validate surface reaction forces, and add thermal/current dynamics while retaining the same ROS interface and tests.
