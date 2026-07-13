# Adhesion model

The model treats each magnetic foot as a finite-capacity surface contact, not an infinite weld.

## Attachment gates

An attach request succeeds only if the foot reports contact, its gap is below `attachment_distance_threshold`, and its attachment axis is within `attachment_angle_threshold_deg` of the ferromagnetic surface normal. Steel test surfaces carry a custom SDF tag. A disabled magnet always rejects attachment.

## Loads and slip

Normal attraction is capped by `maximum_normal_force`; tangent load is compared with `maximum_shear_force`. The larger normalized component is published as load utilization. At `slip_threshold`, the contact reports slip and is excluded from stability support. Configuration is centralized in `config/adhesion.yaml`.

## Simulation boundary

Gazebo Harmonic provides collision, gravity, rigid-body dynamics, and Coulomb friction. The adhesion manager publishes a per-foot `EntityWrench` to Harmonic's `ApplyLinkWrench` world system every update. The wrench points into the active surface, is capped by `maximum_normal_force`, and becomes zero immediately when a foot is released, overloaded, slipping, or fault-disabled. Contact/friction supply the reaction and shear behavior. This is a force-level approximation; it does **not** calculate a magnetic field.

Consequently, this is an autonomy and fault-management testbed, not evidence that a specific magnet can support the robot. It has not been validated against electromagnetic or electro-permanent magnet hardware. Future work should estimate contact wrench directly from physics, validate surface reaction forces, and add thermal/current dynamics while retaining the same ROS interface and tests.
