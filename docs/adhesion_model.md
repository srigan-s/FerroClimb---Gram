# Adhesion model

The model treats each magnetic foot as a finite-capacity surface contact, not an infinite weld.

## Attachment gates

An attach request succeeds only if the foot reports contact, its gap is below `attachment_distance_threshold`, and its attachment axis is within `attachment_angle_threshold_deg` of the ferromagnetic surface normal. Steel test surfaces carry a custom SDF tag. A disabled magnet always rejects attachment.

## Loads and slip

Normal attraction is capped by `maximum_normal_force`; tangent load is compared with `maximum_shear_force`. The larger normalized component is published as load utilization. At `slip_threshold`, the contact reports slip and is excluded from stability support. Configuration is centralized in `config/adhesion.yaml`.

## Simulation boundary

Gazebo Harmonic provides collision, gravity, rigid-body dynamics, and Coulomb friction. The repository's current adhesion manager is a stable constrained-contact approximation: it gates attachment and monitors bounded loads, while collision/friction maintain physical contact. It does **not** calculate a magnetic field or directly apply a field-derived force wrench.

Consequently, this is an autonomy and fault-management testbed, not evidence that a specific magnet can support the robot. It has not been validated against electromagnetic or electro-permanent magnet hardware. A future Gazebo system plugin should apply equal/opposite link wrenches, estimate contact wrench from physics, and add thermal/current dynamics while retaining the same ROS interface and tests.
