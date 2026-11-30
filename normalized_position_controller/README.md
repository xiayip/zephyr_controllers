# Normalized position controller

Maps independent `std_msgs/msg/Float64MultiArray` targets on `~/commands` from
0 (closed) to 1 (fully open) to standard joint `position` command interfaces.
The order of the array is the configured `joints` list. `~/state` reports the
measured normalized positions in the same order; `/joint_states` stays in
standard physical units (radians for revolute joints, metres for prismatic).

```yaml
cargo_controller:
  ros__parameters:
    joints: [cargo_hatch_joint, cargo_cover_joint]
    closed_positions: [0.0, 0.0]
```

Each `closed_positions` value must equal one URDF limit; the opposite limit is
the fully-open endpoint. If omitted, the lower limit is closed. Thus signed
opening angles require no sign changes in the external 0..1 command.
Position and velocity limits are read from the controller's robot description.
Joints must be independent bounded revolute/prismatic joints without mimic.

The controller advances each position reference separately at its URDF velocity
limit. Targets are latched. The maximum time credited to any update is 0.1 s.
Activation starts at measured position and clears prior targets; deactivation
holds current measured position. Commands received while inactive are ignored.
Wrong-size, non-finite or out-of-range arrays hold all controlled joints and
replace the previous target. A fresh valid array resumes motion. Invalid
position feedback causes an update error without writing further commands.

This controller has no hardware I/O and does not publish synthetic joint states.
Z2 uses it with the standard `mock_components/GenericSystem`; no Z2-specific
mock hardware plugin is needed. Normalization is linear in joint angle, not a
calibrated conversion from a physical linear actuator's stroke. It does not plan
collision-free motion or commission real hardware.
