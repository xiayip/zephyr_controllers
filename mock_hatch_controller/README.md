# Mock hatch controller

`mock_hatch_controller/MockHatchController` is a ros2_control controller that
directly serves `/hatch/move` (`zephyr_msgs/action/MoveHatch`). It implements
URDF endpoint mapping, per-joint velocity limits and normalized state publication
internally, and accesses the claimed position command and state interfaces
directly. No additional controller package or command bridge is required.
Configuration requires exactly two bounded joints, ordered **[hatch, cover]**,
both backed by `mock_components/GenericSystem`. Real hardware is rejected.

```yaml
controller_manager:
  ros__parameters:
    cargo_controller:
      type: mock_hatch_controller/MockHatchController
cargo_controller:
  ros__parameters:
    joints: [cargo_hatch_joint, cargo_cover_joint]
    closed_positions: [0.0, 0.0]
    action_name: /hatch/move
    motion_timeout_sec: 20.0
    state_timeout_sec: 0.5
    position_tolerance: 0.001
```

```bash
ros2 action send_goal /hatch/move zephyr_msgs/action/MoveHatch \
  '{operation: 0, position: 0.6}' --feedback
ros2 service call /hatch/move/_action/cancel_goal action_msgs/srv/CancelGoal '{}'
```

MOVE maps one opening to both door targets and succeeds after both measured
positions settle at the target for 150 ms. Feedback/results run at 10 Hz outside
the update thread. The update thread uses fixed-size commands and snapshots,
nonblocking buffer access and no action calls. Timeout is enforced in update().
Action callbacks, topic callbacks and lifecycle changes are serialized separately.

Only one action may execute: another receives `BUSY`. Invalid targets receive
`INVALID_TARGET`; inactive controllers receive `NOT_READY`. Cancel/timeout holds
both measured positions. `stop_confirmed` requires stationary, valid mock feedback;
deactivation returns `STOPPED` without claiming a subsequent stopped measurement.
Reactivation holds the current position and never resumes an old goal. Missing
updates or invalid state return `STATUS_STALE` and clear the old target.

When no action is active, `~/commands` retains independent normalized arrays
`[hatch, cover]` (0 closed, 1 fully open). Malformed arrays hold both joints.
Topic commands are ignored while an action owns the joints, including during
cancellation. `~/state` always reports measured normalized **[hatch, cover]**.
URDF, TF and global joint states remain in radians.

The real action currently controls the hatch's two B/C actuators only. For the
requested mock behavior, one MOVE additionally controls cover. The action's
two actuator positions both report the hatch opening, and synchronization error
is zero; they are not the two door openings. This is linear angle mapping, not
an actuator geometry model. HOME, STARTUP_HOME, endpoint confirmation and fault
clearing return `COMMAND_REJECTED`; `/hatch/get_state` is not emulated.
