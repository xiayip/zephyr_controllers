# zephyr_controllers

This is a meta-package that groups all custom ROS2 controllers developed for the zephyr robotics platform.

## Included Packages

This meta-package includes the following controller packages:

### Core Controllers
- **[policy_controller](policy_controller/README.md)** - Timed joint and gripper chunks with exclusive control, observation and stream watchdogs
- **joint_reference_limiter** - Header-only bounded position and velocity output shared by MPC and policy execution
- **[mpc_controller](mpc_controller/README.md)** - Fixed-base arm or mobile manipulator MPC integration with predicted robot poses and a target-coordinate RViz panel; consumes unmodified OCS2 libraries
- **battery_state_broadcaster** - Controller to publish readings of Battery state
- **dexhand_controller** - Dexterous hand controller
- **gravity_compensation_model** - Realtime Pinocchio gravity model and feed-forward shaping library
- **mit_controller** - Chainable output stage for the MIT position, velocity, gain, and feed-forward tuple
- **mit_damping_controller** - Gravity-compensated damping mode with filtered velocity,
  torque shaping, and URDF soft limits
- **mit_impedance_controller** - Gravity-compensated joint impedance mode with rate-limited
  equilibrium references, bounded motor-side MIT spring feedback, configurable smooth
  Coulomb/viscous friction feed-forward, ROS feed-forward shaping, and a blocked-trajectory guard
- **mit_position_adapter_controller** - Completes position and velocity references into full MIT
  commands with optional bounded, smooth friction feed-forward and realtime torque decomposition
- **normalized_gripper_controller** - Generic normalized single-axis gripper controller (`0=open`, `1=closed`)
- **teleop_joint_controller** - Guarded direct Servo position streaming with controller-clock
  velocity/acceleration bounds, a latched watchdog and exclusive handover with JTC
- **swerve_drive_controller** - Controller for a 4 wheel swerve drive robot base

## Installation

To install all zephyr controllers, simply install this meta-package:

```bash
# Build the workspace
colcon build --packages-select zephyr_controllers

# Or build the MIT controller stack and its dependencies
colcon build --packages-up-to mit_controller mit_position_adapter_controller \
  mit_damping_controller mit_impedance_controller
```

## Usage

Each controller can be loaded and used through the ROS2 control framework:

```bash
# Load controller through controller manager
ros2 control load_controller <controller_name>

# Start controller
ros2 control set_controller_state <controller_name> active
```

## Normalized gripper controller

`normalized_gripper_controller/NormalizedGripperController` controls one logical gripper joint in
the normalized range `0.0 = fully open`, `1.0 = fully closed`. Hardware-specific conversion belongs
in the ros2_control hardware/protocol layer, so the same controller can drive OmniPicker, the
official reBot RS00 gripper, or another single-axis gripper without embedding vendor CAN behavior.

It provides:

- `<topic_prefix>/gripper_command` and `<topic_prefix>/joint_states` using
  `sensor_msgs/msg/JointState` for existing clients;
- `~/gripper_cmd` using `control_msgs/action/ParallelGripperCommand` for standard action clients and
  MoveIt;
- position/velocity/effort reference interfaces for controller chaining. Position is required;
  velocity and effort hardware interfaces are optional and selected in the controller parameters.

The old plugin type `omni_picker_controller/OmniPickerController` remains as a deprecated plugin
alias, but new configurations should depend on the `normalized_gripper_controller` package and use
the new type name.

## MIT startup and shutdown handover

The motor-side MIT tuple represents
`tau = kp * (q_ref - q) + kd * (v_ref - dq) + t_ff`.
Both position and velocity **state** interfaces are required by `mit_controller`.

- Activation adopts the complete existing hardware tuple, including its velocity
  reference and feed-forward. A warm motor may already support a load using a
  position preload; that preload must not be cleared.
- The Position Adapter exports **measured position** and zero velocity as its
  initial upstream references, so JTC does not interpret a preload as a motion
  goal. It transfers the inherited PD/feed-forward torque into an equivalent
  initial `t_ff`, accounting for both old and new gains and measured velocity.
  Nonfinite startup feedback/commands or an initial feed-forward outside the
  configured torque limit reject activation before changing downstream commands.
  A finite out-of-range request returns lifecycle `FAILURE` so the adapter stays
  configured. It clears the pending chained-mode flag so the controller manager
  makes the references available again on the next switch.
  Invalid feedback, a nonfinite command or an internal failure still returns
  `ERROR`. The rejection log records the required and allowed torque, measured
  position and velocity, inherited MIT tuple and new gains.
- With `command_transition.duration > 0`, a chained adapter receiving pure
  torque on **every** joint (zero Kp, Kd and velocity reference) inherits each
  feed-forward unchanged at measured position and zero reference velocity.
  This avoids folding an instantaneous speed sample into the initial torque.
  Preloaded PD commands retain the equivalent-torque transfer above.
- Zephyr ramps Kd with progress and Kp with its square over at least 20 ms
  and four acknowledged steps. The MIT controller exports `applied_sequence`
  after writing a complete, unmodified frame to its hardware interfaces.
  This confirms a software write only. During the ramp, deactivation reuses
  the last confirmed frame. Motion references, gain changes, invalid feedback,
  excessive position drift and a timeout 100 ms beyond the configured duration
  fail the handover.
- BT waits for Damping to report `transition_complete` and a fresh standstill
  window before switching. The raw speed ceiling (0.26 rad/s) and drift bound
  (0.002 rad) apply to all joints. During the ramp a raw speed spike over the
  ceiling or consecutive same-direction speeds above 0.1 rad/s pause progress.
  BT requires a fresh `~/mit_state` with the current `activation_id` and
  `transition_ready=1` on all joints before proceeding. This indicates PD
  handover completion only. The gravity blend can still be active.
- Startup uses one feed-forward blend from inherited torque to calibrated
  Pinocchio gravity. `gravity_compensation.factor` starts at its configured value;
  changes to that factor **after activation** still use the existing factor ramp.
  Torque and torque-rate limits remain enabled.
- On upstream disconnection or output-controller deactivation, MIT latches a
  stationary hold with zero velocity reference and the inherited startup gains.
  Its equivalent current-position feed-forward is
  `old_t_ff + old_kp*(old_q_ref-q) + old_kd*old_v_ref + (hold_kd-old_kd)*dq`.
  It does not reset feed-forward to zero. Invalid feedback uses the last finite
  hold, and consecutive unchain/deactivate callbacks reuse the latched command.
- `mit_controller.max_position_step` defaults to **0.02 rad per write** and must
  not exceed the downstream hardware position-step limit. Run this synchronous
  controller at the hardware write rate. When the motor reference must step,
  position and modeled torque are interpolated together, with feed-forward
  recalculated for the intermediate position. This avoids double-counting a
  transferred preload when the hardware applies its own position-only limit.
  A genuine large position request also advances its modeled torque gradually;
  feed-forward does not immediately apply the full requested torque.

The hold position in the motor tuple may still be an intermediate stepped
reference. Its compensated torque is equivalent at the handover state; it need
not equal the measured position after a single shutdown write. Torque continuity
assumes commands remain within downstream gain/torque/position limits and ignores
motor quantization, feedback delay and modeling error. This is **not** an
emergency stop, guaranteed exact-position lock, or protection against power loss.
Keep a cold, unsupported arm mechanically supported until compensation is stable.

For real-machine validation, controller `active` does not mean startup settling
is complete. Wait for both the startup blend and torque-rate-limited output to
settle, then verify stable joint positions/velocities before sending a trajectory.
Use the Adapter's `~/mit_state` decomposition (`scaled_gravity_torque`,
`feedforward_torque`, PD torques, etc.) along with joint feedback. A steady-state
tracking-error threshold applied partway through the startup blend is not a
startup-readiness test. Adapter telemetry describes its requested tuple; a
step-limited MIT output may temporarily use a different PD/feed-forward split.

Offline handover regressions:

```bash
ROS_DOMAIN_ID=211 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST colcon test \
  --packages-select mit_controller mit_position_adapter_controller shared_can_ros2
```

These include cold/warm six-joint controller-chain lifecycles, gain/velocity
changes, invalid feedback, torque/rate limits and final hardware command flushing.
They do not open CAN or establish real-machine safety.

## Position Adapter friction feed-forward

The Position Adapter supports the same velocity-based model as the impedance
controller, but has its own parameters; configuring one does not configure the
other:

```text
raw_friction = enabled ? Fc * tanh(v_ref / v_smooth) + B * v_ref : 0
friction = clamp(raw_friction, -friction_limit, +friction_limit)
target_ff = calibrated_gravity + friction
t_ff = existing_activation_blend_and_rate_limiter(target_ff)
```

The final shaper retains the existing `gravity_compensation.torque_limit`,
`torque_rate_limit` and `transition_duration` parameter names for compatibility.
Those limits apply to **total feed-forward**, including friction, not to the
motor-side PD torque. Friction does not enlarge the existing feed-forward budget;
it can use only the remaining headroom. Startup retains the inherited complete
MIT torque before blending, and deactivation does not abruptly remove friction
from the tuple passed to the MIT hold logic.

`friction_compensation.enabled` defaults to `false`. `coulomb` (N*m), `viscous`
(N*m/(rad/s)) and `velocity_smoothing` (rad/s) are runtime-adjustable per-joint
arrays. Empty startup arrays mean respectively zero, zero and 0.04; runtime
updates must contain one finite valid value per joint. `torque_limit` is a
configure-time, nonnegative per-joint array: empty/zero means **no friction
contribution**, so configure explicit limits before enabling compensation.

For example, a **disabled experimental configuration**, not calibrated gains:

```yaml
zephyr_arm_position_adapter:
  ros__parameters:
    # Keep the existing joints, gains and gravity calibration unchanged.
    friction_compensation:
      enabled: false
      coulomb: [0.0, 0.0, 0.2, 0.0, 0.0, 0.0]
      viscous: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
      velocity_smoothing: [0.04, 0.04, 0.04, 0.04, 0.04, 0.04]
      torque_limit: [0.0, 0.0, 0.5, 0.0, 0.0, 0.0]
```

After loading the new library and configuring limits, `enabled` can be changed
at runtime for an A/B test. Enable/disable, coefficient changes and direction
reversals all pass through the total feed-forward rate limiter; disabling is
therefore a ramp to zero, **not an emergency stop**. No new position or velocity
reference is generated, and the motor-side Kp/Kd are unchanged.

The friction model uses **commanded velocity**, not noisy measured velocity.
At `v_ref=0` its target is zero; previously applied torque can persist briefly
while the rate limiter settles. This model does not latch static friction,
integrate position error, or guarantee zero endpoint error. Establish a separate
baseline for static load/model errors, then compare the same trajectory at similar
temperature with identical gains. Do not copy the impedance controller's fitted
coefficient without validating this control chain.

`~/mit_state` retains its existing nine fields and appends:

- `raw_friction_torque`: model output before the friction-only clamp (zero when disabled).
- `friction_compensation_torque`: friction-only clamped contribution, before total shaping.
- `target_feedforward_torque`: gravity plus that contribution, before total shaping.

The existing `feedforward_torque` is the final shaped total passed to MIT. These
fields describe requested commands, not independently measured output torque;
the existing `commanded_torque` remains a diagnostic FF+P+D estimate. During a
startup blend or saturation, the requested friction term need not equal the
increment in transmitted total feed-forward. Observe the final tuple on CAN too.

The new `test_mit_position_friction` regressions run with the other offline
Position Adapter tests, without CAN or real hardware.

## Dependencies

This meta-package depends on:
- ROS2 control framework
- controller_interface
- hardware_interface
- Individual controller packages listed above

## License

Apache-2.0

## Maintainer

xiayip (yipeng.xia@hotmail.com)

## Mock hatch control

[`mock_hatch_controller`](mock_hatch_controller/README.md) directly serves
`/hatch/move` (`zephyr_msgs/action/MoveHatch`) for two GenericSystem cargo joints.
It owns normalized endpoint mapping, independent URDF velocity limits, measured
state publication and action lifecycle handling in one controller.
