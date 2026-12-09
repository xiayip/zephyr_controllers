// SPDX-License-Identifier: Apache-2.0
#include "mpc_controller/control/JointInterfaces.h"
#include "mpc_controller/control/CtrlComponent.h"
#include "mpc_controller/control/MotionRuntime.h"
#include "mpc_controller/runtime/MpcExecutionParams.hpp"
#include "mpc_controller/runtime/RtCycleTiming.h"
#include <gtest/gtest.h>

using namespace zephyr::mpc;

TEST(RuntimeHelpers, ReconfigureRequiresInactiveConfirmedHoldAndValidFinalControlFeedback) {
  MotionRuntime runtime;
  EXPECT_TRUE(runtime.canReconfigure()); // Never activated.
  runtime.activate();
  EXPECT_FALSE(runtime.canReconfigure());
  runtime.active = false;
  EXPECT_FALSE(runtime.canReconfigure()); // Inactive alone is not a confirmed stop.
  runtime.stopped_epoch = runtime.activation_epoch.load();
  EXPECT_FALSE(runtime.canReconfigure()); // No measured final control sample.
  MotionSample sample;
  sample.activation_epoch = runtime.activation_epoch.load();
  sample.valid = true;
  sample.state = MotionStatus::IDLE;
  sample.received_ns = 1; // An inactive controller does not continue updating RT feedback.
  runtime.samples.tryWrite(sample);
  EXPECT_TRUE(runtime.canReconfigure());
  runtime.stop_request = 1;
  EXPECT_FALSE(runtime.canReconfigure());
  runtime.stop_release = 1;
  for (auto reason : {MotionStatus::FEEDBACK_UNAVAILABLE, MotionStatus::SOLVER_FAILED,
                      MotionStatus::POLICY_FAILED, MotionStatus::STOP_UNCONFIRMED}) {
    sample.reason = reason;
    runtime.samples.tryWrite(sample);
    EXPECT_FALSE(runtime.canReconfigure());
  }
  sample.reason = MotionStatus::TIMED_OUT; // Healthy stream loss can still return to Sleep.
  runtime.samples.tryWrite(sample);
  EXPECT_TRUE(runtime.canReconfigure());
  sample.valid = false;
  runtime.samples.tryWrite(sample);
  EXPECT_FALSE(runtime.canReconfigure());
}

TEST(RuntimeHelpers, AutomaticMotionDeadlineIsFiniteAndExplicitDeadlineIsNeverExtended) {
  EXPECT_DOUBLE_EQ(motionTimeoutSeconds(40, 100, 0.4), 40);
  EXPECT_DOUBLE_EQ(motionTimeoutSeconds(0, 100, 0.4), 125.4);
  EXPECT_DOUBLE_EQ(motionTimeoutSeconds(0, 1, 0.4), 6.4);
  EXPECT_GT(motionTimeoutSeconds(0, 100, 0.4), motionTimeoutSeconds(0, 50, 0.4));
}

TEST(RuntimeHelpers, ReconnectedCollisionFeedbackAllowsOnlyConfirmedInactiveRecovery) {
  auto feedback = std::make_shared<CollisionJointFeedback>(std::vector<std::string>{"hatch"}, .25);
  double now = 10.;
  int64_t steady = 10000000;
  MotionRuntime runtime;
  runtime.collision_feedback_ready = [&] { return feedback->fresh(feedback->latest(), now, steady); };
  runtime.activate();
  MotionSample sample;
  sample.activation_epoch = runtime.activation_epoch.load();
  sample.valid = true;
  sample.reason = MotionStatus::COLLISION_BLOCKED;
  sample.collision_feedback_unavailable = true;
  runtime.samples.tryWrite(sample);
  runtime.active = false;
  runtime.stopped_epoch = runtime.activation_epoch.load();
  sensor_msgs::msg::JointState joints;
  joints.name = {"hatch"};
  joints.header.stamp.sec = 10;
  joints.position = {std::numeric_limits<double>::quiet_NaN()};
  feedback->receive(joints, now, steady);
  EXPECT_FALSE(runtime.canReconfigure());
  // The recorded interruption lasted 1.11 s. Neither elapsed time nor a
  // duplicate invalid sample authorizes reactivation.
  now += 1.11; steady += 1110000;
  EXPECT_FALSE(runtime.canReconfigure());
  joints.header.stamp.sec = 11; joints.header.stamp.nanosec = 110000000;
  joints.position = {.02};
  feedback->receive(joints, now, steady);
  EXPECT_TRUE(runtime.canReconfigure());
  runtime.active = true;
  EXPECT_FALSE(runtime.canReconfigure());
  runtime.active = false;
  runtime.stop_request = 1;
  EXPECT_FALSE(runtime.canReconfigure());
  runtime.stop_release = 1;
  runtime.stopped_epoch = 0;
  EXPECT_FALSE(runtime.canReconfigure());
  runtime.stopped_epoch = runtime.activation_epoch.load();
  sample.collision_feedback_unavailable = false; // Real collision/check failure.
  runtime.samples.tryWrite(sample);
  EXPECT_FALSE(runtime.canReconfigure());
  sample.collision_feedback_unavailable = true;
  sample.valid = false; // Arm feedback must also be valid at handoff.
  runtime.samples.tryWrite(sample);
  EXPECT_FALSE(runtime.canReconfigure());
  sample.valid = true;
  sample.reason = MotionStatus::SOLVER_FAILED;
  runtime.samples.tryWrite(sample);
  EXPECT_FALSE(runtime.canReconfigure());
  sample.reason = MotionStatus::COLLISION_BLOCKED;
  runtime.samples.tryWrite(sample);
  now += .3; steady += 300000;
  EXPECT_FALSE(runtime.canReconfigure()); // Restored feedback expired again.
}

TEST(JointInterfaces, PositionWritesAndClearDropsHandlesAndMode) {
  double value = 0.0;
  auto command = std::make_shared<hardware_interface::CommandInterface>(
      "joint", "position", &value);
  hardware_interface::LoanedCommandInterface loan(command, nullptr);
  JointInterfaces interfaces;
  interfaces.joint_position_command_interface_.push_back(loan);
  interfaces.last_sent_joint_positions_.resize(1);
  interfaces.setJointPositionCommand(0, 0.25);
  EXPECT_DOUBLE_EQ(value, 0.25);
  EXPECT_DOUBLE_EQ(interfaces.last_sent_joint_positions_[0], 0.25);
  interfaces.detectAndSetControlMode();
  EXPECT_EQ(interfaces.control_mode_, ControlMode::POSITION);
  interfaces.control_mode_ = ControlMode::MIX;
  interfaces.clear();
  EXPECT_EQ(interfaces.control_mode_, ControlMode::POSITION);
  EXPECT_TRUE(interfaces.joint_position_command_interface_.empty());
  EXPECT_TRUE(interfaces.last_sent_joint_positions_.empty());
}

TEST(JointInterfaces, RedetectsModeAfterInterfaceChange) {
  double value = 0;
  auto command = std::make_shared<hardware_interface::CommandInterface>(
      "joint", "position", &value);
  auto state = std::make_shared<hardware_interface::StateInterface>(
      "joint", "position", &value);
  hardware_interface::LoanedCommandInterface c(command, nullptr);
  hardware_interface::LoanedStateInterface s(state);
  JointInterfaces i;
  i.joint_position_command_interface_.push_back(c);
  i.joint_velocity_command_interface_.push_back(c);
  i.joint_force_command_interface_.push_back(c);
  i.joint_position_state_interface_.push_back(s);
  i.joint_velocity_state_interface_.push_back(s);
  i.joint_force_state_interface_.push_back(s);
  i.detectAndSetControlMode();
  EXPECT_EQ(i.control_mode_, ControlMode::MIX);
  i.joint_force_command_interface_.clear();
  i.detectAndSetControlMode();
  EXPECT_EQ(i.control_mode_, ControlMode::POSITION);
}

TEST(JointInterfaces, PositionAdapterReceivesVelocityWithoutEnablingTorqueOutput) {
  double position = 0.0, velocity = 9.0;
  auto pc = std::make_shared<hardware_interface::CommandInterface>("adapter/joint", "position", &position);
  auto vc = std::make_shared<hardware_interface::CommandInterface>("adapter/joint", "velocity", &velocity);
  hardware_interface::LoanedCommandInterface pl(pc, nullptr), vl(vc, nullptr);
  JointInterfaces interfaces;
  interfaces.joint_position_command_interface_.push_back(pl);
  interfaces.last_sent_joint_positions_.resize(1);
  interfaces.setJointMotionCommand(0, 0.1, 0.2); // Position-only mock is unchanged.
  EXPECT_DOUBLE_EQ(position, 0.1);
  EXPECT_DOUBLE_EQ(velocity, 9.0);
  interfaces.joint_velocity_command_interface_.push_back(vl);
  interfaces.detectAndSetControlMode();
  EXPECT_EQ(interfaces.control_mode_, ControlMode::POSITION);
  interfaces.setJointMotionCommand(0, 0.3, -0.2);
  EXPECT_DOUBLE_EQ(position, 0.3);
  EXPECT_DOUBLE_EQ(velocity, -0.2);
  EXPECT_DOUBLE_EQ(interfaces.last_sent_joint_positions_[0], 0.3);
  interfaces.setJointMotionCommand(0, 0.3, 0.0);
  EXPECT_DOUBLE_EQ(velocity, 0.0);
}

TEST(RuntimeHelpers, ExecutionCadencePreservesPreviousDefaults) {
  const auto logger = rclcpp::get_logger("cadence_test");
  const auto explicit_rate =
      runtime::computeMpcExecutionParams(200, 50, logger);
  EXPECT_DOUBLE_EQ(explicit_rate.mpc_period_sec, 0.02);
  const auto fallback = runtime::computeMpcExecutionParams(200, 0, logger);
  EXPECT_DOUBLE_EQ(fallback.mpc_period_sec, 0.02);
  const auto excessive = runtime::computeMpcExecutionParams(200, 400, logger);
  EXPECT_DOUBLE_EQ(excessive.mpc_period_sec, 0.02);
}

TEST(RuntimeHelpers, TimingSamplesAreBoundedAndDisabledScopeDoesNothing) {
  runtime::RtSampleWindow window;
  EXPECT_EQ(window.maxv(), 0u);
  for (unsigned i = 0; i < 2000; ++i)
    window.add(i);
  EXPECT_EQ(window.n, window.kCap);
  EXPECT_EQ(window.maxv(), 1023u);
  EXPECT_EQ(window.percentile(0.5), 512u);
  window.reset();
  EXPECT_EQ(window.percentile(0.5), 0u);
  runtime::RtCycleTiming timer;
  uint32_t elapsed = 123;
  { auto scope = timer.scope(&elapsed); }
  EXPECT_EQ(elapsed, 123u);
}

TEST(RuntimeHelpers, ProductionRejectsPredictionAndRecordingBeforeLoadingAnyRobotModel) {
  rclcpp::init(0, nullptr);
  for (const auto* parameter : {"prediction_visualization_enabled", "traj_record_enabled"}) {
    rclcpp::NodeOptions options;
    options.use_global_arguments(false).parameter_overrides({rclcpp::Parameter(parameter, true)});
    auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("diagnostics_gate_test", options);
    JointInterfaces interfaces;
    try {
      CtrlComponent component(node, interfaces);
      ADD_FAILURE() << "Production accepted " << parameter;
    } catch (const std::runtime_error& error) {
      EXPECT_NE(std::string(error.what()).find("mock-only"), std::string::npos);
    }
    EXPECT_FALSE(node->get_parameter("mock_debug_enabled").as_bool());
  }
  rclcpp::shutdown();
}
