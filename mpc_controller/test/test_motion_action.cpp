// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include <mpc_controller/control/MotionActionServer.h>
#include <ocs2_oc/synchronized_module/ReferenceManager.h>
#include <limits>
#include <thread>
#include <tf2_ros/static_transform_broadcaster.h>

using namespace zephyr::mpc;
using namespace std::chrono_literals;
namespace {
class MotionActionTest : public testing::Test {
protected:
  using Action = MotionActionServer::Action;
  using Handle = rclcpp_action::ClientGoalHandle<Action>;
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
  virtual bool fixedBase() const { return false; }
  virtual bool streamMode() const { return false; }
  virtual std::string streamTopic() const { return "/motion_test/controller/pose_target"; }
  virtual std::string streamService() const { return "/motion_test/controller/enable_stream"; }
  void SetUp() override {
    node = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
        "controller", "/motion_test", rclcpp::NodeOptions().use_global_arguments(false)
            .parameter_overrides({rclcpp::Parameter("reference_input.mode", streamMode() ? "pose_stream" : "standard"),
                rclcpp::Parameter("stream.target_topic", streamTopic()),
                rclcpp::Parameter("stream.enable_service", streamService())}));
    wrapped = std::make_shared<ocs2::ReferenceManager>();
    const int state_size = fixedBase() ? 6 : 9;
    reference = std::make_shared<TcpReferenceManager>(wrapped, "base", "tcp", state_size);
    reference->configureWholeBody(!fixedBase(),{"joint1","joint2","joint3","joint4","joint5","joint6"},
        ocs2::vector_t::Constant(6,-3), ocs2::vector_t::Constant(6,3));
    reference->subscribe(node);
    runtime = std::make_shared<MotionRuntime>();
    runtime->activate();
    sample.valid = true; sample.state = MotionStatus::IDLE; sample.reference_time = 10;
    sample.speeds.valid = true; // Fixture explicitly supplies fresh measured standstill.
    sample.pose = {0.1, 0.2, 0.3, 0, 0, 0, 1};
    sample.whole_body_size = state_size;
    executor.add_node(node->get_node_base_interface());
    ocs2::vector_t p = Eigen::Map<const Eigen::Matrix<double, 7, 1>>(sample.pose.data());
    ASSERT_TRUE(reference->requestReset(p, 10));
    pump(50ms);
    ASSERT_TRUE(reference->resetReady());
    reference->setAcceptingTargets(true);
    server = std::make_unique<MotionActionServer>(node, reference, runtime);
    node->configure(); node->activate();
    client = rclcpp_action::create_client<Action>(node, "/motion_test/controller/execute_motion");
    ASSERT_TRUE(client->wait_for_action_server(2s));
    stop_client = node->create_client<std_srvs::srv::Trigger>("/motion_test/controller/stop");
    status_sub = node->create_subscription<MotionStatus>("/motion_test/controller/motion_status", 1,
        [this](const MotionStatus& status) { latest_status = status; });
    ASSERT_TRUE(stop_client->wait_for_service(2s));
  }
  void TearDown() override {
    runtime->active = false;
    pump(100ms);
    status_sub.reset(); stop_client.reset(); client.reset(); server.reset();
    executor.remove_node(node->get_node_base_interface());
    reference.reset(); node.reset();
  }
  bool refresh() {
    sample.activation_epoch = runtime->activation_epoch.load();
    sample.received_ns = motionSteadyNs(); sample.stamp_ns = node->now().nanoseconds();
    if (!runtime->samples.tryWrite(sample)) return false;
    ocs2::SystemObservation observation; observation.time = sample.reference_time;
    reference->setCurrentObservation(observation);
    return true;
  }
  void pump(std::chrono::milliseconds duration, bool feedback = true) {
    const auto end = std::chrono::steady_clock::now() + duration;
    do {
      if (feedback) refresh();
      executor.spin_some();
      std::this_thread::sleep_for(2ms);
    } while (std::chrono::steady_clock::now() < end);
  }
  template<class Future> bool wait(Future& future) {
    const auto end = std::chrono::steady_clock::now() + 3s;
    while (future.wait_for(0ms) != std::future_status::ready && std::chrono::steady_clock::now() < end) pump(5ms);
    return future.wait_for(0ms) == std::future_status::ready;
  }
  Action::Goal goal() {
    Action::Goal g;
    g.target.header.frame_id = "base";
    g.target.pose.position.x = 0.1; g.target.pose.position.y = 0.2; g.target.pose.position.z = 0.31;
    g.target.pose.orientation.w = 1;
    g.timeout = 10; g.settle_time = 0.1;
    return g;
  }
  Handle::SharedPtr send(const Action::Goal& g) {
    // The server runs on a separate thread and can accept before wait() pumps
    // feedback. Tests requiring stale data call async_send_goal directly.
    const auto deadline = std::chrono::steady_clock::now() + 100ms;
    while (!refresh()) {
      if (std::chrono::steady_clock::now() >= deadline) {
        ADD_FAILURE() << "Could not publish the test sample before sending the goal";
        return {};
      }
      std::this_thread::yield();
    }
    auto future = client->async_send_goal(g);
    if (!wait(future)) { ADD_FAILURE() << "No action acknowledgement"; return {}; }
    return future.get();
  }
  void commit() { wrapped->preSolverRun(10, 11, ocs2::vector_t::Zero(6)); }
  void stopAck() {
    sample.stop_ack = runtime->stop_request;
    sample.state = MotionStatus::STOPPING;
    reference->setAcceptingTargets(false);
  }
  std_srvs::srv::Trigger::Response::SharedPtr requestStop() {
    auto future = stop_client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    if (!wait(future)) { ADD_FAILURE() << "No stop response"; return {}; }
    return future.get();
  }
  rclcpp_lifecycle::LifecycleNode::SharedPtr node;
  rclcpp::executors::SingleThreadedExecutor executor;
  std::shared_ptr<ocs2::ReferenceManager> wrapped;
  std::shared_ptr<TcpReferenceManager> reference;
  std::shared_ptr<MotionRuntime> runtime;
  std::unique_ptr<MotionActionServer> server;
  rclcpp_action::Client<Action>::SharedPtr client;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr stop_client;
  rclcpp::Subscription<MotionStatus>::SharedPtr status_sub;
  MotionStatus latest_status;
  MotionSample sample;
};
}

TEST_F(MotionActionTest, ArrivalRequiresActualFeedbackAndSettlingAfterTrajectoryEnd) {
  auto h = send(goal()); ASSERT_TRUE(h);
  auto result = client->async_get_result(h);
  sample.reference_time = 100;
  pump(200ms);
  EXPECT_NE(result.wait_for(0ms), std::future_status::ready); // Reference ended, arm has not arrived.
  sample.pose[2] = 0.31;
  pump(55ms);
  EXPECT_NE(result.wait_for(0ms), std::future_status::ready);
  ASSERT_TRUE(wait(result));
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_TRUE(result.get().result->success);
}

TEST_F(MotionActionTest, ReactivationAwaitsCurrentEpochButNeverAdmitsOldFeedback) {
  pump(60ms);
  runtime->active=false; runtime->activate();
  pump(60ms,false);
  EXPECT_EQ(latest_status.state,MotionStatus::INITIALIZING);
  EXPECT_FALSE(latest_status.feedback_valid);
  pump(220ms,false);
  EXPECT_EQ(latest_status.state,MotionStatus::FAULT);
  EXPECT_EQ(latest_status.reason,MotionStatus::FEEDBACK_UNAVAILABLE);
  pump(60ms);
  EXPECT_EQ(latest_status.state,MotionStatus::IDLE);
  EXPECT_TRUE(latest_status.feedback_valid);
  runtime->active=false; runtime->activate();
  sample.valid=false; pump(60ms);
  EXPECT_EQ(latest_status.state,MotionStatus::FAULT);
}

TEST_F(MotionActionTest, TcpArrivalCannotCompleteBeforeRequestedBaseYawAndPosition) {
  auto g=goal();
  g.base_position_weight=5; g.base_yaw_weight=5;
  g.whole_body_references.resize(1);
  auto& base=g.whole_body_references[0].base_pose;
  base.header.frame_id="base"; base.pose.position.x=.1;
  base.pose.orientation.z=std::sin(.1); base.pose.orientation.w=std::cos(.1);
  auto h=send(g); ASSERT_TRUE(h); auto result=client->async_get_result(h);
  sample.reference_time=100; sample.pose[2]=.31;
  pump(250ms); EXPECT_NE(result.wait_for(0ms),std::future_status::ready);
  sample.whole_body_state[0]=.1;
  pump(250ms); EXPECT_NE(result.wait_for(0ms),std::future_status::ready);
  sample.whole_body_state[2]=.2;
  ASSERT_TRUE(wait(result)); EXPECT_TRUE(result.get().result->success);
  EXPECT_NEAR(result.get().result->base_yaw_error,0,1e-10);
}

TEST_F(MotionActionTest, PostureIsSoftAndMalformedWholeBodyGoalIsRejected) {
  auto g=goal(); g.posture_weight=.1; g.whole_body_references.resize(1);
  auto& posture=g.whole_body_references[0].posture;
  posture.name={"joint1"}; posture.position={4};
  EXPECT_FALSE(send(g));
  posture.position={.2};
  auto h=send(g); ASSERT_TRUE(h); auto result=client->async_get_result(h);
  sample.reference_time=100; sample.pose[2]=.31;
  ASSERT_TRUE(wait(result)); EXPECT_TRUE(result.get().result->success);
}

TEST_F(MotionActionTest, MotionRejectsConcurrentGoalsAndAllLegacyTargetInputs) {
  auto h = send(goal()); ASSERT_TRUE(h);
  EXPECT_FALSE(send(goal()));
  commit();
  const auto endpoint = wrapped->getTargetTrajectories().stateTrajectory.back();
  auto pose_pub = node->create_publisher<geometry_msgs::msg::Pose>("tcp_target", 1); pose_pub->on_activate();
  auto stamped_pub = node->create_publisher<geometry_msgs::msg::PoseStamped>("tcp_target/stamped", 1); stamped_pub->on_activate();
  auto relative_pub = node->create_publisher<geometry_msgs::msg::TwistStamped>("tcp_target/relative", 1); relative_pub->on_activate();
  auto twist_pub = node->create_publisher<geometry_msgs::msg::Twist>("tcp_target/twist", 1); twist_pub->on_activate();
  auto path_pub = node->create_publisher<nav_msgs::msg::Path>("target_path", 1); path_pub->on_activate();
  auto continuous_pub = node->create_publisher<nav_msgs::msg::Path>("target_path/continuous", 1); continuous_pub->on_activate();
  pump(100ms);
  auto p = goal().target; p.pose.position.z = 0.9;
  geometry_msgs::msg::TwistStamped d; d.twist.linear.z = 0.9;
  nav_msgs::msg::Path path; path.poses = {p};
  pose_pub->publish(p.pose); stamped_pub->publish(p); relative_pub->publish(d); twist_pub->publish(d.twist); path_pub->publish(path);
  continuous_pub->publish(path);
  pump(100ms); commit();
  EXPECT_EQ(wrapped->getTargetTrajectories().stateTrajectory.back(), endpoint);
}

TEST_F(MotionActionTest, CancelWaitsForControlLoopStopAcknowledgement) {
  auto h = send(goal()); ASSERT_TRUE(h);
  auto result = client->async_get_result(h);
  auto cancel = client->async_cancel_goal(h); ASSERT_TRUE(wait(cancel));
  pump(100ms);
  EXPECT_TRUE(runtime->stopRequested());
  EXPECT_NE(result.wait_for(0ms), std::future_status::ready);
  EXPECT_FALSE(send(goal()));
  stopAck(); ASSERT_TRUE(wait(result));
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::CANCELED);
  EXPECT_EQ(result.get().result->reason, MotionStatus::CANCELED);
  EXPECT_FALSE(runtime->stopRequested());
}

TEST_F(MotionActionTest, TimeoutStopsBeforeReturningFailure) {
  auto g = goal(); g.timeout = 0.25;
  auto h = send(g); ASSERT_TRUE(h);
  auto result = client->async_get_result(h);
  pump(400ms);
  EXPECT_TRUE(runtime->stopRequested());
  EXPECT_NE(result.wait_for(0ms), std::future_status::ready);
  stopAck(); ASSERT_TRUE(wait(result));
  EXPECT_EQ(result.get().result->reason, MotionStatus::TIMED_OUT);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::ABORTED);
}

TEST_F(MotionActionTest, AutomaticDeadlineAcceptsLongReferenceAndStillRequiresActualArrival) {
  auto g = goal(); g.timeout = 0;
  g.mode = Action::Goal::CONTINUOUS_PATH;
  auto p = g.target; p.pose.position.z = 3.0; g.waypoints.push_back(p);
  p.pose.position.z = 10.0; g.waypoints.push_back(p);
  auto h = send(g); ASSERT_TRUE(h); commit();
  EXPECT_GT(wrapped->getTargetTrajectories().timeTrajectory.back() - 10.0, 40.0);
  auto result = client->async_get_result(h);
  pump(250ms);
  EXPECT_FALSE(runtime->stopRequested());
  EXPECT_NE(result.wait_for(0ms), std::future_status::ready);
  sample.reference_time = 1000;
  pump(200ms); EXPECT_NE(result.wait_for(0ms), std::future_status::ready);
  sample.pose[2] = 10.0;
  ASSERT_TRUE(wait(result)); EXPECT_TRUE(result.get().result->success);
}

TEST_F(MotionActionTest, AutomaticTimeoutDoesNotAcceptNegativeOrNonfiniteValues) {
  for (double timeout : {-1.0, std::numeric_limits<double>::infinity(),
                        std::numeric_limits<double>::quiet_NaN()}) {
    auto g = goal(); g.timeout = timeout;
    EXPECT_FALSE(send(g));
  }
  EXPECT_TRUE(send(goal()));
}

TEST_F(MotionActionTest, InactiveWithoutConfirmedLifecycleHoldKeepsOwnership) {
  auto h = send(goal()); ASSERT_TRUE(h);
  auto result = client->async_get_result(h);
  runtime->active = false;  // Lifecycle stopped, but its final output write failed.
  pump(150ms);
  EXPECT_TRUE(runtime->stopRequested());
  EXPECT_NE(result.wait_for(0ms), std::future_status::ready);
  EXPECT_FALSE(reference->claimMotion());
  runtime->stopped_epoch = runtime->activation_epoch.load();
  ASSERT_TRUE(wait(result));
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(result.get().result->reason, MotionStatus::CONTROLLER_INACTIVE);
  EXPECT_FALSE(runtime->stopRequested());
}

TEST_F(MotionActionTest, PreviousActivationHoldCannotConfirmCurrentMotionStopped) {
  runtime->active = false;
  runtime->stopped_epoch = runtime->activation_epoch.load();
  runtime->activate();
  auto h = send(goal()); ASSERT_TRUE(h);
  auto result = client->async_get_result(h);
  runtime->active = false;
  pump(150ms);
  EXPECT_NE(result.wait_for(0ms), std::future_status::ready);
  EXPECT_FALSE(reference->claimMotion());
  runtime->stopped_epoch = runtime->activation_epoch.load();
  ASSERT_TRUE(wait(result));
  EXPECT_EQ(result.get().result->reason, MotionStatus::CONTROLLER_INACTIVE);
}

TEST_F(MotionActionTest, StaleFeedbackCannotCompleteOrContinueMotion) {
  auto h = send(goal()); ASSERT_TRUE(h);
  auto result = client->async_get_result(h);
  pump(350ms, false);
  EXPECT_TRUE(runtime->stopRequested());
  stopAck(); ASSERT_TRUE(wait(result));
  EXPECT_EQ(result.get().result->reason, MotionStatus::FEEDBACK_UNAVAILABLE);
}

TEST_F(MotionActionTest, RejectsInvalidAndInactiveGoalsAndReportsBadTransform) {
  auto g = goal(); g.speed_scale = 0; EXPECT_FALSE(send(g));
  g = goal(); g.target.pose.orientation.w = 0; EXPECT_FALSE(send(g));
  g = goal(); g.mode = Action::Goal::PATH; EXPECT_FALSE(send(g));
  runtime->active = false; EXPECT_FALSE(send(goal())); runtime->active = true;
  sample.state = MotionStatus::INITIALIZING; EXPECT_FALSE(send(goal())); sample.state = MotionStatus::IDLE;
  g = goal(); g.target.header.frame_id = "absent";
  auto h = send(g); ASSERT_TRUE(h);
  auto result = client->async_get_result(h); ASSERT_TRUE(wait(result));
  EXPECT_EQ(result.get().result->reason, MotionStatus::INVALID_GOAL);
  EXPECT_FALSE(runtime->stopRequested());
}

TEST_F(MotionActionTest, RelativeUsesMeasuredTcpAxesAndPerGoalScaling) {
  // Measured TCP is rotated +90 degrees around world Z: local X is world Y.
  sample.pose[5] = sample.pose[6] = std::sqrt(0.5);
  auto g = goal(); g.mode = Action::Goal::RELATIVE; g.relative.header.frame_id = "tcp";
  g.relative.twist.linear.x = 0.02; g.speed_scale = 0.1;
  auto h = send(g); ASSERT_TRUE(h); commit();
  const auto& trajectory = wrapped->getTargetTrajectories();
  EXPECT_NEAR(trajectory.stateTrajectory.front()(1), 0.2, 1e-12);
  EXPECT_NEAR(trajectory.stateTrajectory.back()(1), 0.22, 1e-12);
  EXPECT_NEAR(trajectory.stateTrajectory.back()(0), 0.1, 1e-12);
  EXPECT_GE(trajectory.timeTrajectory.back() - trajectory.timeTrajectory.front(), 1.875 * 0.02 / 0.03);
}

TEST_F(MotionActionTest, ControllerFaultHasStructuredReasonAndNeedsStopAck) {
  auto h = send(goal()); ASSERT_TRUE(h);
  auto result = client->async_get_result(h);
  sample.state = MotionStatus::FAULT; sample.reason = MotionStatus::SOLVER_FAILED;
  pump(100ms); EXPECT_TRUE(runtime->stopRequested());
  stopAck(); ASSERT_TRUE(wait(result));
  EXPECT_EQ(result.get().result->reason, MotionStatus::SOLVER_FAILED);
}

TEST_F(MotionActionTest, InvalidatedReferenceSessionCannotResumeOldTask) {
  auto h = send(goal()); ASSERT_TRUE(h);
  auto result = client->async_get_result(h);
  reference->setAcceptingTargets(false);
  reference->setAcceptingTargets(true);
  pump(100ms);
  EXPECT_TRUE(runtime->stopRequested());
  stopAck(); ASSERT_TRUE(wait(result));
  EXPECT_EQ(result.get().result->reason, MotionStatus::REFERENCE_FAILED);
}

TEST_F(MotionActionTest, TopicStopIsAcknowledgedBeforeAcceptingFreshTargetsWithoutResume) {
  auto pub = node->create_publisher<geometry_msgs::msg::Pose>("tcp_target", 1);
  pub->on_activate(); pump(80ms);
  auto target = goal().target.pose; target.position.z = 0.5;
  pub->publish(target); pump(50ms); commit();
  EXPECT_DOUBLE_EQ(wrapped->getTargetTrajectories().stateTrajectory.back()(2), 0.5);
  auto response = requestStop(); ASSERT_TRUE(response); EXPECT_TRUE(response->success);
  const auto token = runtime->stop_request.load();
  response = requestStop(); ASSERT_TRUE(response); EXPECT_TRUE(response->success);
  EXPECT_EQ(runtime->stop_request.load(), token);  // Repeated stop is idempotent.
  reference->setAcceptingTargets(false);  // Next control cycle closes inputs before hold acknowledgement.
  target.position.z = 0.9;
  pub->publish(target); pump(100ms); commit();
  EXPECT_DOUBLE_EQ(wrapped->getTargetTrajectories().stateTrajectory.back()(2), 0.5);
  EXPECT_TRUE(runtime->stopRequested());
  EXPECT_EQ(latest_status.state, MotionStatus::STOPPING);
  EXPECT_FALSE(send(goal()));
  stopAck(); pump(100ms);
  EXPECT_FALSE(runtime->stopRequested());
  // Simulate the normal RT reinitialization: measured hold and a fresh policy.
  ASSERT_TRUE(reference->requestReset(Eigen::Map<const Eigen::Matrix<double, 7, 1>>(sample.pose.data()), 10));
  pump(50ms); ASSERT_TRUE(reference->resetReady());
  sample.state = MotionStatus::IDLE;
  reference->setAcceptingTargets(true);
  pub->publish(target); pump(80ms); commit();
  EXPECT_DOUBLE_EQ(wrapped->getTargetTrajectories().stateTrajectory.back()(2), 0.9);
  EXPECT_EQ(latest_status.state, MotionStatus::IDLE);
  EXPECT_TRUE(send(goal()));
}

TEST_F(MotionActionTest, StopServiceAbortsOwnedActionAndDoesNotClearFault) {
  auto h = send(goal()); ASSERT_TRUE(h);
  auto result = client->async_get_result(h);
  auto response = requestStop(); ASSERT_TRUE(response); EXPECT_TRUE(response->success);
  pump(80ms); EXPECT_NE(result.wait_for(0ms), std::future_status::ready);
  sample.reason = MotionStatus::SOLVER_FAILED;
  stopAck(); ASSERT_TRUE(wait(result));
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::ABORTED);
  sample.state = MotionStatus::FAULT; pump(100ms);
  EXPECT_EQ(latest_status.reason, MotionStatus::SOLVER_FAILED);
  EXPECT_FALSE(send(goal()));
  runtime->active = false;
  response = requestStop(); ASSERT_TRUE(response); EXPECT_FALSE(response->success);
}

TEST_F(MotionActionTest, PriorActivationFeedbackCannotAdmitNewMotion) {
  refresh();
  runtime->active = false;
  runtime->activate();  // Recent timestamp, but feedback belongs to the old activation.
  pump(60ms, false);
  EXPECT_FALSE(latest_status.feedback_valid);
  auto future = client->async_send_goal(goal());
  pump(60ms, false);
  ASSERT_EQ(future.wait_for(0ms), std::future_status::ready);
  EXPECT_FALSE(future.get());
  EXPECT_TRUE(send(goal()));  // Fresh current-activation feedback restores admission.
}

TEST_F(MotionActionTest, FullPathIsInterpolatedAndZeroDistanceStillRequiresFreshSettling) {
  auto g = goal(); g.mode = Action::Goal::PATH;
  g.waypoints = {g.target, g.target}; g.waypoints.back().pose.position.z = 0.32;
  auto h = send(g); ASSERT_TRUE(h); commit();
  const auto& t = wrapped->getTargetTrajectories();
  EXPECT_GT(t.stateTrajectory.size(), 2u);
  EXPECT_NEAR(t.stateTrajectory.front()(2), 0.3, 1e-12);
  EXPECT_NEAR(t.stateTrajectory.back()(2), 0.32, 1e-12);
  auto result = client->async_get_result(h);
  sample.pose[2] = 0.32; sample.reference_time = 100;
  ASSERT_TRUE(wait(result));
  EXPECT_TRUE(result.get().result->success);
}

TEST_F(MotionActionTest, ContinuousPathUsesBufferedReferenceAndPassesIntermediateFrames) {
  commit();
  const auto old = wrapped->getTargetTrajectories().stateTrajectory.back();
  auto g = goal(); g.mode = Action::Goal::CONTINUOUS_PATH;
  for (int i = 1; i <= 6; ++i) {
    auto p = g.target; p.pose.position.z = 0.3 + 0.01 * i;
    g.waypoints.push_back(p);
  }
  auto h = send(g); ASSERT_TRUE(h);
  EXPECT_EQ(wrapped->getTargetTrajectories().stateTrajectory.back(), old);
  commit();  // Only OCS2's iteration boundary activates the new complete path.
  const auto& t = wrapped->getTargetTrajectories();
  size_t middle = 0;
  for (size_t i = 0; i < t.stateTrajectory.size(); ++i)
    if (std::abs(t.stateTrajectory[i][2] - 0.33) < 1e-12) middle = i;
  ASSERT_GT(middle, 0u); ASSERT_LT(middle + 1, t.stateTrajectory.size());
  EXPECT_GT((t.stateTrajectory[middle + 1][2] - t.stateTrajectory[middle - 1][2]) /
            (t.timeTrajectory[middle + 1] - t.timeTrajectory[middle - 1]), 0.01);
  auto result = client->async_get_result(h);
  sample.pose[2] = 0.36; sample.reference_time = 100;
  ASSERT_TRUE(wait(result)); EXPECT_TRUE(result.get().result->success);
}

TEST_F(MotionActionTest, InvalidContinuousGeometryLeavesPreviousReferenceUnchanged) {
  commit(); const auto old = wrapped->getTargetTrajectories().stateTrajectory.back();
  auto g = goal(); g.mode = Action::Goal::CONTINUOUS_PATH;
  auto p = g.target; p.pose.position.x += 0.2;
  g.waypoints.push_back(p); p.pose.position.y += 0.2;
  p.pose.orientation.z = 1; p.pose.orientation.w = 0; // Ambiguous >3 rad chart, even with no deviation bound.
  g.waypoints.push_back(p);
  auto h = send(g); ASSERT_TRUE(h);
  auto result = client->async_get_result(h); ASSERT_TRUE(wait(result));
  EXPECT_EQ(result.get().result->reason, MotionStatus::INVALID_GOAL);
  commit(); EXPECT_EQ(wrapped->getTargetTrajectories().stateTrajectory.back(), old);
  EXPECT_FALSE(runtime->stopRequested());
  EXPECT_TRUE(send(goal()));
}

TEST_F(MotionActionTest, AtTargetStillWaitsForEveryMeasuredSpeedAndValidEstimate) {
  auto g = goal(); g.settle_time = 0.2;
  auto h = send(g); ASSERT_TRUE(h);
  auto result = client->async_get_result(h);
  sample.pose[2] = 0.31; sample.reference_time = 100;
  for (size_t axis = 0; axis < MotionSpeeds::Count; ++axis) {
    sample.speeds.values.fill(0); sample.speeds.values[axis] = 0.1;
    pump(250ms);
    EXPECT_NE(result.wait_for(0ms), std::future_status::ready);
    EXPECT_EQ(latest_status.state, MotionStatus::SETTLING);
  }
  sample.speeds.values.fill(0); sample.speeds.valid = false;
  pump(250ms); EXPECT_NE(result.wait_for(0ms), std::future_status::ready);
  sample.speeds.valid = true;
  sample.speeds.values[0] = std::numeric_limits<double>::quiet_NaN();
  pump(250ms); EXPECT_NE(result.wait_for(0ms), std::future_status::ready);
  sample.speeds.values.fill(0);
  pump(110ms); EXPECT_NE(result.wait_for(0ms), std::future_status::ready);
  // A new motion burst resets the entire settling dwell, not just one tick.
  sample.speeds.values[MotionSpeeds::BaseAngular] = 0.1; pump(75ms);
  sample.speeds.values.fill(0); pump(110ms);
  EXPECT_NE(result.wait_for(0ms), std::future_status::ready);
  ASSERT_TRUE(wait(result)); EXPECT_TRUE(result.get().result->success);
}

TEST_F(MotionActionTest, SettlingThresholdsCannotBeSilentlyChangedOnline) {
  EXPECT_FALSE(node->set_parameter(rclcpp::Parameter("settle_tcp_linear_velocity", 0.2)).successful);
  EXPECT_FALSE(node->set_parameter(rclcpp::Parameter("settle_joint_velocity", "invalid")).successful);
  EXPECT_DOUBLE_EQ(node->get_parameter("settle_tcp_linear_velocity").as_double(), 0.005);
}

namespace {
class StreamMotionTest : public MotionActionTest {
protected:
  bool streamMode() const override { return true; }
  std_srvs::srv::SetBool::Response::SharedPtr enable(bool value) {
    auto c=node->create_client<std_srvs::srv::SetBool>(streamService());
    if (!c->wait_for_service(1s)) return {};
    auto request=std::make_shared<std_srvs::srv::SetBool::Request>(); request->data=value;
    auto f=c->async_send_request(request);
    if (!wait(f)) return {};
    return f.get();
  }
  void publishTarget(double z=0.3, double age=0) {
    auto pub=node->create_publisher<geometry_msgs::msg::PoseStamped>(streamTopic(),1);
    pub->on_activate();
    pump(20ms);
    auto p=goal().target; p.pose.position.z=z;
    p.header.stamp=node->now()-rclcpp::Duration::from_seconds(age);
    pub->publish(p); pump(10ms);
  }
};
}
TEST_F(StreamMotionTest, RequiresFreshNearCurrentTargetAndPolicy) {
  EXPECT_FALSE(enable(true)->success);
  publishTarget(0.5); EXPECT_FALSE(enable(true)->success);
  publishTarget(0.3,1.0); EXPECT_FALSE(enable(true)->success);
  publishTarget();
  EXPECT_TRUE(enable(true)->success);
  EXPECT_TRUE(runtime->stream_enabled.load());
  EXPECT_GT(runtime->stream_received_ns.load(),0);
  sample.state=MotionStatus::INITIALIZING; refresh();
  EXPECT_FALSE(enable(true)->success);
}
TEST_F(StreamMotionTest, ContinuousStampedInputDoesNotGenerateFourSecondPath) {
  publishTarget(); ASSERT_TRUE(enable(true)->success);
  publishTarget(0.31); commit();
  const auto& reference_target=wrapped->getTargetTrajectories();
  ASSERT_EQ(reference_target.stateTrajectory.size(),1U);
  EXPECT_NEAR(reference_target.stateTrajectory.back()[2],0.31,1e-9);
  EXPECT_FALSE(send(goal())); // no competing finite Action
}
TEST_F(StreamMotionTest, StreamIntakeDoesNotWaitForTheParentExecutor) {
  auto publisher = node->create_publisher<geometry_msgs::msg::PoseStamped>(streamTopic(), 1);
  publisher->on_activate();
  pump(30ms);
  publishTarget(); ASSERT_TRUE(enable(true)->success);
  auto target = goal().target;
  target.pose.position.z = .3;
  const auto deadline = std::chrono::steady_clock::now() + 160ms;
  // Model a controller-manager/ordinary callback occupying its executor. The
  // hardware feedback and source remain live on their own threads in production.
  // Do not spin the parent executor during this interval.
  while (std::chrono::steady_clock::now() < deadline) {
    refresh();
    target.header.stamp = node->now();
    publisher->publish(target);
    std::this_thread::sleep_for(5ms);
  }
  EXPECT_LT(motionSteadyNs() - runtime->stream_received_ns.load(), 50000000);
  EXPECT_FALSE(runtime->streamExpired(motionSteadyNs()));
}
TEST_F(StreamMotionTest, DiagnosticsDistinguishIntakeGapFromRejectedTargets) {
  publishTarget(); ASSERT_TRUE(enable(true)->success);
  auto pub = node->create_publisher<geometry_msgs::msg::PoseStamped>(streamTopic(), 1);
  pub->on_activate(); pump(20ms);
  auto target = goal().target; target.header.frame_id = "wrong";
  for (int i=0; i<20; ++i) {
    target.header.stamp=node->now(); pub->publish(target); pump(5ms);
  }
  EXPECT_NE(latest_status.message.find("last live decision=wrong frame"), std::string::npos);
  EXPECT_TRUE(runtime->streamExpired(motionSteadyNs()));
  sample.state=MotionStatus::FAULT; sample.reason=MotionStatus::TIMED_OUT;
  runtime->stream_enabled=false; refresh();
  for (int i=0; i<20; ++i) {
    target.header.stamp=node->now(); pub->publish(target); pump(5ms);
  }
  EXPECT_NE(latest_status.message.find("last live decision=wrong frame"), std::string::npos);
  EXPECT_NE(latest_status.message.find("stream callbacks="), std::string::npos);
}
TEST_F(StreamMotionTest, DisableWaitsForHoldAndMeasuredStandstill) {
  publishTarget(); ASSERT_TRUE(enable(true)->success);
  EXPECT_FALSE(enable(false)->success);
  EXPECT_FALSE(runtime->stream_enabled.load());
  EXPECT_TRUE(runtime->stopRequested());
  publishTarget(0.32);
  EXPECT_FALSE(enable(true)->success);
  stopAck(); sample.speeds.values[MotionSpeeds::ArmJoint]=0.1; pump(80ms);
  EXPECT_FALSE(enable(false)->success);
  sample.speeds.values.fill(0); sample.state=MotionStatus::IDLE; pump(20ms);
  EXPECT_TRUE(enable(false)->success);
  EXPECT_FALSE(enable(true)->success); // pre-stop target cannot re-arm
}
TEST_F(StreamMotionTest, ActivationCannotReuseOldStream) {
  publishTarget(); ASSERT_TRUE(enable(true)->success);
  runtime->activate(); refresh();
  EXPECT_FALSE(runtime->stream_enabled.load());
  EXPECT_FALSE(enable(true)->success);
}

TEST_F(StreamMotionTest, PublicTargetsCannotCompeteWithTheExclusiveStream) {
  publishTarget(); ASSERT_TRUE(enable(true)->success);
  // Endpoints remain available across mode changes, but public targets cannot
  // replace the gated stream's reference or refresh its command watchdog.
  auto pub = node->create_publisher<geometry_msgs::msg::Pose>("tcp_target", 1);
  pub->on_activate(); pump(20ms);
  ASSERT_EQ(pub->get_subscription_count(), 1u);
  commit();
  const auto before = wrapped->getTargetTrajectories().stateTrajectory.back();
  const auto receipt = runtime->stream_received_ns.load();
  auto target = goal().target.pose;
  target.position.z = .5;
  pub->publish(target); pump(20ms); commit();
  EXPECT_EQ(wrapped->getTargetTrajectories().stateTrajectory.back(), before);
  EXPECT_EQ(runtime->stream_received_ns.load(), receipt);
  EXPECT_FALSE(send(goal()));
}

TEST_F(StreamMotionTest, RejectedMessagesCannotRefreshTheControlLoopWatchdog) {
  publishTarget(); ASSERT_TRUE(enable(true)->success);
  auto pub = node->create_publisher<geometry_msgs::msg::PoseStamped>(streamTopic(), 1);
  pub->on_activate(); pump(20ms);
  auto p = goal().target; p.header.stamp = node->now();
  pub->publish(p); pump(10ms);
  const auto receipt = runtime->stream_received_ns.load();
  ASSERT_GT(receipt, 0);
  // Duplicate, wrong-frame, stale, zero and malformed targets cannot keep it alive.
  pub->publish(p); pump(10ms);
  EXPECT_EQ(runtime->stream_received_ns.load(), receipt);
  p.header.frame_id = "wrong"; p.header.stamp = node->now();
  pub->publish(p); pump(10ms);
  EXPECT_EQ(runtime->stream_received_ns.load(), receipt);
  p.header.frame_id = "base"; p.header.stamp = node->now() - rclcpp::Duration::from_seconds(1);
  pub->publish(p); pump(10ms);
  EXPECT_EQ(runtime->stream_received_ns.load(), receipt);
  p.header.stamp = builtin_interfaces::msg::Time{};
  pub->publish(p); pump(10ms);
  EXPECT_EQ(runtime->stream_received_ns.load(), receipt);
  p.header.stamp = node->now(); p.pose.position.x = std::numeric_limits<double>::quiet_NaN();
  pub->publish(p); pump(10ms);
  EXPECT_EQ(runtime->stream_received_ns.load(), receipt);
}

TEST_F(StreamMotionTest, DisableAfterDeactivationRequiresConfirmedLifecycleHold) {
  publishTarget(); ASSERT_TRUE(enable(true)->success);
  runtime->active = false;
  EXPECT_FALSE(enable(false)->success);
  runtime->stopped_epoch = runtime->activation_epoch.load();
  EXPECT_TRUE(enable(false)->success);
  EXPECT_FALSE(runtime->stream_enabled.load());
}

namespace {
class StandardStreamDisableTest : public StreamMotionTest {
protected:
  bool streamMode() const override { return false; }
};
}
TEST_F(StandardStreamDisableTest, DisableStopsReadyProfileWithoutClearingItsFault) {
  sample.state=MotionStatus::FAULT; sample.reason=MotionStatus::POLICY_FAILED; refresh();
  EXPECT_FALSE(enable(true)->success);
  EXPECT_FALSE(enable(false)->success);
  EXPECT_TRUE(runtime->stopRequested());
  stopAck(); pump(100ms);
  sample.state=MotionStatus::FAULT; sample.valid=false; pump(20ms);
  EXPECT_FALSE(enable(false)->success);
  sample.valid=true; sample.speeds.values[MotionSpeeds::ArmJoint]=.1; pump(20ms);
  EXPECT_FALSE(enable(false)->success);
  sample.speeds.values.fill(0); pump(20ms);
  EXPECT_TRUE(enable(false)->success);
  EXPECT_FALSE(runtime->stream_enabled.load());
  EXPECT_EQ(sample.reason,MotionStatus::POLICY_FAILED);
  runtime->active=false; runtime->stopped_epoch=runtime->activation_epoch.load();
  EXPECT_FALSE(runtime->canReconfigure()); // Stopping is not permission to clear/restart a fault.
}
TEST_F(StandardStreamDisableTest, DisableCancelsFiniteMotionOnlyAfterStopAcknowledgement) {
  auto h=send(goal()); ASSERT_TRUE(h); auto result=client->async_get_result(h);
  EXPECT_FALSE(enable(false)->success);
  EXPECT_NE(result.wait_for(0ms),std::future_status::ready);
  stopAck(); pump(100ms);
  ASSERT_TRUE(wait(result)); EXPECT_EQ(result.get().code,rclcpp_action::ResultCode::ABORTED);
  sample.state=MotionStatus::IDLE; pump(20ms);
  EXPECT_TRUE(enable(false)->success);
  EXPECT_FALSE(enable(true)->success); // Standard mode still cannot accept streaming commands.
}
TEST_F(StandardStreamDisableTest, InactiveReadyProfileRequiresLifecycleHoldConfirmation) {
  runtime->active=false;
  EXPECT_FALSE(enable(false)->success);
  runtime->stopped_epoch=runtime->activation_epoch.load();
  EXPECT_TRUE(enable(false)->success);
}

namespace {
class ApplicationEndpointsTest : public StreamMotionTest {
protected:
  std::string streamTopic() const override { return "/application/target"; }
  std::string streamService() const override { return "/application/enable"; }
};
}
TEST_F(ApplicationEndpointsTest, AdapterEndpointsAreSelectedEntirelyByConfiguration) {
  publishTarget(); ASSERT_TRUE(enable(true)->success);
  publishTarget(0.31); commit();
  ASSERT_EQ(wrapped->getTargetTrajectories().stateTrajectory.size(), 1u);
  EXPECT_NEAR(wrapped->getTargetTrajectories().stateTrajectory.back()[2], 0.31, 1e-9);
  EXPECT_EQ(node->count_subscribers("/motion_test/controller/pose_target"), 0u);
}

namespace {
class CylindricalArrivalTest : public MotionActionTest {
protected:
  bool fixedBase() const override { return true; }
  Action::Goal transfer() {
    auto g = goal();
    g.mode = Action::Goal::PATH;
    g.speed_scale = 1.0;
    g.position_tolerance = 0.006;
    g.arrival_axis.z = 1.; g.axial_tolerance_negative = .015;
    g.arrival_speed_limits[0] = .008; g.arrival_speed_limits[2] = .10;
    auto waypoint = g.target;
    waypoint.pose.position.z = 0.375;
    g.waypoints.push_back(waypoint);
    waypoint.pose.position.x += 0.45;
    g.waypoints.push_back(waypoint);
    waypoint.pose.position.z = 0.31;
    g.waypoints.push_back(waypoint);
    return g;
  }
};
}

TEST_F(CylindricalArrivalTest, OnlySettledVerticalEndpointCanRelease) {
  auto g = transfer();
  auto h = send(g); ASSERT_TRUE(h);
  auto result = client->async_get_result(h);
  const auto& target = g.waypoints.back().pose.position;
  sample.pose[0] = target.x;
  sample.pose[2] = target.z - 0.011;
  auto pending = [&] { pump(150ms); EXPECT_NE(result.wait_for(0ms), std::future_status::ready); };
  pending();  // Even a measured point inside the window cannot finish early.
  sample.reference_time = 100;
  sample.pose[2] = target.z + 0.001; pending();
  sample.pose[2] = target.z - 0.016; pending();
  sample.pose[2] = target.z - 0.011;
  sample.pose[0] = target.x + 0.007; pending();
  sample.pose[0] = target.x + 0.003;
  sample.speeds.values[MotionSpeeds::ArmJoint] = 0.11; pending();
  sample.speeds.values[MotionSpeeds::ArmJoint] = 0.09;
  sample.speeds.values[MotionSpeeds::TcpLinear] = 0.009; pending();
  sample.speeds.values[MotionSpeeds::TcpLinear] = 0.007;
  ASSERT_TRUE(wait(result)); EXPECT_TRUE(result.get().result->success);
  EXPECT_GT(result.get().result->position_error, g.position_tolerance);
}

class SymmetricArrivalTest : public CylindricalArrivalTest {
protected:
  Action::Goal transfer() {
    auto g = CylindricalArrivalTest::transfer(); g.axial_tolerance_positive = .015; return g;
  }
};

TEST_F(SymmetricArrivalTest, ContinuousReferenceUsesCallerArrivalWindow) {
  auto g = transfer(); g.mode = Action::Goal::CONTINUOUS_PATH;
  // A smooth downward path ending in a vertical approach.
  g.waypoints.clear();
  auto p = g.target;
  p.pose.position.z = .30; p.pose.position.x += .04; g.waypoints.push_back(p);
  p.pose.position.z = .28; p.pose.position.x += .04; g.waypoints.push_back(p);
  p.pose.position.z = .26; g.waypoints.push_back(p);
  g.position_tolerance = .015; g.settle_time = .12;
  auto h = send(g); ASSERT_TRUE(h);
  auto result = client->async_get_result(h);
  commit();
  sample.pose[0] = p.pose.position.x-.014; sample.pose[2] = p.pose.position.z+.014;
  sample.speeds.values[MotionSpeeds::TcpLinear] = .007;
  sample.speeds.values[MotionSpeeds::ArmJoint] = .09;
  pump(180ms); EXPECT_NE(result.wait_for(0ms), std::future_status::ready);
  sample.reference_time = 100.;
  ASSERT_TRUE(wait(result)); EXPECT_TRUE(result.get().result->success);
}

TEST_F(SymmetricArrivalTest, BoundedCylinderAtReferenceEndIncludesMeasuredPositiveZError) {
  auto g = transfer();
  g.settle_time = .12;
  g.position_tolerance = .015;
  auto h = send(g); ASSERT_TRUE(h);
  auto result = client->async_get_result(h);
  const auto& target = g.waypoints.back().pose.position;
  sample.pose[0] = target.x - .00268;
  sample.pose[2] = target.z + .00256;
  auto pending = [&] {
    pump(180ms);
    ASSERT_NE(result.wait_for(0ms), std::future_status::ready);
  };
  pending(); // The trajectory is still moving.
  sample.reference_time = 100;
  sample.pose[2] = target.z + .016; pending();
  sample.pose[2] = target.z - .016; pending();
  sample.pose[2] = target.z + .014;
  sample.pose[0] = target.x - .016; pending();
  sample.pose[0] = target.x - .014;
  sample.speeds.values[MotionSpeeds::TcpLinear] = .009; pending();
  sample.speeds.values[MotionSpeeds::TcpLinear] = .007;
  pump(60ms); EXPECT_NE(result.wait_for(0ms), std::future_status::ready);
  sample.pose[0] = target.x - .00268; sample.pose[2] = target.z + .00256;
  ASSERT_TRUE(wait(result)); EXPECT_TRUE(result.get().result->success);
}

TEST_F(CylindricalArrivalTest, DefaultCriteriaRemainSphericalIndependentOfPathGeometry) {
  auto g = transfer();
  g.waypoints.back().pose.position.x += 0.01;
  g.arrival_axis = geometry_msgs::msg::Vector3{}; g.axial_tolerance_negative = 0.; g.arrival_speed_limits.fill(0.);
  auto h = send(g); ASSERT_TRUE(h);
  auto result = client->async_get_result(h);
  sample.reference_time = 100;
  sample.pose[0] = g.waypoints.back().pose.position.x;
  sample.pose[2] = g.waypoints.back().pose.position.z - 0.011;
  pump(200ms); EXPECT_NE(result.wait_for(0ms), std::future_status::ready);
  sample.pose[2] = g.waypoints.back().pose.position.z;
  sample.speeds.values[MotionSpeeds::ArmJoint] = 0.09;
  pump(200ms); EXPECT_NE(result.wait_for(0ms), std::future_status::ready);
  sample.speeds.values[MotionSpeeds::ArmJoint] = 0.0;
  sample.speeds.values[MotionSpeeds::TcpLinear] = 0.007;
  pump(200ms); EXPECT_NE(result.wait_for(0ms), std::future_status::ready);
  sample.speeds.values[MotionSpeeds::TcpLinear] = 0.0;
  ASSERT_TRUE(wait(result)); EXPECT_TRUE(result.get().result->success);
}

namespace {
class TimedReferenceTest : public MotionActionTest {
protected:
  Action::Goal timed() {
    auto g = goal(); g.mode = Action::Goal::TIMED_PATH;
    auto start = g.target; start.pose.position.z = .3;
    g.waypoints = {start, g.target}; g.time_from_start = {0., .37};
    return g;
  }
};
}
TEST_F(TimedReferenceTest, PreservesCallerSamplesAndTimesWithoutRetiming) {
  auto g = timed();
  auto middle = g.waypoints.front(); middle.pose.position.z = .306;
  g.waypoints.insert(g.waypoints.begin()+1, middle); g.time_from_start = {0., .11, .37};
  auto h = send(g); ASSERT_TRUE(h); commit();
  const auto& trajectory = wrapped->getTargetTrajectories();
  ASSERT_EQ(trajectory.timeTrajectory.size(), 3u);
  for (size_t i = 0; i < 3; ++i) {
    EXPECT_DOUBLE_EQ(trajectory.timeTrajectory[i], 10.+g.time_from_start[i]);
    EXPECT_DOUBLE_EQ(trajectory.stateTrajectory[i][2], g.waypoints[i].pose.position.z);
  }
  auto result = client->async_get_result(h);
  sample.pose[2] = .31; sample.reference_time = 10.36;
  pump(180ms); EXPECT_NE(result.wait_for(0ms), std::future_status::ready);
  sample.reference_time = 10.37;
  ASSERT_TRUE(wait(result)); EXPECT_TRUE(result.get().result->success);
}

TEST_F(TimedReferenceTest, PostureUsesIdenticalCallerTimingAndRejectsStartJump) {
  auto g=timed();g.posture_weight=12.;g.whole_body_references.resize(2);
  for(auto& r:g.whole_body_references)r.posture.name={"joint1"};
  g.whole_body_references[0].posture.position={.2};
  g.whole_body_references[1].posture.position={.5};
  auto h=send(g);ASSERT_TRUE(h);
  auto result=client->async_get_result(h);ASSERT_TRUE(wait(result));
  EXPECT_EQ(result.get().result->reason,MotionStatus::INVALID_GOAL);
  EXPECT_FALSE(server->timedMotion().goal);
  reference->preSolverRun(10,11,ocs2::vector_t::Zero(9));EXPECT_FALSE(reference->wholeBodyReference()->solver);
  g.whole_body_references[0].posture.position={0.};
  h=send(g);ASSERT_TRUE(h);reference->preSolverRun(10,11,ocs2::vector_t::Zero(9));
  const auto body=reference->wholeBodyReference()->solver;ASSERT_TRUE(body);
  EXPECT_TRUE(body->caller_timed);
  EXPECT_DOUBLE_EQ(body->times.front(),10.);
  EXPECT_DOUBLE_EQ(body->times.back(),10.37);
  EXPECT_NEAR(body->sample(10.185)[3],.25,1e-10);
  EXPECT_DOUBLE_EQ(wrapped->getTargetTrajectories().timeTrajectory.back(),body->times.back());
}
TEST_F(TimedReferenceTest, CommittedPathUsesTheReferenceClockAndExpiresOnStop) {
  auto g = timed();
  g.posture_weight = 12.;
  g.whole_body_references.resize(2);
  for (auto& r : g.whole_body_references) {
    r.posture.name = {"joint1"};
    r.posture.position = {0.};
  }
  auto handle = send(g);
  ASSERT_TRUE(handle);
  sample.reference_time = 10.185;
  pump(100ms);
  auto path = server->timedMotion();
  ASSERT_TRUE(path.goal);
  ASSERT_FALSE(path.id.empty());
  EXPECT_EQ(path.id, latest_status.goal_id);
  EXPECT_NEAR(path.elapsed, .185, 1e-9);
  EXPECT_EQ(path.goal->time_from_start, g.time_from_start);
  EXPECT_TRUE(requestStop()->success);
  EXPECT_FALSE(server->timedMotion().goal);
  stopAck();
  pump(80ms);
  EXPECT_FALSE(server->timedMotion().goal);
}

TEST_F(TimedReferenceTest, RejectsInvalidTimesFramesAndAmbiguousScalingBeforeOwnership) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  for (const auto& times : std::vector<std::vector<double>>{{}, {0.}, {.1,.2}, {0.,0.},
        {0.,-1.}, {0.,nan}, {0.,3600.1}}) {
    auto g = timed(); g.time_from_start = times; EXPECT_FALSE(send(g));
  }
  auto g = timed(); g.speed_scale = .5; EXPECT_FALSE(send(g));
  g = timed(); g.waypoints.back().header.frame_id = "other"; EXPECT_FALSE(send(g));
  g = timed(); g.waypoints.back().header.stamp.sec = 1; EXPECT_FALSE(send(g));
  g = timed(); g.mode = Action::Goal::PATH; EXPECT_FALSE(send(g));
  ASSERT_TRUE(send(timed())); // Rejected requests did not retain ownership.
}
TEST_F(TimedReferenceTest, RejectsStartJumpWithoutCommittingReference) {
  auto g = timed(); g.waypoints.front().pose.position.x += .02;
  auto h = send(g); ASSERT_TRUE(h);
  auto result = client->async_get_result(h); ASSERT_TRUE(wait(result));
  EXPECT_FALSE(result.get().result->success);
  EXPECT_EQ(result.get().result->reason, MotionStatus::INVALID_GOAL);
  commit(); EXPECT_EQ(wrapped->getTargetTrajectories().timeTrajectory.size(), 1u);
}
TEST_F(TimedReferenceTest, CancelStillRequiresRealTimeHoldAcknowledgement) {
  auto h = send(timed()); ASSERT_TRUE(h);
  auto result = client->async_get_result(h);
  auto cancel = client->async_cancel_goal(h); ASSERT_TRUE(wait(cancel));
  pump(150ms); EXPECT_NE(result.wait_for(0ms), std::future_status::ready);
  stopAck(); ASSERT_TRUE(wait(result));
  EXPECT_EQ(result.get().result->reason, MotionStatus::CANCELED);
}
TEST_F(TimedReferenceTest, DeadlineStillRequiresRealTimeHoldAcknowledgement) {
  auto g = timed(); g.timeout = .25;
  auto h = send(g); ASSERT_TRUE(h);
  auto result = client->async_get_result(h);
  pump(300ms); EXPECT_NE(result.wait_for(0ms), std::future_status::ready);
  stopAck(); ASSERT_TRUE(wait(result));
  EXPECT_EQ(result.get().result->reason, MotionStatus::TIMED_OUT);
}
TEST_F(TimedReferenceTest, ArrivalCriteriaValidateAndDoNotLeakToNextGoal) {
  auto g = timed(); g.arrival_axis.x = .5; EXPECT_FALSE(send(g));
  g = timed(); g.axial_tolerance_positive = .01; EXPECT_FALSE(send(g));
  g = timed(); g.arrival_speed_limits[0] = -1.; EXPECT_FALSE(send(g));
  g = timed(); g.arrival_axis.x = 1.; g.axial_tolerance_positive = .02;
  g.arrival_speed_limits[2] = .1;
  auto h = send(g); ASSERT_TRUE(h); auto result = client->async_get_result(h);
  sample.pose[0] = .115; sample.pose[2] = .31; sample.reference_time = 11.;
  sample.speeds.values[MotionSpeeds::ArmJoint] = .08;
  ASSERT_TRUE(wait(result)); EXPECT_TRUE(result.get().result->success);
  h = send(goal()); ASSERT_TRUE(h); result = client->async_get_result(h);
  sample.reference_time = 30.; pump(180ms);
  EXPECT_NE(result.wait_for(0ms), std::future_status::ready); // Default spherical gate restored.
  sample.pose[0] = .1; pump(180ms);
  EXPECT_NE(result.wait_for(0ms), std::future_status::ready); // Default joint-speed gate restored.
  sample.speeds.values[MotionSpeeds::ArmJoint] = 0.;
  ASSERT_TRUE(wait(result)); EXPECT_TRUE(result.get().result->success);
}

TEST_F(TimedReferenceTest, TransformsWholeTimedReferenceWithOneRigidFrame) {
  tf2_ros::StaticTransformBroadcaster broadcaster(node);
  geometry_msgs::msg::TransformStamped tf;
  tf.header.frame_id = "base"; tf.child_frame_id = "timed_fixture"; tf.header.stamp = node->now();
  tf.transform.translation.x = .1; tf.transform.translation.y = .2; tf.transform.translation.z = .3;
  tf.transform.rotation.y = std::sqrt(.5); tf.transform.rotation.w = std::sqrt(.5);
  broadcaster.sendTransform(tf); pump(300ms);
  auto g = timed();
  for (auto& p : g.waypoints) {
    p.header.frame_id = "timed_fixture"; p.pose.position = geometry_msgs::msg::Point{};
    p.pose.orientation.y = -std::sqrt(.5); p.pose.orientation.w = std::sqrt(.5);
  }
  g.waypoints.back().pose.position.x = .01;
  auto h = send(g); ASSERT_TRUE(h); commit();
  const auto& path = wrapped->getTargetTrajectories();
  ASSERT_EQ(path.timeTrajectory.size(), 2u);
  EXPECT_NEAR(path.stateTrajectory.front()[2], .3, 1e-12);
  EXPECT_NEAR(path.stateTrajectory.back()[0], .1, 1e-12);
  EXPECT_NEAR(path.stateTrajectory.back()[2], .29, 1e-12);
  EXPECT_NEAR(path.stateTrajectory.back()[6], 1., 1e-12);
  EXPECT_DOUBLE_EQ(path.timeTrajectory.back(), 10.37);
}
