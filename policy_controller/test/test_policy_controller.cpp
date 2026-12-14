// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <memory>
#include <thread>
#include <vector>

#include <hardware_interface/loaned_command_interface.hpp>
#include <hardware_interface/loaned_state_interface.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

#include "policy_controller/policy_controller.hpp"

namespace {
using namespace std::chrono_literals;
using Callback = controller_interface::CallbackReturn;
using Command = hardware_interface::CommandInterface;
using State = hardware_interface::StateInterface;
using Chunk = trajectory_msgs::msg::JointTrajectory;
using Trigger = std_srvs::srv::Trigger;

class PolicyPlugin : public ::testing::Test {
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override {
    rclcpp::NodeOptions opts;
    opts.use_intra_process_comms(true);
    opts.parameter_overrides({
        rclcpp::Parameter("joints", std::vector<std::string>{"joint1"}),
        rclcpp::Parameter("downstream_controller", "position_adapter"),
        rclcpp::Parameter("gripper_controller", "gripper"),
        rclcpp::Parameter("gripper_joint", "finger"),
        rclcpp::Parameter("max_velocity", std::vector<double>{4.0}),
        rclcpp::Parameter("max_acceleration", std::vector<double>{24.0}),
    });
    const std::string urdf = R"(
      <robot name="test"><link name="base"/><link name="tip"/><link name="jaw"/>
        <joint name="joint1" type="revolute">
          <parent link="base"/><child link="tip"/>
          <limit lower="-3" upper="3" velocity="4" effort="20"/>
        </joint>
        <joint name="finger" type="prismatic">
          <parent link="tip"/><child link="jaw"/>
          <limit lower="0" upper="1" velocity="1" effort="1"/>
        </joint>
      </robot>)";
    ASSERT_EQ(controller.init("test_policy", urdf, 200, "", opts),
              controller_interface::return_type::OK);
    ASSERT_EQ(controller.on_configure(rclcpp_lifecycle::State{}), Callback::SUCCESS);

    // Deliberately interleave gripper and arm handles in non-declaration order.
    std::vector<hardware_interface::LoanedCommandInterface> commands;
    for (const auto& handle : {effort, velocity, grip, arm, speed}) {
      commands.emplace_back(handle, nullptr);
    }
    ASSERT_TRUE(q->set_value(.3));
    ASSERT_TRUE(g->set_value(.2));
    ASSERT_TRUE(dg->set_value(0.0));
    ASSERT_TRUE(force->set_value(0.0));
    std::vector<hardware_interface::LoanedStateInterface> feedback;
    for (const auto& handle : {dg, g, force, q}) {
      feedback.emplace_back(handle);
    }
    controller.assign_interfaces(std::move(commands), std::move(feedback));

    sender = std::make_shared<rclcpp::Node>("policy_test_sender",
                                            rclcpp::NodeOptions().use_intra_process_comms(true));
    publisher = sender->create_publisher<Chunk>("/test_policy/action_chunk", 1);
    executor.add_node(sender);
    executor.add_node(controller.get_node()->get_node_base_interface());
    executor.spin_all(10ms);
    ASSERT_EQ(controller.on_activate(rclcpp_lifecycle::State{}), Callback::SUCCESS);
  }

  void TearDown() override {
    controller.on_deactivate(rclcpp_lifecycle::State{});
    controller.release_interfaces();
  }

  Chunk chunk(double target = .32, double finger = .6) {
    Chunk result;
    result.header.stamp = sender->now();
    result.joint_names = {"joint1", "finger"};
    for (const auto ns : {0u, 100000000u, 500000000u}) {
      auto& point = result.points.emplace_back();
      point.time_from_start.nanosec = ns;
      point.positions = {target, finger};
    }
    return result;
  }

  void send(const Chunk& msg) {
    publisher->publish(msg);
    executor.spin_all(10ms);
  }

  void tick(const rclcpp::Time& time) {
    EXPECT_EQ(controller.update(time, rclcpp::Duration::from_seconds(.005)),
              controller_interface::return_type::OK);
  }

  void expect_hold(double position, double finger) {
    EXPECT_DOUBLE_EQ(*arm->get_optional(), position);
    EXPECT_DOUBLE_EQ(*velocity->get_optional(), 0.0);
    EXPECT_DOUBLE_EQ(*grip->get_optional(), finger);
  }

  std::shared_ptr<Command> arm =
      std::make_shared<Command>("position_adapter/joint1", "position", "double");
  std::shared_ptr<Command> velocity =
      std::make_shared<Command>("position_adapter/joint1", "velocity", "double");
  std::shared_ptr<Command> grip = std::make_shared<Command>("gripper/finger", "position", "double");
  std::shared_ptr<Command> speed = std::make_shared<Command>("gripper/finger", "velocity", "double");
  std::shared_ptr<Command> effort = std::make_shared<Command>("gripper/finger", "effort", "double");
  std::shared_ptr<State> q = std::make_shared<State>("joint1", "position", "double");
  std::shared_ptr<State> g = std::make_shared<State>("finger", "position", "double");
  std::shared_ptr<State> dg = std::make_shared<State>("finger", "velocity", "double");
  std::shared_ptr<State> force = std::make_shared<State>("finger", "effort", "double");
  policy_controller::PolicyController controller;
  rclcpp::Node::SharedPtr sender;
  rclcpp::Publisher<Chunk>::SharedPtr publisher;
  rclcpp::executors::SingleThreadedExecutor executor;
};

TEST_F(PolicyPlugin, InterpolatesArmAndStepsGripperOnObservationClock) {
  expect_hold(.3, .2);
  auto msg = chunk(.32, .8);
  msg.points.front().positions = {.3, .2};
  send(msg);
  const rclcpp::Time observation(msg.header.stamp);
  double prev_q = .3, prev_v = 0;
  // First update is half way between samples. Skip elapsed time on both channels.
  for (int ms = 50; ms <= 105; ms += 5) {
    tick(observation + rclcpp::Duration::from_nanoseconds(ms * 1000000));
    const double pos = *arm->get_optional(), vel = *velocity->get_optional();
    EXPECT_GT(pos, .3);
    EXPECT_LE(std::abs(vel), 4.);
    EXPECT_LE(std::abs(vel - prev_v), 24. * .005 + 1e-12);
    EXPECT_NEAR(pos - prev_q, vel * .005, 1e-12);
    EXPECT_DOUBLE_EQ(*grip->get_optional(), ms < 100 ? .2 : .8);
    prev_q = pos;
    prev_v = vel;
  }
  EXPECT_DOUBLE_EQ(*speed->get_optional(), .5);
  EXPECT_DOUBLE_EQ(*effort->get_optional(), 1.);
}

TEST_F(PolicyPlugin, TimeoutPrecedesLatePacketAndRequiresNewActivation) {
  send(chunk());
  tick(sender->now());
  const auto held = *arm->get_optional();
  ASSERT_GT(held, .3);
  std::this_thread::sleep_for(170ms); // Exercise the independent receive watchdog.
  const auto late = chunk(.35, .9);
  send(late);
  tick(sender->now());
  expect_hold(held, .6);
  send(chunk(.31, .1));
  tick(sender->now());
  expect_hold(held, .6);

  ASSERT_EQ(controller.on_deactivate(rclcpp_lifecycle::State{}), Callback::SUCCESS);
  ASSERT_TRUE(q->set_value(.33));
  ASSERT_TRUE(g->set_value(.6));
  ASSERT_EQ(controller.on_activate(rclcpp_lifecycle::State{}), Callback::SUCCESS);
  send(late); // Still fresh by age, but belongs to the previous activation.
  tick(sender->now());
  expect_hold(.33, .6);
  send(chunk(.34, .7));
  tick(sender->now());
  EXPECT_GT(*arm->get_optional(), .33);
  EXPECT_DOUBLE_EQ(*grip->get_optional(), .7);
}

TEST_F(PolicyPlugin, OldOrRepeatedObservationCannotReplaceNewerCommand) {
  auto earlier = chunk(.28, .1);
  auto current = chunk();
  send(current);
  tick(sender->now());
  current.points = earlier.points;
  send(current);
  send(earlier);
  tick(sender->now());
  EXPECT_GT(*velocity->get_optional(), 0.);
  EXPECT_DOUBLE_EQ(*grip->get_optional(), .6);
}

TEST_F(PolicyPlugin, FreshDeliveryCannotExtendObservationLife) {
  const auto msg = chunk();
  send(msg);
  tick(rclcpp::Time(msg.header.stamp) + rclcpp::Duration::from_seconds(.26));
  expect_hold(.3, .2);
}

TEST_F(PolicyPlugin, RejectsEntireInvalidWindowEvenIfNextMessageIsValid) {
  for (int variant = 0; variant < 8; ++variant) {
    SCOPED_TRACE(variant);
    if (variant) {
      ASSERT_EQ(controller.on_deactivate(rclcpp_lifecycle::State{}), Callback::SUCCESS);
      ASSERT_EQ(controller.on_activate(rclcpp_lifecycle::State{}), Callback::SUCCESS);
    }
    auto msg = chunk();
    auto& middle = msg.points[1];
    switch (variant) {
    case 0:
      middle.positions[1] = 1.1;
      break;
    case 1:
      middle.positions[0] = NAN;
      break;
    case 2:
      middle.positions[0] = 3.1;
      break;
    case 3:
      middle.positions.pop_back();
      break;
    case 4:
      middle.time_from_start.nanosec = 0;
      break;
    case 5:
      middle.velocities = {1., 0.};
      break;
    case 6:
      msg.joint_names = {"finger", "joint1"};
      break;
    case 7:
      msg.points.resize(1);
      break;
    }
    send(msg);
    send(chunk());
    tick(sender->now());
    expect_hold(.3, .2);
  }
}

TEST_F(PolicyPlugin, RejectsDiscontinuousStartBeforeMovingGripper) {
  send(chunk(.6, 1.));
  tick(sender->now());
  expect_hold(.3, .2);
}

TEST_F(PolicyPlugin, TrackingFaultAndInvalidFeedbackLatch) {
  for (const auto& field : {q, force, dg, g}) {
    SCOPED_TRACE(field->get_name());
    const auto saved = *field->get_optional();
    ASSERT_TRUE(field->set_value(field == q ? .6 : NAN));
    send(chunk());
    tick(sender->now());
    expect_hold(.3, .2);
    ASSERT_TRUE(field->set_value(saved));
    send(chunk());
    tick(sender->now());
    expect_hold(.3, .2);
    ASSERT_EQ(controller.on_deactivate(rclcpp_lifecycle::State{}), Callback::SUCCESS);
    ASSERT_EQ(controller.on_activate(rclcpp_lifecycle::State{}), Callback::SUCCESS);
  }
}

TEST_F(PolicyPlugin, ExplicitStopRejectsQueuedAndSubsequentCommands) {
  auto stop = sender->create_client<Trigger>("/test_policy/stop");
  ASSERT_TRUE(stop->wait_for_service(2s));
  send(chunk());
  auto request = stop->async_send_request(std::make_shared<Trigger::Request>());
  ASSERT_EQ(executor.spin_until_future_complete(request, 2s), rclcpp::FutureReturnCode::SUCCESS);
  ASSERT_TRUE(request.get()->success);
  tick(sender->now());
  expect_hold(.3, .2);
  send(chunk());
  tick(sender->now());
  expect_hold(.3, .2);
}
} // namespace
