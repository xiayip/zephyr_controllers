#include <gtest/gtest.h>
#include <cmath>
#include <future>
#include <limits>
#include <thread>
#include <hardware_interface/loaned_command_interface.hpp>
#include <hardware_interface/loaned_state_interface.hpp>
#include "mock_hatch_controller/mock_hatch_controller.hpp"

using mock_hatch_controller::MockHatchController;
using CB = controller_interface::CallbackReturn;
using RT = controller_interface::return_type;
const std::string model = R"(<robot name="test">
<link name="base"/><link name="hatch"/><link name="cover"/>
<joint name="hatch" type="revolute"><parent link="base"/><child link="hatch"/>
<axis xyz="0 1 0"/><limit lower="0" upper="2" effort="1" velocity="0.5"/></joint>
<joint name="cover" type="revolute"><parent link="base"/><child link="cover"/>
<axis xyz="0 0 -1"/><limit lower="-1.5" upper="0" effort="1" velocity="0.3"/></joint>
<ros2_control name="CargoSystem" type="system">
<hardware><plugin>mock_components/GenericSystem</plugin></hardware>
<joint name="hatch"><command_interface name="position"/><state_interface name="position"/></joint>
<joint name="cover"><command_interface name="position"/><state_interface name="position"/></joint>
</ros2_control>
</robot>)";

class JointPositionsTest : public ::testing::Test {
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
  rclcpp::NodeOptions options(std::vector<std::string> names={"hatch", "cover"},
                            std::vector<double> closed={0.0, 0.0}) {
    rclcpp::NodeOptions opts;
    opts.parameter_overrides({rclcpp::Parameter("joints", names),
                              rclcpp::Parameter("closed_positions", closed)});
    return opts;
  }
  virtual void configure_backend(std::string &, rclcpp::NodeOptions &) {}
  void SetUp() override {
    auto xml = model;
    auto opts = options();
    configure_backend(xml, opts);
    ASSERT_EQ(controller.init("test_normalized", xml, 200, "", opts), RT::OK);
    ASSERT_EQ(controller.on_configure(rclcpp_lifecycle::State()), CB::SUCCESS);
    for (const auto & name : {"hatch", "cover"}) {
      commands.push_back(std::make_shared<hardware_interface::CommandInterface>(name, "position", "double"));
      states.push_back(std::make_shared<hardware_interface::StateInterface>(name, "position", "double"));
    }
    ASSERT_TRUE(states[0]->set_value(.2)); ASSERT_TRUE(states[1]->set_value(-.3));
    std::vector<hardware_interface::LoanedCommandInterface> c;
    c.emplace_back(commands[1], nullptr); c.emplace_back(commands[0], nullptr);
    std::vector<hardware_interface::LoanedStateInterface> s;
    s.emplace_back(states[0]); s.emplace_back(states[1]);
    controller.assign_interfaces(std::move(c), std::move(s));
    ASSERT_EQ(controller.on_activate(rclcpp_lifecycle::State()), CB::SUCCESS);
    node = std::make_shared<rclcpp::Node>("normalized_test_sender");
    publisher = node->create_publisher<std_msgs::msg::Float64MultiArray>("/test_normalized/commands", 1);
    subscriber = node->create_subscription<std_msgs::msg::Float64MultiArray>("/test_normalized/state", 1,
      [this](std_msgs::msg::Float64MultiArray::SharedPtr m) { normalized = m->data; });
    executor.add_node(node); executor.add_node(controller.get_node()->get_node_base_interface());
    for (int n=0; n<200 && publisher->get_subscription_count()==0; ++n) { spin(); }
    ASSERT_GT(publisher->get_subscription_count(), 0u);
  }
  void TearDown() override {
    controller.on_deactivate(rclcpp_lifecycle::State()); controller.release_interfaces();
    executor.remove_node(node); executor.remove_node(controller.get_node()->get_node_base_interface());
  }
  void spin() { executor.spin_some(); std::this_thread::sleep_for(std::chrono::milliseconds(2)); }
  void send(std::vector<double> data) {
    std_msgs::msg::Float64MultiArray msg; msg.data = std::move(data); publisher->publish(msg);
    for (int i=0; i<10; ++i) { spin(); }
  }
  void cycle(int count=1, double dt=.01) {
    for (int k=0; k<count; ++k) {
      ASSERT_EQ(controller.update(node->now(), rclcpp::Duration::from_seconds(dt)), RT::OK);
      for (std::size_t i=0; i<2; ++i) { ASSERT_TRUE(states[i]->set_value(*commands[i]->get_optional())); }
    }
  }
  double q(std::size_t i) { return *commands[i]->get_optional(); }
  MockHatchController controller;
  std::vector<hardware_interface::CommandInterface::SharedPtr> commands;
  std::vector<hardware_interface::StateInterface::SharedPtr> states;
  rclcpp::Node::SharedPtr node;
  rclcpp::executors::SingleThreadedExecutor executor;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr publisher;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr subscriber;
  std::vector<double> normalized;
};

TEST_F(JointPositionsTest, StartsAtFeedbackAndMapsIndependentEndpoints) {
  cycle(10); EXPECT_DOUBLE_EQ(q(0), .2); EXPECT_DOUBLE_EQ(q(1), -.3);
  send({1., .2}); cycle(500);
  EXPECT_DOUBLE_EQ(q(0), 2.); EXPECT_DOUBLE_EQ(q(1), -.3);
  send({.5, 1.}); cycle(500);
  EXPECT_DOUBLE_EQ(q(0), 1.); EXPECT_DOUBLE_EQ(q(1), -1.5);
  send({0., 0.}); cycle(510);
  EXPECT_DOUBLE_EQ(q(0), 0.); EXPECT_DOUBLE_EQ(q(1), 0.);
}
TEST_F(JointPositionsTest, RespectsEachVelocityAndBoundsLargePeriods) {
  send({1., 1.}); cycle();
  EXPECT_NEAR(q(0), .205, 1e-12); EXPECT_NEAR(q(1), -.303, 1e-12);
  cycle(1, 1000.);
  EXPECT_NEAR(q(0), .255, 1e-12); EXPECT_NEAR(q(1), -.333, 1e-12);
  cycle(1, 0.); cycle(1, -.1);
  EXPECT_NEAR(q(0), .255, 1e-12); EXPECT_NEAR(q(1), -.333, 1e-12);
}
TEST_F(JointPositionsTest, InvalidTargetsHoldBothAndCancelOldTargets) {
  for (auto values : std::vector<std::vector<double>>{{-.1,0.}, {1.1,0.}, {NAN,0.}, {0.,INFINITY}, {1.}, {}}) {
    send({1., 1.}); cycle(10);
    const auto a=q(0), b=q(1);
    send(values); cycle(100);
    EXPECT_DOUBLE_EQ(q(0), a); EXPECT_DOUBLE_EQ(q(1), b);
  }
}
TEST_F(JointPositionsTest, ReactivationDiscardsLatchedAndInactiveCommands) {
  send({1., 1.}); cycle(10);
  const auto a=q(0), b=q(1);
  ASSERT_EQ(controller.on_deactivate(rclcpp_lifecycle::State()), CB::SUCCESS);
  send({0., 0.}); cycle(10);
  ASSERT_EQ(controller.on_activate(rclcpp_lifecycle::State()), CB::SUCCESS);
  cycle(100);
  EXPECT_DOUBLE_EQ(q(0), a); EXPECT_DOUBLE_EQ(q(1), b);
  send({0.,0.}); cycle(500);
  EXPECT_DOUBLE_EQ(q(0),0.); EXPECT_DOUBLE_EQ(q(1),0.);
}
TEST_F(JointPositionsTest, PublishesNormalizedMeasuredStates) {
  send({.5, .5}); cycle(500);
  for (int i=0; i<20; ++i) { cycle(); spin(); }
  ASSERT_EQ(normalized.size(),2u);
  EXPECT_NEAR(normalized[0], .5, 1e-12); EXPECT_NEAR(normalized[1], .5, 1e-12);
}
TEST_F(JointPositionsTest, InvalidFeedbackFailsBeforeWritingCommands) {
  send({1.,1.}); cycle(); const auto a=q(0), b=q(1);
  ASSERT_TRUE(states[1]->set_value(std::numeric_limits<double>::quiet_NaN()));
  EXPECT_EQ(controller.update(node->now(), rclcpp::Duration::from_seconds(.01)), RT::ERROR);
  EXPECT_DOUBLE_EQ(q(0),a); EXPECT_DOUBLE_EQ(q(1),b);
  EXPECT_EQ(controller.on_activate(rclcpp_lifecycle::State()), CB::ERROR);
  ASSERT_TRUE(states[1]->set_value(-.3));
}
TEST_F(JointPositionsTest, RejectsInvalidConfiguration) {
  for (const auto & opts : {options({"hatch","hatch"}), options({"missing","cover"}),
                           options({"hatch","cover"},{0.}), options({"hatch","cover"},{1.,0.}),
                           options({"hatch","cover"},{NAN,0.})}) {
    MockHatchController other;
    ASSERT_EQ(other.init("bad_normalized", model, 200, "", opts), RT::OK);
    EXPECT_EQ(other.on_configure(rclcpp_lifecycle::State()), CB::ERROR);
  }
}
TEST_F(JointPositionsTest, RejectsMimicAndZeroVelocity) {
  for (const bool mimic : {false,true}) {
    std::string xml=model;
    if (mimic) {
      xml.insert(xml.find("</joint>"), "<mimic joint=\"cover\"/>");
    } else {
      const auto index=xml.find("velocity=\"0.5\"");
      xml.replace(index,std::string("velocity=\"0.5\"").size(),"velocity=\"0\"");
    }
    MockHatchController other;
    ASSERT_EQ(other.init("bad_model",xml,200,"",options()),RT::OK);
    EXPECT_EQ(other.on_configure(rclcpp_lifecycle::State()),CB::ERROR);
  }
}

TEST_F(JointPositionsTest, IsaacRequiresOptInAndDedicatedTopicsWithNoMixedHardware) {
  const auto configure = [this](std::string plugin, bool isaac, bool mixed = false) {
    std::string xml = model;
    const std::string generic = "<plugin>mock_components/GenericSystem</plugin>";
    xml.replace(xml.find(generic), generic.size(), plugin);
    if (mixed) {
      xml.insert(xml.find("</robot>"), R"(<ros2_control name="Arm" type="system">
        <hardware><plugin>shared_can_ros2/CanSystem</plugin></hardware>
        </ros2_control>)");
    }
    auto opts = options();
    opts.append_parameter_override("use_isaac_sim", isaac);
    MockHatchController other;
    EXPECT_EQ(other.init("test_backend", xml, 200, "", opts), RT::OK);
    return other.on_configure(rclcpp_lifecycle::State());
  };
  const std::string topic = "<plugin>topic_based_ros2_control/TopicBasedSystem</plugin>";
  const std::string simulated = topic + R"(
    <param name="joint_commands_topic">/z2/cargo/isaac_joint_commands</param>
    <param name="joint_states_topic">/z2/cargo/isaac_joint_states</param>)";
  EXPECT_EQ(configure(simulated, true), CB::SUCCESS);
  EXPECT_EQ(configure(simulated, false), CB::ERROR);
  EXPECT_EQ(configure(topic, true), CB::ERROR);
  EXPECT_EQ(configure(simulated, true, true), CB::ERROR);
  EXPECT_EQ(configure("<plugin>hatch_hardware/HatchStateHardware</plugin>", true), CB::ERROR);
  EXPECT_EQ(configure("<plugin>hatch_hardware/HatchStateHardware</plugin>", false), CB::ERROR);
}

TEST_F(JointPositionsTest, OnlyIsaacAcceptsItsExactRoundedEndpoints) {
  for (bool isaac : {false, true}) {
    std::string xml = model;
    const auto replace = [&xml](const std::string & from, const std::string & to) {
      xml.replace(xml.find(from), from.size(), to);
    };
    replace("upper=\"2\"", "upper=\"2.356194490192345\"");
    replace("lower=\"-1.5\"", "lower=\"-1.5707963267948966\"");
    if (isaac) {
      replace("<plugin>mock_components/GenericSystem</plugin>", R"(
        <plugin>topic_based_ros2_control/TopicBasedSystem</plugin>
        <param name="joint_commands_topic">/z2/cargo/isaac_joint_commands</param>
        <param name="joint_states_topic">/z2/cargo/isaac_joint_states</param>)");
    }
    auto opts = options();
    opts.append_parameter_override("use_isaac_sim", isaac);
    MockHatchController other;
    ASSERT_EQ(other.init("test_limits", xml, 100, "", opts), RT::OK);
    ASSERT_EQ(other.on_configure(rclcpp_lifecycle::State()), CB::SUCCESS);
    std::vector<hardware_interface::LoanedCommandInterface> c;
    std::vector<hardware_interface::LoanedStateInterface> s;
    std::vector<hardware_interface::StateInterface::SharedPtr> feedback;
    std::vector<hardware_interface::CommandInterface::SharedPtr> targets;
    for (const auto & name : {"hatch", "cover"}) {
      targets.push_back(std::make_shared<hardware_interface::CommandInterface>(name, "position", "double"));
      feedback.push_back(std::make_shared<hardware_interface::StateInterface>(name, "position", "double"));
      c.emplace_back(targets.back(), nullptr);
      s.emplace_back(feedback.back());
    }
    ASSERT_TRUE(feedback[0]->set_value(2.3562));
    ASSERT_TRUE(feedback[1]->set_value(-1.5708));
    other.assign_interfaces(std::move(c), std::move(s));
    EXPECT_EQ(other.on_activate(rclcpp_lifecycle::State()), isaac ? CB::SUCCESS : CB::ERROR);
    if (isaac) {
      EXPECT_NEAR(*targets[0]->get_optional(), 2.356194490192345, 1e-12);
      EXPECT_NEAR(*targets[1]->get_optional(), -1.5707963267948966, 1e-12);
      ASSERT_TRUE(feedback[1]->set_value(-1.5709));
      EXPECT_EQ(other.update(node->now(), rclcpp::Duration::from_seconds(.01)), RT::ERROR);
      ASSERT_TRUE(feedback[1]->set_value(-1.5708));
      other.on_deactivate(rclcpp_lifecycle::State());
    }
    other.release_interfaces();
  }
}

class IsaacMotionClockTest : public JointPositionsTest {
protected:
  using Move = zephyr_msgs::action::MoveHatch;
  using Client = rclcpp_action::Client<Move>;
  using Handle = rclcpp_action::ClientGoalHandle<Move>;

  void configure_backend(std::string & xml, rclcpp::NodeOptions & opts) override {
    const std::string original = "<plugin>mock_components/GenericSystem</plugin>";
    xml.replace(xml.find(original), original.size(), R"(
      <plugin>topic_based_ros2_control/TopicBasedSystem</plugin>
      <param name="joint_commands_topic">/z2/cargo/isaac_joint_commands</param>
      <param name="joint_states_topic">/z2/cargo/isaac_joint_states</param>)");
    opts.append_parameter_override("use_isaac_sim", true);
    opts.append_parameter_override("action_name", "/test_isaac_clock/move");
    opts.append_parameter_override("motion_timeout_sec", .8);
    opts.append_parameter_override("state_timeout_sec", .5);
  }

  void request(float target) {
    client = rclcpp_action::create_client<Move>(node, "/test_isaac_clock/move");
    for (int i=0; i<500 && !client->action_server_is_ready(); ++i) { spin(); }
    ASSERT_TRUE(client->action_server_is_ready());
    cycle();
    Move::Goal goal;
    goal.position = target;
    Client::SendGoalOptions opts;
    opts.feedback_callback = [this](Handle::SharedPtr, const std::shared_ptr<const Move::Feedback> feedback) {
      elapsed = feedback->elapsed_sec;
    };
    auto accepted = client->async_send_goal(goal, opts);
    ASSERT_EQ(executor.spin_until_future_complete(accepted, std::chrono::seconds(2)),
              rclcpp::FutureReturnCode::SUCCESS);
    handle = accepted.get();
    ASSERT_TRUE(handle);
    result = client->async_get_result(handle);
  }

  void expect_result(uint16_t code, bool stopped) {
    ASSERT_EQ(executor.spin_until_future_complete(result, std::chrono::seconds(2)),
              rclcpp::FutureReturnCode::SUCCESS);
    ASSERT_TRUE(result.get().result);
    EXPECT_EQ(result.get().result->error_code, code);
    EXPECT_EQ(result.get().result->stop_confirmed, stopped);
  }

  float elapsed{-1.0f};
  Client::SharedPtr client;
  Handle::SharedPtr handle;
  std::shared_future<Handle::WrappedResult> result;
};

TEST_F(IsaacMotionClockTest, SlowRenderingDoesNotConsumeMotionBudget) {
  ASSERT_NO_FATAL_FAILURE(request(.2f));
  // 0.1 s of simulated motion across more than 0.8 s of wall time.
  for (int i=0; i<10; ++i) {
    cycle(1, .01);
    std::this_thread::sleep_for(std::chrono::milliseconds(95));
    spin();
  }
  EXPECT_GE(elapsed, 0.0f);
  EXPECT_LE(elapsed, .11f);
  EXPECT_EQ(result.wait_for(std::chrono::milliseconds(0)), std::future_status::timeout);
  cycle(60, .01);
  expect_result(Move::Result::OK, true);
}

TEST_F(IsaacMotionClockTest, StalledDoorTimesOutOnSimulatedTravel) {
  ASSERT_NO_FATAL_FAILURE(request(.95f));
  for (int i=0; i<25; ++i) {
    // Deliver fresh samples with no travel while simulated time advances.
    ASSERT_EQ(controller.update(node->now(), rclcpp::Duration::from_seconds(.05)), RT::OK);
  }
  expect_result(Move::Result::TIMEOUT, true);
  EXPECT_DOUBLE_EQ(q(0), .2);
  EXPECT_DOUBLE_EQ(q(1), -.3);
}

TEST_F(IsaacMotionClockTest, PausedClockStillExpiresWallTimeWatchdog) {
  ASSERT_NO_FATAL_FAILURE(request(.95f));
  cycle();
  const double held = q(0);
  for (int i=0; i<16; ++i) {
    cycle(1, 0.);
    std::this_thread::sleep_for(std::chrono::milliseconds(45));
    spin();
  }
  expect_result(Move::Result::STATUS_STALE, false);
  cycle(10);
  EXPECT_DOUBLE_EQ(q(0), held);
}

TEST_F(IsaacMotionClockTest, ReconfirmsStopAfterLateServoMotionOnCancel) {
  ASSERT_NO_FATAL_FAILURE(request(.95f));
  cycle(10);
  auto cancel = client->async_cancel_goal(handle);
  ASSERT_EQ(executor.spin_until_future_complete(cancel, std::chrono::seconds(2)),
            rclcpp::FutureReturnCode::SUCCESS);
  ASSERT_FALSE(cancel.get()->goals_canceling.empty());
  cycle(20);
  // Disturb the first stop snapshot before the action monitor consumes it.
  ASSERT_TRUE(states[0]->set_value(q(0) + .001));
  cycle();
  EXPECT_EQ(executor.spin_until_future_complete(result, std::chrono::milliseconds(185)),
            rclcpp::FutureReturnCode::TIMEOUT);
  cycle(20);
  expect_result(Move::Result::CANCELED, true);
}

TEST_F(IsaacMotionClockTest, ReversingTimeHoldsFeedbackAndStopsUpdates) {
  send({1., 1.});
  cycle(5);
  ASSERT_TRUE(states[0]->set_value(.23));
  EXPECT_EQ(controller.update(node->now(), rclcpp::Duration::from_seconds(-.01)), RT::ERROR);
  EXPECT_DOUBLE_EQ(q(0), .23);
}
