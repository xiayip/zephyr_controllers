#include <gtest/gtest.h>
#include <normalized_gripper_controller/normalized_gripper_controller.hpp>

using normalized_gripper_controller::NormalizedGripperController;
using controller_interface::CallbackReturn;
using controller_interface::return_type;

TEST(GripperChain, BoundsAndNoStaleCommandOnRelease) {
  NormalizedGripperController c;
  rclcpp::NodeOptions opts;
  opts.parameter_overrides({rclcpp::Parameter("joints",std::vector<std::string>{"grip"}),
      rclcpp::Parameter("topic_prefix","test_gripper"),
      rclcpp::Parameter("command_interfaces",std::vector<std::string>{"position"}),
      rclcpp::Parameter("state_interfaces",std::vector<std::string>{"position"})});
  ASSERT_EQ(c.init("test_gripper","",200,"",opts),return_type::OK);
  ASSERT_EQ(c.on_configure(rclcpp_lifecycle::State()),CallbackReturn::SUCCESS);
  auto refs=c.export_reference_interfaces(); ASSERT_EQ(refs.size(),3U);
  auto command=std::make_shared<hardware_interface::CommandInterface>("grip","position","double");
  auto state=std::make_shared<hardware_interface::StateInterface>("grip","position","double");
  ASSERT_TRUE(command->set_value(.2)); ASSERT_TRUE(state->set_value(.2));
  std::vector<hardware_interface::LoanedCommandInterface> commands;
  std::vector<hardware_interface::LoanedStateInterface> states;
  commands.emplace_back(command,nullptr); states.emplace_back(state);
  c.assign_interfaces(std::move(commands),std::move(states));
  ASSERT_EQ(c.on_activate(rclcpp_lifecycle::State()),CallbackReturn::SUCCESS);
  ASSERT_TRUE(c.set_chained_mode(true));
  ASSERT_TRUE(refs[0]->set_value(.7));
  ASSERT_TRUE(refs[1]->set_value(.5));
  ASSERT_TRUE(refs[2]->set_value(.4));
  const auto dt=rclcpp::Duration::from_seconds(.005);
  EXPECT_EQ(c.update(rclcpp::Time(0),dt),return_type::OK);
  EXPECT_DOUBLE_EQ(command->get_optional().value(),.7);
  for (size_t i=0;i<3;++i) {
    const auto old=refs[i]->get_optional().value();
    ASSERT_TRUE(refs[i]->set_value(-.1));
    EXPECT_EQ(c.update(rclcpp::Time(0),dt),return_type::ERROR);
    EXPECT_DOUBLE_EQ(command->get_optional().value(),.7);
    ASSERT_TRUE(refs[i]->set_value(old));
  }
  ASSERT_TRUE(c.set_chained_mode(false));
  EXPECT_EQ(c.update(rclcpp::Time(0),dt),return_type::OK);
  EXPECT_DOUBLE_EQ(command->get_optional().value(),.7); // Not pre-chain .2.
  EXPECT_EQ(c.on_deactivate(rclcpp_lifecycle::State()),CallbackReturn::SUCCESS);
}
TEST(GripperChain, UnavailableVelocityInvalidatesMeasuredPosition) {
  NormalizedGripperController c;
  rclcpp::NodeOptions opts;
  opts.parameter_overrides({rclcpp::Parameter("joints", std::vector<std::string>{"grip"}),
      rclcpp::Parameter("topic_prefix", "measured_gripper"),
      rclcpp::Parameter("command_interfaces", std::vector<std::string>{"position"}),
      rclcpp::Parameter("state_interfaces", std::vector<std::string>{"position", "velocity"})});
  ASSERT_EQ(c.init("measured_gripper", "", 200, "", opts), return_type::OK);
  ASSERT_EQ(c.on_configure(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  auto output = std::make_shared<hardware_interface::CommandInterface>("grip", "position", "double");
  auto position = std::make_shared<hardware_interface::StateInterface>("grip", "position", "double");
  auto velocity = std::make_shared<hardware_interface::StateInterface>("grip", "velocity", "double");
  ASSERT_TRUE(position->set_value(1.0));
  ASSERT_TRUE(velocity->set_value(0.0));
  std::vector<hardware_interface::LoanedCommandInterface> commands;
  std::vector<hardware_interface::LoanedStateInterface> states;
  commands.emplace_back(output, nullptr);
  states.emplace_back(position);
  states.emplace_back(velocity);
  c.assign_interfaces(std::move(commands), std::move(states));
  ASSERT_EQ(c.on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  auto observer = std::make_shared<rclcpp::Node>("gripper_state_observer");
  std::vector<double> received;
  auto sub = observer->create_subscription<sensor_msgs::msg::JointState>("measured_gripper/joint_states", 10,
      [&](sensor_msgs::msg::JointState::ConstSharedPtr msg) { received.push_back(msg->position.at(0)); });
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (sub->get_publisher_count() == 0 && std::chrono::steady_clock::now() < deadline)
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  ASSERT_GT(sub->get_publisher_count(), 0u);
  auto tick = [&] {
    EXPECT_EQ(c.update(observer->now(), rclcpp::Duration::from_seconds(.005)), return_type::OK);
    rclcpp::spin_some(observer);
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  };
  for (int i = 0; i < 25; ++i) tick();
  ASSERT_FALSE(received.empty());
  EXPECT_DOUBLE_EQ(received.back(), 1.0);
  ASSERT_TRUE(velocity->set_value(std::numeric_limits<double>::quiet_NaN()));
  for (int i = 0; i < 25; ++i) tick();
  EXPECT_TRUE(std::isnan(received.back()));
  EXPECT_DOUBLE_EQ(position->get_optional().value(), 1.0);
  ASSERT_TRUE(velocity->set_value(0.0));
  for (int i = 0; i < 25; ++i) tick();
  EXPECT_DOUBLE_EQ(received.back(), 1.0);
  EXPECT_EQ(c.on_deactivate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
}

int main(int argc,char** argv) {
  rclcpp::init(argc,argv); testing::InitGoogleTest(&argc,argv);
  const int result=RUN_ALL_TESTS(); rclcpp::shutdown(); return result;
}
