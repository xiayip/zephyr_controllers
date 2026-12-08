// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include <mpc_controller/control/ControllerConfiguration.h>
#include <limits>

using namespace zephyr::mpc;
namespace {
class ConfigurationTest : public testing::Test {
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
  auto node(std::vector<rclcpp::Parameter> overrides = {}, bool predeclare = false) {
    return std::make_shared<rclcpp_lifecycle::LifecycleNode>("configuration_test",
        rclcpp::NodeOptions().use_global_arguments(false).parameter_overrides(overrides)
            .automatically_declare_parameters_from_overrides(predeclare));
  }
};
}
TEST_F(ConfigurationTest, DefaultsPreserveStandardInputsOutputAndProfiles) {
  ControllerConfiguration config(node());
  EXPECT_FALSE(config.streaming());
  EXPECT_FALSE(config.boundedPosition());
  EXPECT_TRUE(config.allow_profile_updates);
  EXPECT_DOUBLE_EQ(config.position_limit_tolerance,0.);
  EXPECT_NO_THROW(config.validateModel(true, true, 10, 6));
}
TEST_F(ConfigurationTest, InputAndOutputPoliciesAreIndependent) {
  for (const auto* input : {"standard", "pose_stream"}) {
    for (const auto* output : {"direct", "bounded_position"}) {
      ControllerConfiguration config(node({
          {"reference_input.mode", input}, {"output_policy.mode", output},
          {"output_policy.max_velocity", std::vector<double>{1, 2}},
          {"output_policy.max_acceleration", std::vector<double>{3, 4}}}));
      EXPECT_EQ(config.streaming(), std::string(input) == "pose_stream");
      EXPECT_EQ(config.boundedPosition(), std::string(output) == "bounded_position");
      EXPECT_NO_THROW(config.validateModel(false, false, 2, 2));
      if (config.boundedPosition()) {
        EXPECT_THROW(config.validateModel(true, false, 5, 2), std::invalid_argument);
        EXPECT_THROW(config.validateModel(false, true, 3, 2), std::invalid_argument);
        EXPECT_THROW(config.validateModel(false, false, 6, 6), std::invalid_argument);
      }
    }
  }
}
TEST_F(ConfigurationTest, InvalidAndObsoleteOverridesFailInsteadOfSelectingDefaults) {
  for (const auto& overrides : std::vector<std::vector<rclcpp::Parameter>>{
       {{"reference_input.mode", "typo"}}, {{"output_policy.mode", "typo"}},
       {{"teleop.enabled", true}}, {{"teleop.command_timeout", 0.1}},
       {{"stream.command_timeout", 0.0}}, {{"stream.command_timeout", 1e100}},
       {{"stream.command_timeout", std::numeric_limits<double>::quiet_NaN()}},
       {{"stream.target_topic", ""}}, {{"output_policy.mode", "bounded_position"}},
       {{"output_policy.reference_response_time", -0.1}},
       {{"output_policy.position_limit_tolerance", -0.001}},
       {{"output_policy.position_limit_tolerance", std::numeric_limits<double>::quiet_NaN()}}}) {
    EXPECT_THROW({ ControllerConfiguration config(node(overrides)); }, std::invalid_argument);
  }
}
TEST_F(ConfigurationTest, AllPolicyParametersAreFrozenIncludingPredeclaredOverrides) {
  for (bool predeclare : {false, true}) {
    auto n = node({{"reference_input.mode", "pose_stream"}}, predeclare);
    ControllerConfiguration config(n);
    for (const auto& change : std::vector<rclcpp::Parameter>{
         {"reference_input.mode", "standard"}, {"output_policy.mode", "bounded_position"},
         {"stream.command_timeout", 0.5}, {"stream.target_topic", "/other"},
         {"output_policy.position_limit_tolerance", .003},
         {"motion_profile.allow_updates", false}})
      EXPECT_FALSE(n->set_parameter(change).successful) << change.get_name();
    EXPECT_TRUE(n->set_parameter({"reference_input.mode", "pose_stream"}).successful);
    EXPECT_EQ(n->get_parameter("reference_input.mode").as_string(), "pose_stream");
  }
}
