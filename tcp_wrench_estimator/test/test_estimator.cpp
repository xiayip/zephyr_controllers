#include "estimator.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>

#include "gtest/gtest.h"

namespace tcp_wrench_estimator {
namespace {

TEST(Wrench, PreservesForceAndMomentSignsWithConsistentUnits) {
  Matrix j = Matrix::Identity();
  j.topRows<3>() *= 0.15;
  Vector load;
  load << 10., -20., 5., -1., 2., -3.;
  const auto fit = solve(j, j.transpose() * load);
  const double fraction = 0.15 * 0.15 / (0.15 * 0.15 + 0.01 * 0.01);
  EXPECT_TRUE(fit.wrench.isApprox(load * fraction, 1e-12));
  EXPECT_FALSE(fit.near_singular);
}

TEST(Wrench, DampsWeakDirectionsAndRejectsNonfiniteInputs) {
  Matrix j = Matrix::Identity();
  for (const auto &[lever, lambda] :
       {std::pair{0., .03}, {.02, .03}, {.04, .02}, {.05, .01}}) {
    j(0, 0) = lever;
    const auto fit = solve(j, Vector::Unit(0));
    EXPECT_NEAR(fit.wrench[0], lever / (lever * lever + lambda * lambda),
                1e-10);
    EXPECT_EQ(fit.near_singular, lever <= .03);
  }
  j(0, 0) = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(solve(j, Vector::Zero()), std::invalid_argument);
}

TEST(Wrench, FiltersTorqueAndResetsAcrossGapsAndBaselineChanges) {
  const Geometry geometry{Matrix::Identity(), Vector::Ones()};
  const Vector measured = Vector::Ones(), ff = Vector::Zero();
  Estimator estimator;
  const auto gravity = estimator.update(1, geometry, measured, std::nullopt);
  ASSERT_TRUE(gravity);
  EXPECT_TRUE(gravity->wrench.isZero());
  const auto first = estimator.update(20'000'001, geometry, measured, ff);
  ASSERT_TRUE(first);
  EXPECT_TRUE(
      first->wrench.isApprox(solve(geometry.jacobian, measured).wrench));
  EXPECT_FALSE(estimator.update(20'000'001, geometry, measured, ff));
  EXPECT_FALSE(estimator.update(30'000'001, geometry, measured, std::nullopt));
  const auto next = estimator.update(70'000'001, geometry, Vector::Zero(), ff);
  ASSERT_TRUE(next);
  EXPECT_TRUE(next->wrench.isApprox(first->wrench * std::exp(-1.0)));
  const auto restart =
      estimator.update(180'000'001, geometry, Vector::Zero(), ff);
  ASSERT_TRUE(restart);
  EXPECT_TRUE(restart->wrench.isZero());
  const auto fallback =
      estimator.update(280'000'001, geometry, measured, std::nullopt);
  ASSERT_TRUE(fallback);
  EXPECT_TRUE(fallback->wrench.isZero());
  estimator.reset();
  EXPECT_TRUE(estimator.update(1, geometry, measured, std::nullopt));
}

// A one-kilogram payload one metre from six coincident Y axes. The TCP
// is at the payload, rotated 90 degrees around Z relative to the root.
std::string arm_urdf() {
  std::string xml = R"(<robot name="test"><link name="l0"/>)";
  for (int i = 1; i <= 6; ++i) {
    const auto id = std::to_string(i);
    xml += "<link name='l" + id + "'/><joint name='j" + id +
           "' type='revolute'><parent link='l" + std::to_string(i - 1) +
           "'/><child link='l" + id +
           "'/><axis xyz='0 1 0'/><limit lower='-3' upper='3' effort='20' "
           "velocity='1'/></joint>";
  }
  return xml + R"(
    <link name="omni_picker_tcp"><inertial><mass value="1"/>
      <inertia ixx="1" iyy="1" izz="1" ixy="0" ixz="0" iyz="0"/>
    </inertial></link>
    <link name="zephyr_arm_flange_link"/>
    <joint name="flange" type="fixed">
      <parent link="l6"/><child link="zephyr_arm_flange_link"/>
    </joint>
    <joint name="tool" type="fixed">
      <parent link="zephyr_arm_flange_link"/><child link="omni_picker_tcp"/>
      <origin xyz="1 0 0" rpy="0 0 1.5707963267948966"/>
    </joint></robot>)";
}

TEST(Wrench, AppliesCalibrationInAdapterOrderAndExpressesJacobianAtTool) {
  const std::vector<std::string> names{"j6", "j1", "j5", "j3", "j2", "j4"};
  const std::vector<double> gravity{0., 0., -10.};
  const std::vector<double> scale{2., 1., 1., 1., 1., 1.};
  const std::vector<double> bias{.5, 0., 0., 0., 0., 0.};
  ArmModel model(arm_urdf(), names, gravity, scale, bias);
  const auto pose = model.evaluate(Vector::Zero());
  Vector column;
  column << 0., 0., -1., 1., 0., 0.;
  for (int i = 0; i < 6; ++i) {
    EXPECT_TRUE(pose.jacobian.col(i).isApprox(column, 1e-12));
    EXPECT_NEAR(pose.gravity[i], i == 0 ? -19.5 : -10., 1e-12);
  }
  EXPECT_THROW(ArmModel(arm_urdf(), names, gravity, {}, bias),
               std::invalid_argument);
  auto branch = arm_urdf();
  branch.insert(branch.find("</robot>"), R"(
    <link name="other"/><joint name="sibling" type="prismatic">
    <parent link="l0"/><child link="other"/><axis xyz="1 0 0"/>
    <limit lower="0" upper="1" effort="1" velocity="1"/></joint>)");
  auto outside = names;
  outside[0] = "sibling";
  EXPECT_THROW(ArmModel(branch, outside, gravity, scale, bias),
               std::invalid_argument);

  auto duplicate = names;
  duplicate[1] = duplicate[0];
  EXPECT_THROW(ArmModel(arm_urdf(), duplicate, gravity, scale, bias),
               std::invalid_argument);
}

} // namespace
} // namespace tcp_wrench_estimator
