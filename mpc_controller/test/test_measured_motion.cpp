// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include <mpc_controller/control/MeasuredMotion.h>
#include <limits>

using namespace zephyr::mpc;
namespace {
const std::array<double, 7> hold{0, 0, 0, 0, 0, 0, 1};
}
TEST(MeasuredMotion, RequiresAFullFreshWindowAndResetDiscardsOldQuietState) {
  MeasuredMotion m; m.configure(6, false);
  Eigen::VectorXd q = Eigen::VectorXd::Zero(6);
  m.update(1, q, hold); EXPECT_FALSE(m.speeds().valid);
  m.update(1.03, q, hold); EXPECT_FALSE(m.speeds().valid);
  m.update(1.06, q, hold); ASSERT_TRUE(m.speeds().valid);
  for (double v : m.speeds().values) EXPECT_DOUBLE_EQ(v, 0);
  m.reset(); EXPECT_FALSE(m.speeds().valid);
  m.update(2, q, hold); EXPECT_FALSE(m.speeds().valid);
}
TEST(MeasuredMotion, CapturesTcpAndJointMotionWithoutCommandInputs) {
  MeasuredMotion m; m.configure(6, false);
  Eigen::VectorXd q = Eigen::VectorXd::Zero(6);
  m.update(1, q, hold);
  auto p = hold; p[0] = 0.006; p[5] = std::sin(0.03); p[6] = std::cos(0.03);
  q[2] = 0.012;
  m.update(1.06, q, p); ASSERT_TRUE(m.speeds().valid);
  EXPECT_GT(m.speeds().values[MotionSpeeds::TcpLinear], 0.05);
  EXPECT_GT(m.speeds().values[MotionSpeeds::TcpAngular], 0.5);
  EXPECT_GT(m.speeds().values[MotionSpeeds::ArmJoint], 0.1);
}
TEST(MeasuredMotion, OppositeMotionWithinWindowDoesNotCancelAndDetectsNullspaceMotion) {
  MeasuredMotion m; m.configure(6, false);
  Eigen::VectorXd q = Eigen::VectorXd::Zero(6);
  m.update(1, q, hold);
  q[0] = 0.03; m.update(1.03, q, hold);
  q[0] = 0; m.update(1.06, q, hold);
  ASSERT_TRUE(m.speeds().valid);
  EXPECT_DOUBLE_EQ(m.speeds().values[MotionSpeeds::TcpLinear], 0);
  EXPECT_GT(m.speeds().values[MotionSpeeds::ArmJoint], 0.3);
}
TEST(MeasuredMotion, MobileTranslationAndYawWrapAreIndependentOfQuietTcp) {
  MeasuredMotion m; m.configure(6, true);
  Eigen::VectorXd q = Eigen::VectorXd::Zero(9); q[2] = M_PI - 0.01;
  m.update(1, q, hold);
  q[0] = 0.0036; q[1] = 0.0048; q[2] = -M_PI + 0.01;
  m.update(1.06, q, hold); ASSERT_TRUE(m.speeds().valid);
  EXPECT_GT(m.speeds().values[MotionSpeeds::BaseLinear], 0.05);
  EXPECT_LT(m.speeds().values[MotionSpeeds::BaseAngular], 0.34);
  EXPECT_GT(m.speeds().values[MotionSpeeds::BaseAngular], 0.2);
  EXPECT_DOUBLE_EQ(m.speeds().values[MotionSpeeds::ArmJoint], 0);
}
TEST(MeasuredMotion, InvalidInputsRepeatedClockAndFeedbackGapInvalidateSpeed) {
  MeasuredMotion m; m.configure(6, false);
  Eigen::VectorXd q = Eigen::VectorXd::Zero(6);
  m.update(1, q, hold); m.update(1.06, q, hold); ASSERT_TRUE(m.speeds().valid);
  m.update(1.06, q, hold); EXPECT_FALSE(m.speeds().valid);
  m.update(1.12, q, hold); ASSERT_TRUE(m.speeds().valid);
  m.update(1.30, q, hold); EXPECT_FALSE(m.speeds().valid);
  m.update(1.36, q, hold); ASSERT_TRUE(m.speeds().valid);
  auto p = hold; p[0] = std::numeric_limits<double>::quiet_NaN();
  m.update(1.37, q, p); EXPECT_FALSE(m.speeds().valid);
  m.update(1.38, q, hold); EXPECT_FALSE(m.speeds().valid);
  m.update(1.44, q, hold); ASSERT_TRUE(m.speeds().valid);
  m.update(1.45, Eigen::VectorXd::Zero(3), hold); EXPECT_FALSE(m.speeds().valid);
}
TEST(MeasuredMotion, QuaternionSignDoesNotInventAngularSpeed) {
  MeasuredMotion m; m.configure(6, false);
  Eigen::VectorXd q = Eigen::VectorXd::Zero(6);
  m.update(1, q, hold);
  auto p = hold; p[6] = -1;
  m.update(1.06, q, p); ASSERT_TRUE(m.speeds().valid);
  EXPECT_DOUBLE_EQ(m.speeds().values[MotionSpeeds::TcpAngular], 0);
}

TEST(MeasuredMotion, EncoderCountJitterDoesNotGrowWithControlFrequency) {
  for (const double dt : {0.001, 0.005, 0.01}) {
    MeasuredMotion m; m.configure(6, true, true);
    Eigen::VectorXd state = Eigen::VectorXd::Zero(10);
    state[3] = 1.6;  // Startup must not invent a move from zero.
    m.update(0, state, hold);
    for (int i = 1; i * dt <= 1.; ++i) {
      const double jitter = i % 2 ? 0.0003835 : 0.;
      for (int j = 3; j < 9; ++j) state[j] = (j == 3 ? 1.6 : 0.) + jitter;
      auto p = hold; p[0] = jitter * 0.4;
      p[5] = std::sin(jitter); p[6] = std::cos(jitter);
      state[9] = i % 2 ? 1. / 255. : 0.;
      m.update(i * dt, state, p);
      if (i * dt > 0.3) {
        ASSERT_TRUE(m.speeds().valid);
        EXPECT_LT(m.speeds().values[MotionSpeeds::TcpLinear], .005);
        EXPECT_LT(m.speeds().values[MotionSpeeds::TcpAngular], .03);
        EXPECT_LT(m.speeds().values[MotionSpeeds::ArmJoint], .03);
        // Gripper quantization is coarser; this test does not relax its gate.
        EXPECT_TRUE(std::isfinite(m.gripperSpeed()));
      }
    }
  }
}

TEST(MeasuredMotion, SustainedMotionRemainsVisibleInEveryChannel) {
  MeasuredMotion m; m.configure(6, true, true);
  Eigen::VectorXd state = Eigen::VectorXd::Zero(10);
  for (int i = 0; i <= 400; ++i) {
    const double t = .005 * i;
    state[0] = .1*t; state[2] = .2*t; state[4] = .3*t; state[9] = .1*t;
    auto p = hold; p[0] = .2*t; p[5] = std::sin(.2*t); p[6] = std::cos(.2*t);
    m.update(t, state, p);
  }
  ASSERT_TRUE(m.speeds().valid);
  const std::array<double, 5> expected{.2, .4, .3, .1, .2};
  for (size_t i = 0; i < expected.size(); ++i) EXPECT_NEAR(m.speeds().values[i], expected[i], 1e-5);
  EXPECT_NEAR(m.gripperSpeed(), .1, 1e-5);
}

TEST(MeasuredMotion, PersistentOscillationAndGripperMotionCannotLookSettled) {
  MeasuredMotion m; m.configure(6, false, true);
  Eigen::VectorXd state = Eigen::VectorXd::Zero(7);
  for (int i = 0; i <= 400; ++i) {
    const double t = .005*i, displacement = .01*std::sin(2*M_PI*8*t);
    state[0] = displacement; state[6] = .5+displacement;
    auto p = hold; p[0] = displacement;
    p[5] = std::sin(displacement/2); p[6] = std::cos(displacement/2);
    m.update(t, state, p);
    if (t > .3) {
      EXPECT_GT(m.speeds().values[MotionSpeeds::TcpLinear], .03);
      EXPECT_GT(m.speeds().values[MotionSpeeds::TcpAngular], .03);
      EXPECT_GT(m.speeds().values[MotionSpeeds::ArmJoint], .03);
      EXPECT_GT(m.gripperSpeed(), .02);
    }
  }
}

TEST(MeasuredMotion, ResetSeedsNewFeedbackAndStoppedMotionDecaysToRest) {
  MeasuredMotion m; m.configure(6, false, true);
  Eigen::VectorXd state = Eigen::VectorXd::Zero(7);
  for (int i = 0; i < 50; ++i) { state[0] = i*.001; m.update(i*.005, state, hold); }
  EXPECT_GT(m.speeds().values[MotionSpeeds::ArmJoint], .03);
  for (int i = 50; i <= 200; ++i) m.update(i*.005, state, hold);
  EXPECT_LT(m.speeds().values[MotionSpeeds::ArmJoint], .001);
  m.reset(); state.setConstant(1.5);
  m.update(2, state, hold); EXPECT_FALSE(m.speeds().valid);
  m.update(2.06, state, hold); ASSERT_TRUE(m.speeds().valid);
  for (double v : m.speeds().values) EXPECT_DOUBLE_EQ(v, 0);
  EXPECT_DOUBLE_EQ(m.gripperSpeed(), 0);
}
