#include "cartesian_reference/RelativeEstimator.h"
#include <gtest/gtest.h>
#include <random>
using namespace zephyr::reference;

static Covariance noise(double p = .001, double r = .01) {
  Covariance result = Covariance::Zero();
  result.diagonal() << p*p, p*p, p*p, r*r, r*r, r*r;
  return result;
}
TEST(RelativeEstimator, PredictionAccountsForMovingAndRotatingCamera) {
  RelativeEstimator filter;
  Pose old_tcp({.2, .1, .4}, Eigen::Quaterniond::Identity());
  Pose goal({.25, .15, .3}, Eigen::Quaterniond::Identity());
  ASSERT_TRUE(filter.update(compose(inverse(old_tcp), goal), noise(), old_tcp, 1.));
  Pose next({.21, .12, .39}, Eigen::Quaterniond(Eigen::AngleAxisd(.1, Vec3::UnitY())));
  auto prediction = filter.predict(next, 1.05);
  ASSERT_TRUE(prediction);
  EXPECT_LT(compose(next, prediction->pose).error(goal).norm(), 1e-10);
  EXPECT_GT(prediction->covariance.trace(), noise().trace());
}
TEST(RelativeEstimator, WeightedUpdateReducesNoiseWithoutIgnoringMotion) {
  RelativeEstimator filter;
  std::mt19937 generator(21);
  std::normal_distribution<double> normal(0, .001);
  Pose goal({.31, .02, .25}, Eigen::Quaterniond::Identity());
  double raw = 0, filtered = 0;
  for (int i = 0; i < 200; ++i) {
    Pose tcp({.3, .0, .4 - .0005 * i}, Eigen::Quaterniond::Identity());
    Pose z = compose(inverse(tcp), goal);
    Vec3 disturbance(normal(generator), normal(generator), normal(generator));
    z.p += disturbance;
    ASSERT_TRUE(filter.update(z, noise(), tcp, 1. + .02 * i));
    auto estimate = filter.predict(tcp, 1. + .02 * i);
    ASSERT_TRUE(estimate);
    if (i > 20) {
      raw += disturbance.squaredNorm();
      filtered += compose(tcp, estimate->pose).error(goal).head<3>().squaredNorm();
    }
  }
  EXPECT_LT(filtered, raw * .65);
}
TEST(RelativeEstimator, OutliersAndInvalidDataNeverRefreshPredictionAge) {
  RelativeEstimator filter;
  Pose tcp, goal({0., 0., .1}, Eigen::Quaterniond::Identity());
  ASSERT_TRUE(filter.update(goal, noise(), tcp, 1.));
  EXPECT_FALSE(filter.update(goal.offset({.009, 0, 0}), noise(), tcp, 1.01));
  EXPECT_EQ(filter.status, "innovation_rejected");
  EXPECT_FALSE(filter.update(goal, noise(), tcp, 1.005));
  EXPECT_FALSE(filter.update(goal, -noise(), tcp, 1.02));
  EXPECT_FALSE(filter.update(goal, noise(.1), tcp, 1.03));
  EXPECT_FALSE(filter.predict(tcp, 1.151));
  EXPECT_TRUE(filter.update(goal, noise(), tcp, 1.16));
  EXPECT_FALSE(filter.update(goal, noise(), tcp, 1.67));
  filter.reset();
  EXPECT_TRUE(filter.update(goal, noise(), tcp, 1.68));
}
TEST(RelativeEstimator, AntipodalQuaternionIsNotAPoseJump) {
  RelativeEstimator filter;
  Pose goal, tcp;
  ASSERT_TRUE(filter.update(goal, noise(), tcp, 1.));
  goal.q.coeffs() *= -1.;
  ASSERT_TRUE(filter.update(goal, noise(), tcp, 1.02));
  EXPECT_NEAR(filter.innovation_squared, 0., 1e-12);
}
TEST(RelativeEstimator, NoiseFloorDoesNotCollapseAfterRepeatedImages) {
  RelativeEstimator filter;
  for (int i = 0; i < 500; ++i)
    ASSERT_TRUE(filter.update(Pose(), noise(.0001, .001), Pose(), 1. + i * .01));
  auto estimate = filter.predict(Pose(), 5.99);
  ASSERT_TRUE(estimate);
  EXPECT_GE(estimate->covariance(0, 0), .0005 * .0005);
  EXPECT_GE(estimate->covariance(3, 3), .005 * .005);
}
TEST(RelativeEstimator, LockedOrientationKeepsGoodPositionAcrossRotationalBranchJump) {
  RelativeEstimator filter;
  Pose tcp, goal({0, 0, .1}, Eigen::Quaterniond::Identity());
  ASSERT_TRUE(filter.update(goal, noise(), tcp, 1.));
  filter.lock_orientation(goal.q);
  Pose jumped = goal;
  jumped.q = Eigen::Quaterniond(Eigen::AngleAxisd(.24, Vec3::UnitX()));
  jumped.p.x() += .0005;
  ASSERT_TRUE(filter.update(jumped, noise(), tcp, 1.03));
  EXPECT_EQ(filter.status, "position_accepted_orientation_locked");
  auto estimate = filter.predict(tcp, 1.04);
  ASSERT_TRUE(estimate);
  EXPECT_GT(estimate->pose.p.x(), 0.);
  EXPECT_LT(estimate->pose.q.angularDistance(goal.q), 1e-12);
  EXPECT_FALSE(filter.update(jumped.offset({.02, 0, 0}), noise(), tcp, 1.05));
  EXPECT_EQ(filter.status, "position_innovation_rejected");
  EXPECT_FALSE(filter.predict(tcp, 1.181));
  filter.reset();
  EXPECT_FALSE(filter.position_only());
  EXPECT_THROW(filter.lock_orientation(goal.q), std::logic_error);
}

TEST(RelativeEstimator, LockedOffsetDoesNotTurnRotationNoiseIntoTargetTranslation) {
  EstimatorSettings settings; settings.observation_target_offset = {0, 0, .015};
  RelativeEstimator filter(settings);
  Pose tcp, goal({0, 0, .1}, Eigen::Quaterniond::Identity());
  ASSERT_TRUE(filter.update(goal, noise(), tcp, 1.));
  filter.lock_orientation(goal.q);
  Pose moved_tcp({.003, -.001, 0}, Eigen::Quaterniond(Eigen::AngleAxisd(.08, Vec3::UnitY())));
  Pose observed = goal;
  observed.q = Eigen::Quaterniond(Eigen::AngleAxisd(.24, Vec3::UnitX()));
  observed.p += (observed.q * settings.observation_target_offset - settings.observation_target_offset);
  ASSERT_TRUE(filter.update(compose(inverse(moved_tcp), observed), noise(), moved_tcp, 1.03));
  auto estimate = filter.predict(moved_tcp, 1.04);
  ASSERT_TRUE(estimate);
  EXPECT_LT(compose(moved_tcp, estimate->pose).error(goal).norm(), 1e-10);
}

TEST(RelativeEstimator, OffsetCovarianceUsesTranslationRotationCrossTerms) {
  const Vec3 offset(0, 0, .015);
  Pose observed({0, 0, .1}, Eigen::Quaterniond(Eigen::AngleAxisd(.2, Vec3::UnitX())));
  Covariance p = noise();
  p(0, 4) = p(4, 0) = 2e-6;
  const auto adjusted = with_locked_orientation(observed, p, Eigen::Quaterniond::Identity(), offset);
  Eigen::Matrix<double, 3, 6> jacobian;
  for (int i = 0; i < 6; ++i) {
    Pose a = observed, b = observed;
    const double h = 1e-6;
    if (i < 3) { a.p[i] += h; b.p[i] -= h; }
    else {
      a.q = Eigen::Quaterniond(Eigen::AngleAxisd(h, Vec3::Unit(i-3))) * a.q;
      b.q = Eigen::Quaterniond(Eigen::AngleAxisd(-h, Vec3::Unit(i-3))) * b.q;
    }
    jacobian.col(i) = ((a.p - a.q * offset) - (b.p - b.q * offset)) / (2*h);
  }
  EXPECT_LT((adjusted.covariance.topLeftCorner<3, 3>() - jacobian*p*jacobian.transpose()).norm(), 1e-12);
}

TEST(RelativeEstimator, PredictionExpiresOnTimeMotionOrUncertainty) {
  EstimatorSettings s;
  s.max_prediction_age = .25;
  s.max_prediction_translation = .01;
  s.max_prediction_rotation = .1;
  RelativeEstimator filter(s);
  ASSERT_TRUE(filter.update(Pose(), noise(), Pose(), 1.));
  ASSERT_TRUE(filter.predict(Pose().offset({.005, 0, 0}), 1.2));
  EXPECT_FALSE(filter.predict(Pose(), 1.251));
  EXPECT_FALSE(filter.predict(Pose().offset({.011, 0, 0}), 1.1));
  EXPECT_FALSE(filter.predict(Pose(Vec3::Zero(), Eigen::Quaterniond(Eigen::AngleAxisd(.11, Vec3::UnitX()))), 1.1));
  s.translation_noise = .1;
  RelativeEstimator uncertain(s);
  ASSERT_TRUE(uncertain.update(Pose(), noise(), Pose(), 1.));
  EXPECT_FALSE(uncertain.predict(Pose(), 1.1));
}
