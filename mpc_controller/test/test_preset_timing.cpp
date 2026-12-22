#include <gtest/gtest.h>
#include "preset_geometry.hpp"
#include "preset_timing.hpp"
#include "preset_path.hpp"
#include "preset_start.hpp"

TEST(PresetStart, RequiresContinuousDistinctFreshMeasurementsBeforePlanning) {
  zephyr::mpc::preset::PresetStartWindow window;
  zephyr::mpc::preset::PresetStart pose{0, std::vector<double>(6, 0.), Eigen::Isometry3d::Identity()};
  auto observe = [&](int ms) {
    pose.stamp_ns = ms * 1000000LL;
    return window.settled(pose);
  };
  EXPECT_FALSE(observe(0));
  EXPECT_FALSE(observe(40));
  EXPECT_FALSE(observe(80));
  EXPECT_FALSE(observe(80));
  EXPECT_FALSE(observe(170));  // A gap invalidates the old samples.
  EXPECT_FALSE(observe(210));
  EXPECT_FALSE(observe(250));
  EXPECT_TRUE(observe(290));
  EXPECT_FALSE(observe(270));
  EXPECT_FALSE(observe(310));
  EXPECT_FALSE(observe(350));
  EXPECT_TRUE(observe(390));
}

TEST(PresetStart, SlowDriftDuringHandoffMustSettleAndStayWithinDispatchMargin) {
  zephyr::mpc::preset::PresetStartWindow window;
  zephyr::mpc::preset::PresetStart pose{0, std::vector<double>(6, 0.), Eigen::Isometry3d::Identity()};
  for (int i = 0; i <= 13; ++i) {
    pose.stamp_ns = i * 10000000LL;
    pose.tcp.translation().x() = i * .0015;  // 19.5 mm in 130 ms
    EXPECT_FALSE(window.settled(pose));
  }
  for (int i = 14; i < 24; ++i) {
    pose.stamp_ns = i * 10000000LL;
    EXPECT_FALSE(window.settled(pose));
  }
  pose.stamp_ns = 250000000;
  ASSERT_TRUE(window.settled(pose));
  auto end = pose;
  end.tcp.translation().y() += .003;
  EXPECT_FALSE(pose.near(end));
  end = pose;
  end.tcp.rotate(Eigen::AngleAxisd(.013, Eigen::Vector3d::UnitZ()));
  EXPECT_FALSE(pose.near(end));
  end = pose;
  end.joints[1] += .006;
  EXPECT_FALSE(pose.near(end));
}

TEST(PresetTiming, OneJointAllowanceAppliesAcrossBothPathDirections) {
  const auto valid = [](double q, double tolerance) {
    return zephyr::mpc::preset::presetInBounds(q, 0., 3.63, tolerance);
  };
  // The recorded Sleep deviation is accepted at either end, without clipping.
  for (bool reverse : {false, true}) {
    const double start = reverse ? 3.633068 : -.003068;
    const double target = reverse ? -.003068 : 3.633068;
    auto path = zephyr::mpc::preset::presetTiming({start}, {target}, {1.}, {2.}, {10.});
    for (int i = 0; i <= 100; ++i) {
      std::array<double,1> s, ds, dds;
      path.at_time(path.get_duration()*i/100., s, ds, dds);
      const double q = (1-s[0])*start + s[0]*target;
      EXPECT_TRUE(valid(q, .01));
      if (i == 0 || i == 100) { EXPECT_FALSE(valid(q, 0.)); }
    }
  }
  EXPECT_FALSE(valid(-.0101, .01));
  EXPECT_FALSE(valid(3.6401, .01));
}

TEST(PresetTiming, SameCheckedJointPathAndBoundedDerivatives) {
  const std::vector<double> start{0,0,.05,0,0,0}, target{-1.57066221,.342849873,.328885126,-.872488178,0,0};
  const std::vector<double> v{.48,.36,.36,.6,.6,.6}, a{2.88,2.4,2.4,4.8,4.8,4.8}, j{28.8,24,24,48,48,48};
  auto path=zephyr::mpc::preset::presetTiming(start,target,v,a,j);
  EXPECT_GT(path.get_duration(),3.2); EXPECT_LT(path.get_duration(),3.7);
  std::array<double,1> s,ds,dds;
  double previous_s=0,previous_dds=0;
  for (double t=0;t<=path.get_duration();t+=.001) {
    path.at_time(t,s,ds,dds);
    EXPECT_GE(s[0],previous_s-1e-10); EXPECT_GE(s[0],-1e-10); EXPECT_LE(s[0],1.+1e-10);
    for(size_t k=0;k<start.size();++k) {
      const double delta=std::abs(target[k]-start[k]);
      EXPECT_LE(std::abs(ds[0])*delta,v[k]+1e-9);
      EXPECT_LE(std::abs(dds[0])*delta,a[k]+1e-9);
      if (t > 0) {
        EXPECT_LE(std::abs(dds[0] - previous_dds) / .001 * delta, j[k] + 1e-6);
      }
    }
    previous_s=s[0];previous_dds=dds[0];
  }
  path.at_time(path.get_duration(),s,ds,dds);
  EXPECT_NEAR(s[0],1,1e-10);EXPECT_NEAR(ds[0],0,1e-10);EXPECT_NEAR(dds[0],0,1e-10);
}
TEST(PresetTiming, ZeroTravelAndInvalidLimits) {
  EXPECT_NO_THROW(zephyr::mpc::preset::presetTiming({0},{0},{1},{1},{1}));
  EXPECT_THROW(zephyr::mpc::preset::presetTiming({0},{1},{0},{1},{1}),std::invalid_argument);
  EXPECT_THROW(zephyr::mpc::preset::presetTiming({0},{1},{1},{1},{}),std::invalid_argument);
  EXPECT_THROW(zephyr::mpc::preset::presetTiming({0},{NAN},{1},{1},{1}),std::invalid_argument);
}

namespace {
using zephyr::mpc::preset::Arm;
using zephyr::mpc::preset::planPreset;
const Arm start(6, 0.), goal{1., 0., 0., 0., 0., 0.};
const zephyr::mpc::preset::PresetLimits limits{Arm(6, .5), Arm(6, 2.), Arm(6, 12.)};

TEST(PresetPath, StraightPathPreservesEndpointAndTiming) {
  auto path = planPreset(start, goal, limits, .02, [](const Arm&) { return .03; });
  EXPECT_TRUE(path.via.empty());
  ASSERT_GT(path.points.size(), 2u);
  EXPECT_EQ(path.points.front().position, start);
  EXPECT_EQ(path.points.back().position, goal);
  auto timing = zephyr::mpc::preset::presetTiming(start, goal, limits.velocity, limits.acceleration, limits.jerk);
  EXPECT_NEAR(path.points.back().time, timing.get_duration(), 1e-9);
}

TEST(PresetPath, DetourAvoidsInteriorObstacleAndRetimesBothSegments) {
  auto clearance = [](const Arm& q) { return std::hypot(q[0] - .5, q[1]) - .04; };
  auto path = planPreset(start, goal, limits, .02, clearance);
  ASSERT_EQ(path.via.size(), 6u);
  EXPECT_LT(path.direct_block, .02);
  EXPECT_GE(path.closest, .02);
  EXPECT_EQ(path.points.front().position, start);
  EXPECT_EQ(path.points.back().position, goal);
  int via_count = 0;
  for (size_t i = 1; i < path.points.size(); ++i) {
    const auto& prev = path.points[i-1];
    const auto& next = path.points[i];
    if (next.position == path.via) ++via_count;
    EXPECT_GT(next.time, prev.time);
    EXPECT_LE(next.time - prev.time, .020001);
    for (int j = 0; j <= 10; ++j)
      EXPECT_GE(clearance(zephyr::mpc::preset::interpolateArm(prev.position, next.position, .1*j)), .02);
  }
  EXPECT_EQ(via_count, 1);
}

TEST(PresetPath, InsideBufferAllowsOnlyMonotoneExit) {
  auto increasing = [](const Arm& q) { return .012 + .035 * q[0]; };
  auto path = planPreset(start, goal, limits, .02, increasing);
  EXPECT_TRUE(path.via.empty());
  EXPECT_DOUBLE_EQ(path.closest, .012);
  auto unsafe = [](const Arm& q) { return .012 - .012 * q[0] + .05 * q[0] * q[0]; };
  EXPECT_THROW(planPreset(start, goal, limits, .02, unsafe), std::runtime_error);
}

TEST(PresetPath, NoDispatchAtStopLimitOrUnsafeGoalOrBlockedCorridor) {
  for (auto problem : {0, 1, 2, 3, 4}) {
    auto probe = [problem](const Arm& q) -> double {
      if (problem == 0 && q == start) return .010;
      if (problem == 1 && q == goal) return .019;
      if (problem == 2 && std::abs(q[0] - .45) < .03) return 0.;
      if (problem == 3 && q[0] > .4) return NAN;
      if (problem == 4 && q[0] > .4) throw std::runtime_error("stale feedback");
      return .04;
    };
    EXPECT_THROW(planPreset(start, goal, limits, .02, probe), std::runtime_error);
  }
  EXPECT_THROW(planPreset(start, goal, limits, .019, [](const Arm&) { return .03; }),
               std::runtime_error);
}
}  // namespace
