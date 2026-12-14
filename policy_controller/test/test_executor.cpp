// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include "policy_controller/executor.hpp"

namespace policy_controller {
namespace {
constexpr int64_t ms = 1000000;
class PolicyExecution : public ::testing::Test {
protected:
  Config config;
  Executor runner;
  Chunk chunk{10 * ms, 90 * ms, {{0, {.1, .2}}, {100 * ms, {.15, .8}}, {500 * ms, {.2, 1.}}}};
  void SetUp() override {
    config.lower = {-1.};
    config.upper = {1.};
    config.max_velocity = {1.};
    config.max_acceleration = {4.};
    runner.configure(config);
    ASSERT_TRUE(runner.activate(ms, ms, {.1}, .2));
  }
  void tick(int ros, int steady) { runner.update(ros * ms, steady * ms, .005, {.1}, .2, &chunk); }
};

TEST_F(PolicyExecution, ObservationClockSamplesPastLatencyAndHoldsGripperEvents) {
  tick(90, 90);
  EXPECT_NEAR(runner.target()[0], .14, 1e-9);
  EXPECT_DOUBLE_EQ(runner.gripper(), .2);
  tick(110, 110);
  EXPECT_NEAR(runner.target()[0], .15, 1e-9);
  EXPECT_DOUBLE_EQ(runner.gripper(), .8);
  EXPECT_FALSE(runner.faulted());
}

TEST_F(PolicyExecution, StopOnHorizonExhaustionBeforeReceiptTimeout) {
  chunk.points.pop_back();
  tick(110, 110);
  ASSERT_FALSE(runner.faulted());
  tick(111, 111);
  ASSERT_TRUE(runner.faulted());
  EXPECT_STREQ(runner.reason(), "action window exhausted");
  EXPECT_DOUBLE_EQ(runner.velocity()[0], 0.);
}

TEST_F(PolicyExecution, PausedRosTimeCannotExtendReceiptTimeout) {
  tick(90, 90);
  tick(90, 241);
  EXPECT_TRUE(runner.faulted());
  EXPECT_STREQ(runner.reason(), "command timeout");
}

TEST_F(PolicyExecution, TimeoutCannotBeHiddenByAReplacement) {
  tick(90, 90);
  chunk.stamp_ns = 180 * ms;
  chunk.received_ns = 245 * ms;
  tick(245, 245);
  EXPECT_TRUE(runner.faulted());
  EXPECT_STREQ(runner.reason(), "command timeout");
}

TEST_F(PolicyExecution, BackwardTimeDoesNotReplayEarlierGripperTargets) {
  tick(110, 110);
  tick(109, 115);
  EXPECT_TRUE(runner.faulted());
  EXPECT_DOUBLE_EQ(runner.gripper(), .8);
}

TEST_F(PolicyExecution, DuplicateCannotMutateVerifiedWindowOrRenewIt) {
  tick(90, 90);
  chunk.received_ns = 110 * ms;
  chunk.points.clear();
  tick(110, 110);
  EXPECT_FALSE(runner.faulted());
  EXPECT_DOUBLE_EQ(runner.gripper(), .8);
  tick(245, 245);
  EXPECT_STREQ(runner.reason(), "command timeout");
}

TEST_F(PolicyExecution, FutureStampAndLongPeriodRejectBeforeWriting) {
  tick(9, 90);
  EXPECT_TRUE(runner.faulted());
  EXPECT_DOUBLE_EQ(runner.position()[0], .1);
  ASSERT_TRUE(runner.activate(ms, ms, {.1}, .2));
  runner.update(110 * ms, 110 * ms, .051, {.1}, .2, &chunk);
  EXPECT_TRUE(runner.faulted());
  EXPECT_DOUBLE_EQ(runner.gripper(), .2);
}

TEST_F(PolicyExecution, StartupTimeoutRequiresReactivation) {
  runner.update(2002 * ms, 2002 * ms, .005, {.1}, .2, nullptr);
  EXPECT_STREQ(runner.reason(), "startup timeout");
  EXPECT_TRUE(runner.faulted());
  EXPECT_FALSE(runner.activate(ms, ms, {1.01}, .2));
  EXPECT_FALSE(runner.activate(ms, ms, {.1}, NAN));
}

TEST_F(PolicyExecution, ValidatesEntirePredictionIncludingUnexecutedTail) {
  EXPECT_EQ(runner.validate(chunk), nullptr);
  auto& last = chunk.points.back();
  last.positions[0] = .5;
  EXPECT_NE(runner.validate(chunk), nullptr);
  last.positions[0] = .2;
  last.offset_ns = Executor::max_horizon_ns + 1;
  EXPECT_NE(runner.validate(chunk), nullptr);
  last.offset_ns = 500 * ms;
  chunk.points[0].offset_ns = ms;
  EXPECT_NE(runner.validate(chunk), nullptr);
  chunk.points.resize(Executor::max_points + 1);
  EXPECT_NE(runner.validate(chunk), nullptr);
}

TEST_F(PolicyExecution, RejectsInvalidGuardsAndLimits) {
  config.max_update_period = .051;
  EXPECT_THROW(runner.configure(config), std::invalid_argument);
  config.max_update_period = .05;
  config.max_observation_age = NAN;
  EXPECT_THROW(runner.configure(config), std::invalid_argument);
  config.max_observation_age = .25;
  config.max_velocity.clear();
  EXPECT_THROW(runner.configure(config), std::invalid_argument);
}
} // namespace
} // namespace policy_controller
