// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include <mpc_controller/control/MotionRuntime.h>
using namespace zephyr::mpc;

TEST(MotionSamples, QuietIntervalTracksEveryHoldCycleAndConfiguredSpeedLimit) {
  MotionSamples samples;
  samples.settle_limits[MotionSpeeds::ArmJoint] = .01;
  MotionSample s;
  s.valid = s.speeds.valid = true;
  s.stop_ack = 1;
  s.activation_epoch = 2;
  auto check = [&](int64_t time_ms, int64_t start_ms) {
    s.received_ns = time_ms * 1000000;
    ASSERT_TRUE(samples.tryWrite(s));
    EXPECT_EQ(samples.quietSince(), start_ms * 1000000);
  };
  check(1, 1);
  check(51, 1);
  s.speeds.values[MotionSpeeds::ArmJoint] = .02;
  check(56, 0);
  s.speeds.values[MotionSpeeds::ArmJoint] = .01;
  check(61, 61);
  s.stop_ack = 0;
  check(66, 0);
  s.stop_ack = 1;
  check(71, 71);
  s.reason = MotionStatus::SOLVER_FAILED;
  check(76, 76);
  s.reason = MotionStatus::NONE;
  check(81, 81);
  s.activation_epoch++;
  check(86, 86);
  s.stop_ack++;
  check(91, 91);
  check(192, 192);
  check(191, 191);
}

TEST(StreamOwnership, GateIsIndependentOfOutputPolicyAndLegacyIsUnchanged) {
  MotionRuntime runtime;
  EXPECT_TRUE(runtime.streamOutputAllowed());
  runtime.stream_mode = true;
  EXPECT_FALSE(runtime.streamOutputAllowed());
  runtime.stream_enabled = true;
  EXPECT_TRUE(runtime.streamOutputAllowed());
  runtime.stop_request = 1;
  EXPECT_FALSE(runtime.streamOutputAllowed());
  runtime.stop_release = 1;
  runtime.activate();
  EXPECT_FALSE(runtime.streamOutputAllowed());
}

TEST(StreamWatchdog, ReceiptPublishedAfterClockSnapshotIsFresh) {
  MotionRuntime runtime;
  runtime.activate(); runtime.stream_enabled = true;
  // Deterministic interleaving of update() taking its clock sample, then the
  // subscription committing a fresh target before update() loads received_ns.
  const int64_t control_now = 1000000000;
  runtime.stream_received_ns = control_now + 1000;
  EXPECT_FALSE(runtime.streamExpired(control_now));
}

TEST(StreamWatchdog, MissingAndActuallyExpiredInputStillStop) {
  MotionRuntime runtime;
  runtime.activate(); runtime.stream_enabled = true;
  EXPECT_TRUE(runtime.streamExpired(1000000000));
  runtime.stream_received_ns = 1000000000;
  EXPECT_FALSE(runtime.streamExpired(1050000000));
  EXPECT_FALSE(runtime.streamExpired(1100000000));
  EXPECT_TRUE(runtime.streamExpired(1100000001));
}

TEST(StreamWatchdog, ActivationCannotReuseTheOldEnabledStream) {
  MotionRuntime runtime;
  runtime.activate(); runtime.stream_received_ns = 1000000000; runtime.stream_enabled = true;
  runtime.activate();
  EXPECT_FALSE(runtime.stream_enabled.load());
  EXPECT_EQ(runtime.stream_received_ns.load(), 0);
  EXPECT_FALSE(runtime.streamExpired(2000000000));
}

TEST(StreamWatchdog, FaultDiagnosticRetainsTheGapEvenIfATargetArrivesLate) {
  MotionRuntime runtime;
  runtime.activate(); runtime.stream_enabled = true;
  runtime.stream_received_ns = 1000000000;
  ASSERT_TRUE(runtime.streamExpired(1105000000));
  runtime.stream_enabled = false;  // RT latches the fault in the same cycle.
  runtime.stream_received_ns = 1106000000;
  EXPECT_EQ(runtime.stream_expired_age_ns.load(), 105000000);
  EXPECT_FALSE(runtime.streamExpired(1110000000));
  EXPECT_EQ(runtime.stream_expired_age_ns.load(), 105000000);
  runtime.activate();
  EXPECT_EQ(runtime.stream_expired_age_ns.load(), 0);
}
