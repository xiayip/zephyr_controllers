// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include <mpc_controller/control/MotionRuntime.h>
using namespace zephyr::mpc;

TEST(TeleopWatchdog, ReceiptPublishedAfterClockSnapshotIsFresh) {
  MotionRuntime runtime;
  runtime.activate(); runtime.teleop_enabled = true;
  // Deterministic interleaving of update() taking its clock sample, then the
  // subscription committing a fresh target before update() loads received_ns.
  const int64_t control_now = 1000000000;
  runtime.teleop_received_ns = control_now + 1000;
  EXPECT_FALSE(runtime.teleopExpired(control_now));
}

TEST(TeleopWatchdog, MissingAndActuallyExpiredInputStillStop) {
  MotionRuntime runtime;
  runtime.activate(); runtime.teleop_enabled = true;
  EXPECT_TRUE(runtime.teleopExpired(1000000000));
  runtime.teleop_received_ns = 1000000000;
  EXPECT_FALSE(runtime.teleopExpired(1050000000));
  EXPECT_FALSE(runtime.teleopExpired(1100000000));
  EXPECT_TRUE(runtime.teleopExpired(1100000001));
}

TEST(TeleopWatchdog, ActivationCannotReuseTheOldEnabledStream) {
  MotionRuntime runtime;
  runtime.activate(); runtime.teleop_received_ns = 1000000000; runtime.teleop_enabled = true;
  runtime.activate();
  EXPECT_FALSE(runtime.teleop_enabled.load());
  EXPECT_EQ(runtime.teleop_received_ns.load(), 0);
  EXPECT_FALSE(runtime.teleopExpired(2000000000));
}
