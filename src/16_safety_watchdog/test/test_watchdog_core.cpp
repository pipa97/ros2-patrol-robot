#include <gtest/gtest.h>

#include <cmath>

#include "safety_watchdog/watchdog_core.hpp"

namespace safety_watchdog
{
namespace
{

constexpr double kPi = 3.14159265358979323846;

WatchdogConfig makeDefaultConfig()
{
  WatchdogConfig cfg;
  cfg.startup_grace_sec = 3.0;
  cfg.scan_timeout_sec = 0.8;
  cfg.odom_timeout_sec = 0.5;
  cfg.tf_timeout_sec = 0.5;
  cfg.monitor_odom = true;
  cfg.monitor_tf = true;
  cfg.recovery_stable_scans = 5;
  cfg.auto_resume_on_recovery = true;
  cfg.max_resume_linear_drift_m = 0.05;
  cfg.max_resume_angular_drift_rad = 0.0524;  // ~3 deg
  return cfg;
}

TEST(WatchdogCoreTest, StartupGraceThenNormalWhenHealthy)
{
  WatchdogCore wd(makeDefaultConfig());
  wd.start(10.0);

  // Within grace period without data -> no E-stop yet
  auto d1 = wd.evaluate(11.0);
  EXPECT_EQ(d1.state, WatchdogState::kWaitingStartup);
  EXPECT_FALSE(d1.estop_active);

  // Receive all sensors within grace period -> NORMAL
  wd.onScan(11.5);
  wd.onOdom(11.5, {1.0, 2.0, 0.3, true});
  wd.onTfCheck(11.5, true, 0.05);

  auto d2 = wd.evaluate(11.6);
  EXPECT_EQ(d2.state, WatchdogState::kNormal);
  EXPECT_FALSE(d2.estop_active);
  EXPECT_EQ(d2.faults, FaultFlags::kNone);
}

TEST(WatchdogCoreTest, StartupGraceExpiresIntoFault)
{
  WatchdogCore wd(makeDefaultConfig());
  wd.start(0.0);

  auto d = wd.evaluate(3.1);
  EXPECT_EQ(d.state, WatchdogState::kFault);
  EXPECT_TRUE(d.estop_active);
  EXPECT_TRUE(d.just_entered_fault);
  EXPECT_NE(d.faults & FaultFlags::kScanTimeout, 0U);
  EXPECT_NE(d.faults & FaultFlags::kOdomTimeout, 0U);
  EXPECT_NE(d.faults & FaultFlags::kTfStale, 0U);
}

TEST(WatchdogCoreTest, ScanTimeoutTriggersEstopAndSeamlessRecoveryWhenStationary)
{
  WatchdogCore wd(makeDefaultConfig());
  wd.start(0.0);

  // Healthy operation
  wd.onScan(1.0);
  wd.onOdom(1.0, {1.0, 0.5, 0.2, true});
  wd.onTfCheck(1.0, true, 0.05);
  ASSERT_EQ(wd.evaluate(1.1).state, WatchdogState::kNormal);

  // Keep odom & TF alive, drop /scan past 0.8s timeout
  wd.onOdom(1.9, {1.0, 0.5, 0.2, true});
  wd.onTfCheck(1.9, true, 0.04);
  auto d_fault = wd.evaluate(1.9);
  EXPECT_EQ(d_fault.state, WatchdogState::kFault);
  EXPECT_TRUE(d_fault.estop_active);
  EXPECT_TRUE(d_fault.just_entered_fault);
  EXPECT_EQ(d_fault.faults, FaultFlags::kScanTimeout);

  // Lidar respawns at t=4.0s, robot stayed almost stationary (drift 0.01 m, ~0.6 deg)
  double t = 4.0;
  for (int i = 1; i <= 4; ++i) {
    wd.onScan(t);
    wd.onOdom(t, {1.01, 0.50, 0.21, true});
    wd.onTfCheck(t, true, 0.04);
    auto d_rec = wd.evaluate(t);
    EXPECT_EQ(d_rec.state, WatchdogState::kRecovering);
    EXPECT_TRUE(d_rec.estop_active);
    EXPECT_EQ(d_rec.stable_scan_count, i);
    t += 0.1;
  }

  // 5th consecutive scan completes recovery -> seamlessly returns to NORMAL
  wd.onScan(t);
  wd.onOdom(t, {1.01, 0.50, 0.21, true});
  wd.onTfCheck(t, true, 0.04);
  auto d_ok = wd.evaluate(t);
  EXPECT_EQ(d_ok.state, WatchdogState::kNormal);
  EXPECT_FALSE(d_ok.estop_active);
  EXPECT_TRUE(d_ok.just_recovered_normal);
  EXPECT_NEAR(d_ok.resume_linear_drift_m, 0.01, 1e-6);
  EXPECT_NEAR(d_ok.resume_angular_drift_rad, 0.01, 1e-6);
}

TEST(WatchdogCoreTest, ExcessiveDriftDuringOutageEntersDriftHoldUntilManualReset)
{
  WatchdogCore wd(makeDefaultConfig());
  wd.start(0.0);

  wd.onScan(1.0);
  wd.onOdom(1.0, {0.0, 0.0, 0.0, true});
  wd.onTfCheck(1.0, true, 0.05);
  ASSERT_EQ(wd.evaluate(1.1).state, WatchdogState::kNormal);

  // Scan drops at t=2.0
  wd.onOdom(2.0, {0.0, 0.0, 0.0, true});
  wd.onTfCheck(2.0, true, 0.05);
  ASSERT_EQ(wd.evaluate(2.0).state, WatchdogState::kFault);

  // Robot rolled 0.12 m (> 0.05 m limit) while lidar was offline
  double t = 4.0;
  WatchdogDecision last_d;
  for (int i = 0; i < 5; ++i) {
    wd.onScan(t);
    wd.onOdom(t, {0.12, 0.0, 0.0, true});
    wd.onTfCheck(t, true, 0.05);
    last_d = wd.evaluate(t);
    t += 0.1;
  }

  EXPECT_EQ(last_d.state, WatchdogState::kDriftHold);
  EXPECT_TRUE(last_d.estop_active);
  EXPECT_TRUE(last_d.just_entered_drift_hold);
  EXPECT_NEAR(last_d.resume_linear_drift_m, 0.12, 1e-6);

  // Manual reset succeeds once sensors are healthy
  EXPECT_TRUE(wd.manualReset(t));
  auto d_after = wd.evaluate(t);
  EXPECT_EQ(d_after.state, WatchdogState::kNormal);
  EXPECT_FALSE(d_after.estop_active);
}

TEST(WatchdogCoreTest, AngularWrapAroundNearPiDoesNotFalseTriggerDriftHold)
{
  WatchdogCore wd(makeDefaultConfig());
  wd.start(0.0);

  wd.onScan(1.0);
  wd.onOdom(1.0, {0.0, 0.0, kPi - 0.01, true});
  wd.onTfCheck(1.0, true, 0.05);
  ASSERT_EQ(wd.evaluate(1.1).state, WatchdogState::kNormal);

  // Scan drops
  wd.onOdom(2.0, {0.0, 0.0, kPi - 0.01, true});
  wd.onTfCheck(2.0, true, 0.05);
  ASSERT_EQ(wd.evaluate(2.0).state, WatchdogState::kFault);

  // Crossed +pi -> -pi by only 0.02 rad (~1.1 deg), must be considered safe
  double t = 4.0;
  WatchdogDecision last_d;
  for (int i = 0; i < 5; ++i) {
    wd.onScan(t);
    wd.onOdom(t, {0.0, 0.0, -kPi + 0.01, true});
    wd.onTfCheck(t, true, 0.05);
    last_d = wd.evaluate(t);
    t += 0.1;
  }

  EXPECT_EQ(last_d.state, WatchdogState::kNormal);
  EXPECT_FALSE(last_d.estop_active);
  EXPECT_NEAR(last_d.resume_angular_drift_rad, 0.02, 1e-6);
}

TEST(WatchdogCoreTest, FlickerDuringRecoveryResetsCountAndPreservesOriginalSnapshot)
{
  WatchdogCore wd(makeDefaultConfig());
  wd.start(0.0);

  wd.onScan(1.0);
  wd.onOdom(1.0, {0.0, 0.0, 0.0, true});
  wd.onTfCheck(1.0, true, 0.05);
  ASSERT_EQ(wd.evaluate(1.1).state, WatchdogState::kNormal);

  // Initial fault at x=0.0
  wd.onOdom(2.0, {0.0, 0.0, 0.0, true});
  wd.onTfCheck(2.0, true, 0.05);
  ASSERT_EQ(wd.evaluate(2.0).state, WatchdogState::kFault);

  // Two scans come back while robot moved to x=0.04 (not enough to finish recovery)
  wd.onScan(3.0);
  wd.onOdom(3.0, {0.04, 0.0, 0.0, true});
  wd.onTfCheck(3.0, true, 0.05);
  EXPECT_EQ(wd.evaluate(3.0).state, WatchdogState::kRecovering);

  wd.onScan(3.1);
  wd.onOdom(3.1, {0.04, 0.0, 0.0, true});
  wd.onTfCheck(3.1, true, 0.05);
  EXPECT_EQ(wd.evaluate(3.1).stable_scan_count, 2);

  // Drops again before completing recovery
  wd.onOdom(4.2, {0.08, 0.0, 0.0, true});
  wd.onTfCheck(4.2, true, 0.05);
  auto d_redrop = wd.evaluate(4.2);
  EXPECT_EQ(d_redrop.state, WatchdogState::kFault);
  EXPECT_EQ(d_redrop.stable_scan_count, 0);

  // Finally recovers at x=0.08 -> total drift from original x=0.0 is 0.08 m (> 0.05 m) -> DRIFT_HOLD
  double t = 5.0;
  WatchdogDecision last_d;
  for (int i = 0; i < 5; ++i) {
    wd.onScan(t);
    wd.onOdom(t, {0.08, 0.0, 0.0, true});
    wd.onTfCheck(t, true, 0.05);
    last_d = wd.evaluate(t);
    t += 0.1;
  }

  EXPECT_EQ(last_d.state, WatchdogState::kDriftHold);
  EXPECT_NEAR(last_d.resume_linear_drift_m, 0.08, 1e-6);
}

TEST(WatchdogCoreTest, OdomAndTfStaleTriggerFaultAndRejectManualReset)
{
  WatchdogCore wd(makeDefaultConfig());
  wd.start(0.0);

  wd.onScan(1.0);
  wd.onOdom(1.0, {0.0, 0.0, 0.0, true});
  wd.onTfCheck(1.0, true, 0.05);
  ASSERT_EQ(wd.evaluate(1.1).state, WatchdogState::kNormal);

  // TF becomes stale (age 0.7s > 0.5s) while scan & odom are fresh
  wd.onScan(1.4);
  wd.onOdom(1.4, {0.0, 0.0, 0.0, true});
  wd.onTfCheck(1.4, true, 0.7);
  auto d_tf = wd.evaluate(1.4);
  EXPECT_EQ(d_tf.state, WatchdogState::kFault);
  EXPECT_EQ(d_tf.faults, FaultFlags::kTfStale);
  EXPECT_FALSE(wd.manualReset(1.4));

  // Odom drops too
  wd.onScan(2.1);
  wd.onTfCheck(2.1, true, 0.05);
  auto d_odom = wd.evaluate(2.1);
  EXPECT_EQ(d_odom.state, WatchdogState::kFault);
  EXPECT_EQ(d_odom.faults, FaultFlags::kOdomTimeout);
  EXPECT_FALSE(wd.manualReset(2.1));
}

TEST(WatchdogCoreTest, DriftHoldLatchesThroughSensorFlickerAndRequiresManualReset)
{
  WatchdogCore wd(makeDefaultConfig());
  wd.start(0.0);

  wd.onScan(1.0);
  wd.onOdom(1.0, {0.0, 0.0, 0.0, true});
  wd.onTfCheck(1.0, true, 0.05);
  ASSERT_EQ(wd.evaluate(1.1).state, WatchdogState::kNormal);

  // Fault at x=0.0, then robot moves 0.20 m -> enters DRIFT_HOLD
  wd.onOdom(2.0, {0.0, 0.0, 0.0, true});
  wd.onTfCheck(2.0, true, 0.05);
  ASSERT_EQ(wd.evaluate(2.0).state, WatchdogState::kFault);

  double t = 3.0;
  WatchdogDecision last_d;
  for (int i = 0; i < 5; ++i) {
    wd.onScan(t);
    wd.onOdom(t, {0.20, 0.0, 0.0, true});
    wd.onTfCheck(t, true, 0.05);
    last_d = wd.evaluate(t);
    t += 0.1;
  }
  ASSERT_EQ(last_d.state, WatchdogState::kDriftHold);

  // Sensor flickers/drops again while in DRIFT_HOLD: must stay DRIFT_HOLD, not revert to FAULT
  wd.onOdom(5.0, {0.20, 0.0, 0.0, true});
  wd.onTfCheck(5.0, true, 0.05);
  auto d_flicker = wd.evaluate(5.0);
  EXPECT_EQ(d_flicker.state, WatchdogState::kDriftHold);
  EXPECT_TRUE(d_flicker.estop_active);
  EXPECT_FALSE(d_flicker.just_entered_fault);
  EXPECT_NE(d_flicker.faults, FaultFlags::kNone);

  // Even if pushed back near origin and sensors stabilize, must NOT auto-resume without manualReset
  t = 6.0;
  for (int i = 0; i < 6; ++i) {
    wd.onScan(t);
    wd.onOdom(t, {0.01, 0.0, 0.0, true});
    wd.onTfCheck(t, true, 0.05);
    auto d_stable = wd.evaluate(t);
    EXPECT_EQ(d_stable.state, WatchdogState::kDriftHold);
    EXPECT_TRUE(d_stable.estop_active);
    t += 0.1;
  }

  ASSERT_TRUE(wd.manualReset(6.6));
  auto d_reset = wd.evaluate(6.6);
  EXPECT_EQ(d_reset.state, WatchdogState::kNormal);
  EXPECT_FALSE(d_reset.estop_active);
}

}  // namespace
}  // namespace safety_watchdog
