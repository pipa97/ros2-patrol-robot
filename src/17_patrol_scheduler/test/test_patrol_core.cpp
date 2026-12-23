#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "patrol_scheduler/patrol_core.hpp"

namespace patrol_scheduler
{
namespace
{

std::vector<Waypoint> makeSampleWaypoints()
{
  return {
    {"start", 0.0, 0.0, 0.0},
    {"mid_hall", 2.5, 0.0, 0.0},
    {"far_end", 5.0, 0.0, 180.0},
  };
}

TEST(PatrolCoreTest, WaypointValidation)
{
  auto ok = buildWaypoints(
    {"p1", "", "p3"},
    {0.0, 1.0, 2.0},
    {0.0, 0.5, -0.5},
    {0.0, 90.0, 180.0});
  ASSERT_TRUE(ok.valid);
  ASSERT_EQ(ok.waypoints.size(), 3u);
  EXPECT_EQ(ok.waypoints[1].name, "wp_2");

  EXPECT_FALSE(buildWaypoints({}, {}, {}, {}).valid);
  EXPECT_FALSE(buildWaypoints({"p1", "p2"}, {0.0}, {0.0, 1.0}, {0.0, 0.0}).valid);
  EXPECT_FALSE(
    buildWaypoints({"p1"}, {std::numeric_limits<double>::quiet_NaN()}, {0.0}, {0.0}).valid);
}

TEST(PatrolCoreTest, SinglePassPatrolBeeps3TimesOnArrivalAndTurnsOffLed)
{
  PatrolConfig cfg;
  cfg.loop_patrol = false;
  cfg.dwell_time_sec = 2.0;
  cfg.enable_stall_detection = false;

  PatrolCore core(cfg, makeSampleWaypoints());

  // Activate -> normal patrol keeps LED OFF
  auto d = core.onActivate(10.0);
  EXPECT_EQ(d.state, PatrolState::NAVIGATING);
  EXPECT_TRUE(d.send_goal);
  EXPECT_EQ(d.goal_index, 0u);
  EXPECT_EQ(d.led_mode, LedMode::OFF);

  // Reach wp 0 -> dwell 2s (solid green LED during dwell) -> dispatch wp 1 (LED OFF)
  d = core.onGoalResult(GoalResultStatus::SUCCEEDED, 15.0);
  EXPECT_EQ(d.state, PatrolState::DWELLING);
  EXPECT_EQ(d.alert_event, AlertEvent::WAYPOINT_REACHED);
  EXPECT_EQ(d.led_mode, LedMode::READY_GREEN);
  EXPECT_FALSE(d.send_goal);

  d = core.tick(16.5);
  EXPECT_EQ(d.state, PatrolState::DWELLING);
  EXPECT_EQ(d.led_mode, LedMode::READY_GREEN);

  d = core.tick(17.1);
  EXPECT_EQ(d.state, PatrolState::NAVIGATING);
  EXPECT_TRUE(d.send_goal);
  EXPECT_EQ(d.goal_index, 1u);
  EXPECT_EQ(d.led_mode, LedMode::OFF);

  // Reach wp 1 -> dwell -> wp 2
  core.onGoalResult(GoalResultStatus::SUCCEEDED, 25.0);
  d = core.tick(27.1);
  EXPECT_TRUE(d.send_goal);
  EXPECT_EQ(d.goal_index, 2u);

  // Reach wp 2 -> dwell (green) -> COMPLETED (LED OFF)
  d = core.onGoalResult(GoalResultStatus::SUCCEEDED, 35.0);
  EXPECT_EQ(d.led_mode, LedMode::READY_GREEN);
  d = core.tick(37.1);
  EXPECT_EQ(d.state, PatrolState::COMPLETED);
  EXPECT_EQ(d.led_mode, LedMode::OFF);
  EXPECT_EQ(core.lapCount(), 1);
  EXPECT_EQ(core.completedCount(), 3);
}

TEST(PatrolCoreTest, MaxLapsRunsExactCountAndZeroLoopsForever)
{
  // Exact 2 laps
  PatrolConfig cfg;
  cfg.max_laps = 2;
  cfg.dwell_time_sec = 0.0;
  cfg.enable_stall_detection = false;

  PatrolCore core(cfg, makeSampleWaypoints());
  core.onActivate(0.0);

  // Lap 1 (3 waypoints) -> starts lap 2 at wp 0
  core.onGoalResult(GoalResultStatus::SUCCEEDED, 1.0);
  core.onGoalResult(GoalResultStatus::SUCCEEDED, 2.0);
  auto d = core.onGoalResult(GoalResultStatus::SUCCEEDED, 3.0);
  EXPECT_EQ(d.state, PatrolState::NAVIGATING);
  EXPECT_TRUE(d.send_goal);
  EXPECT_EQ(d.goal_index, 0u);
  EXPECT_EQ(core.lapCount(), 1);

  // Lap 2 (3 waypoints) -> COMPLETED
  core.onGoalResult(GoalResultStatus::SUCCEEDED, 4.0);
  core.onGoalResult(GoalResultStatus::SUCCEEDED, 5.0);
  d = core.onGoalResult(GoalResultStatus::SUCCEEDED, 6.0);
  EXPECT_EQ(d.state, PatrolState::COMPLETED);
  EXPECT_EQ(d.led_mode, LedMode::OFF);
  EXPECT_EQ(core.lapCount(), 2);

  // max_laps == 0 -> infinite loop
  cfg.max_laps = 0;
  PatrolCore inf_core(cfg, makeSampleWaypoints());
  inf_core.onActivate(0.0);
  for (int i = 0; i < 9; ++i) {
    d = inf_core.onGoalResult(GoalResultStatus::SUCCEEDED, static_cast<double>(i + 1));
    EXPECT_EQ(d.state, PatrolState::NAVIGATING);
    EXPECT_TRUE(d.send_goal);
  }
  EXPECT_EQ(inf_core.lapCount(), 3);
}

TEST(PatrolCoreTest, BlockedWaypointRetriesThenBeeps3sYellowAndSkips)
{
  PatrolConfig cfg;
  cfg.loop_patrol = false;
  cfg.max_retries = 2;
  cfg.goal_timeout_sec = 45.0;
  cfg.yellow_alert_hold_sec = 3.0;
  cfg.enable_stall_detection = false;

  PatrolCore core(cfg, makeSampleWaypoints());
  core.onActivate(0.0);

  auto d = core.onGoalResult(GoalResultStatus::ABORTED, 10.0);
  EXPECT_EQ(core.retryCount(), 1);
  EXPECT_EQ(d.alert_event, AlertEvent::NONE);

  d = core.tick(55.5);
  EXPECT_TRUE(d.cancel_goal);
  EXPECT_TRUE(d.send_goal);
  EXPECT_EQ(core.retryCount(), 2);

  // Retries exhausted -> 3s amber fast blink + skip to wp 1
  d = core.onGoalResult(GoalResultStatus::ABORTED, 70.0);
  EXPECT_EQ(d.state, PatrolState::NAVIGATING);
  EXPECT_TRUE(d.send_goal);
  EXPECT_EQ(d.goal_index, 1u);
  EXPECT_EQ(core.skippedCount(), 1);
  EXPECT_EQ(d.alert_event, AlertEvent::WAYPOINT_BLOCKED_SKIP);
  EXPECT_EQ(d.led_mode, LedMode::SKIP_YELLOW_BLINK);

  // Amber blink holds 3s then turns OFF automatically
  EXPECT_EQ(core.currentLedMode(72.0), LedMode::SKIP_YELLOW_BLINK);
  EXPECT_EQ(core.currentLedMode(73.1), LedMode::OFF);
}

TEST(PatrolCoreTest, RegressionNav2StaleInitialFeedbackDoesNotFalseTriggerStall)
{
  // Reproduces real-robot bug (2026-12-15):
  // Immediately after dispatching a new goal, Nav2 emits a stale 0.05m feedback frame
  // before computing the 3.70m path, then progresses smoothly down to 2.34m.
  PatrolConfig cfg;
  cfg.enable_stall_detection = true;
  cfg.stall_grace_sec = 2.5;
  cfg.stall_timeout_sec = 5.0;
  cfg.stall_min_progress_m = 0.05;
  cfg.stall_near_goal_ignore_m = 0.40;

  PatrolCore core(cfg, makeSampleWaypoints());
  core.onActivate(100.0);

  core.onGoalFeedback(0.05, 100.003);  // stale frame inside grace period!
  core.onGoalFeedback(3.70, 101.0);
  core.onGoalFeedback(3.28, 102.0);
  core.onGoalFeedback(3.13, 103.0);
  core.onGoalFeedback(2.93, 104.0);
  core.onGoalFeedback(2.77, 105.0);
  core.onGoalFeedback(2.57, 106.0);
  core.onGoalFeedback(2.34, 107.0);
  core.onGoalFeedback(2.12, 108.0);

  auto d = core.tick(107.0);
  EXPECT_EQ(d.state, PatrolState::NAVIGATING);
  EXPECT_EQ(d.alert_event, AlertEvent::NONE);

  d = core.tick(108.0);
  EXPECT_EQ(d.state, PatrolState::NAVIGATING);
  EXPECT_EQ(d.alert_event, AlertEvent::NONE);
}

TEST(PatrolCoreTest, TruePhysicalStallFor5sLocksWithRedStuckAnd3sBeep)
{
  PatrolConfig cfg;
  cfg.enable_stall_detection = true;
  cfg.stall_grace_sec = 2.5;
  cfg.stall_timeout_sec = 5.0;
  cfg.stall_min_progress_m = 0.05;
  cfg.stall_near_goal_ignore_m = 0.40;

  PatrolCore core(cfg, makeSampleWaypoints());
  core.onActivate(10.0);

  // Normal movement up to t=14s
  core.onGoalFeedback(3.00, 13.0);
  core.onGoalFeedback(2.75, 14.0);
  EXPECT_EQ(core.tick(14.5).state, PatrolState::NAVIGATING);

  // Physically blocked at ~2.74m for >= 5.0s (t=14.0 -> t=19.2)
  core.onGoalFeedback(2.74, 15.0);
  core.onGoalFeedback(2.73, 16.0);
  core.onGoalFeedback(2.74, 17.0);
  core.onGoalFeedback(2.73, 18.0);
  EXPECT_EQ(core.tick(18.5).state, PatrolState::NAVIGATING);

  core.onGoalFeedback(2.73, 19.2);
  auto d = core.tick(19.2);
  EXPECT_EQ(d.state, PatrolState::FAULT_LOCKED);
  EXPECT_EQ(d.fault_reason, FaultReason::STUCK_TIMEOUT);
  EXPECT_TRUE(d.cancel_goal);
  EXPECT_EQ(d.alert_event, AlertEvent::STUCK_FAULT_LOCK);
  EXPECT_EQ(d.led_mode, LedMode::FAULT_STUCK_RED);

  // Operator resolves obstruction and resumes -> LED turns OFF
  bool accepted = false;
  std::string msg;
  d = core.onUserResume(25.0, accepted, msg);
  EXPECT_TRUE(accepted);
  EXPECT_EQ(d.state, PatrolState::NAVIGATING);
  EXPECT_EQ(d.led_mode, LedMode::OFF);
}

TEST(PatrolCoreTest, NearGoalYawAlignmentWithin40cmDoesNotFalseTriggerStall)
{
  PatrolConfig cfg;
  cfg.enable_stall_detection = true;
  cfg.stall_grace_sec = 2.0;
  cfg.stall_timeout_sec = 5.0;
  cfg.stall_near_goal_ignore_m = 0.40;

  PatrolCore core(cfg, makeSampleWaypoints());
  core.onActivate(0.0);
  core.onGoalFeedback(0.07, 4.0);
  core.onGoalFeedback(0.17, 7.0);
  core.onGoalFeedback(0.25, 10.0);

  auto d = core.tick(11.0);
  EXPECT_EQ(d.state, PatrolState::NAVIGATING);
  EXPECT_EQ(d.alert_event, AlertEvent::NONE);
}

TEST(PatrolCoreTest, ZeroDistancePlanFailureDoesNotHijackBlockedRetrySkip)
{
  // Reproduces real-robot Task 6 (fault_test_1832 / 1844): when a waypoint is blocked,
  // Nav2 emits 0.00 m while running long BackUp/Spin recovery loops.
  // Stall detection must NOT hijack it into FAULT_LOCKED; instead plan_blocked_timeout_sec
  // cancels the futile recovery loop and drives retries -> amber blink -> skip.
  PatrolConfig cfg;
  cfg.enable_stall_detection = true;
  cfg.stall_grace_sec = 2.5;
  cfg.stall_timeout_sec = 5.0;
  cfg.stall_near_goal_ignore_m = 0.40;
  cfg.plan_blocked_timeout_sec = 10.0;
  cfg.max_retries = 1;
  cfg.yellow_alert_hold_sec = 3.0;

  PatrolCore core(cfg, makeSampleWaypoints());
  core.onActivate(0.0);

  // Brief 0.00 m frames (< plan_blocked_timeout_sec) must NOT trigger FAULT_LOCKED or premature retry
  for (int t = 3; t <= 8; ++t) {
    core.onGoalFeedback(0.0, static_cast<double>(t));
    auto d = core.tick(static_cast<double>(t) + 0.2);
    EXPECT_EQ(d.state, PatrolState::NAVIGATING);
    EXPECT_EQ(d.fault_reason, FaultReason::NONE);
    EXPECT_EQ(core.retryCount(), 0);
  }

  // If Nav2 recovers a valid path, zero-plan timer resets
  core.onGoalFeedback(2.0, 9.0);
  EXPECT_EQ(core.tick(13.5).state, PatrolState::NAVIGATING);
  EXPECT_EQ(core.retryCount(), 0);

  // Sustained 0.00 m for plan_blocked_timeout_sec (14.0 -> 24.0) cancels goal & triggers retry 1/1
  core.onGoalFeedback(0.0, 14.0);
  auto d1 = core.tick(24.0);
  EXPECT_TRUE(d1.cancel_goal);
  EXPECT_TRUE(d1.send_goal);
  EXPECT_EQ(d1.state, PatrolState::NAVIGATING);
  EXPECT_EQ(d1.fault_reason, FaultReason::NONE);
  EXPECT_EQ(core.retryCount(), 1);

  // After retry grace (24.0 + 2.5 = 26.5), another 10s of 0.00 m exhausts retries -> amber blink & skip
  core.onGoalFeedback(0.0, 27.0);
  auto d2 = core.tick(37.0);
  EXPECT_TRUE(d2.cancel_goal);
  EXPECT_EQ(d2.state, PatrolState::NAVIGATING);
  EXPECT_EQ(d2.fault_reason, FaultReason::NONE);
  EXPECT_EQ(d2.led_mode, LedMode::SKIP_YELLOW_BLINK);
  EXPECT_EQ(core.skippedCount(), 1u);
  EXPECT_EQ(core.currentIndex(), 1u);
}

TEST(PatrolCoreTest, SafetyEstopPreservesBreakpointAndDistinctFrequentDropoutLed)
{
  PatrolConfig cfg;
  cfg.auto_resume_after_estop = true;
  cfg.estop_resume_delay_sec = 1.0;
  cfg.max_estop_trips_in_window = 3;
  cfg.estop_window_sec = 60.0;
  cfg.enable_stall_detection = false;

  PatrolCore core(cfg, makeSampleWaypoints());
  core.onActivate(0.0);

  // Trip 1 -> safety yellow, breakpoint preserved, auto-resumes after 1s
  auto d = core.onSafetyEstop(true, 10.0);
  EXPECT_EQ(d.state, PatrolState::PAUSED_BY_SAFETY);
  EXPECT_EQ(d.led_mode, LedMode::SAFETY_YELLOW);
  d = core.onGoalResult(GoalResultStatus::CANCELED, 10.2);
  EXPECT_EQ(core.retryCount(), 0);

  core.onSafetyEstop(false, 12.0);
  d = core.tick(13.1);
  EXPECT_EQ(d.state, PatrolState::NAVIGATING);
  EXPECT_EQ(d.led_mode, LedMode::OFF);

  // Trip 2
  core.onSafetyEstop(true, 20.0);
  core.onSafetyEstop(false, 22.0);
  core.tick(23.1);

  // Trip 3 within 60s -> FAULT_LOCKED with distinct FAULT_ESTOP_RED_BLINK LED
  d = core.onSafetyEstop(true, 30.0);
  EXPECT_EQ(d.state, PatrolState::FAULT_LOCKED);
  EXPECT_EQ(d.fault_reason, FaultReason::FREQUENT_ESTOP);
  EXPECT_EQ(d.alert_event, AlertEvent::FREQUENT_ESTOP_LOCK);
  EXPECT_EQ(d.led_mode, LedMode::FAULT_ESTOP_RED_BLINK);

  // Must stay locked even after estop clears
  core.onSafetyEstop(false, 35.0);
  EXPECT_EQ(core.tick(40.0).state, PatrolState::FAULT_LOCKED);
  EXPECT_EQ(core.currentLedMode(40.0), LedMode::FAULT_ESTOP_RED_BLINK);

  // Operator manually resumes
  bool accepted = false;
  std::string msg;
  d = core.onUserResume(45.0, accepted, msg);
  EXPECT_TRUE(accepted);
  EXPECT_EQ(d.state, PatrolState::NAVIGATING);
  EXPECT_EQ(d.led_mode, LedMode::OFF);
}

TEST(PatrolCoreTest, UserPauseResumeAndDeactivatePreservesBreakpoint)
{
  PatrolConfig cfg;
  cfg.dwell_time_sec = 0.0;
  cfg.enable_stall_detection = false;

  PatrolCore core(cfg, makeSampleWaypoints());
  core.onActivate(0.0);
  core.onGoalResult(GoalResultStatus::SUCCEEDED, 5.0);
  ASSERT_EQ(core.currentIndex(), 1u);

  auto d = core.onUserPause(6.0);
  EXPECT_EQ(d.state, PatrolState::PAUSED_BY_USER);
  EXPECT_EQ(d.led_mode, LedMode::PAUSE_BLUE);

  bool accepted = false;
  std::string msg;
  d = core.onUserResume(8.0, accepted, msg);
  EXPECT_TRUE(accepted);
  EXPECT_EQ(d.goal_index, 1u);
  EXPECT_EQ(d.led_mode, LedMode::OFF);

  d = core.onDeactivate(10.0);
  EXPECT_EQ(d.state, PatrolState::IDLE);
  EXPECT_TRUE(d.cancel_goal);
  EXPECT_EQ(d.led_mode, LedMode::OFF);
  EXPECT_EQ(core.currentIndex(), 1u);
}

TEST(PatrolCoreTest, RestartAfterCompletedViaResumeAndReactivate)
{
  PatrolConfig cfg;
  cfg.max_laps = 1;
  cfg.loop_patrol = false;
  cfg.dwell_time_sec = 0.0;
  cfg.enable_stall_detection = false;

  PatrolCore core(cfg, makeSampleWaypoints());
  core.onActivate(0.0);
  core.onGoalResult(GoalResultStatus::SUCCEEDED, 5.0);
  core.onGoalResult(GoalResultStatus::SUCCEEDED, 10.0);
  auto d = core.onGoalResult(GoalResultStatus::SUCCEEDED, 15.0);
  ASSERT_EQ(d.state, PatrolState::COMPLETED);
  ASSERT_EQ(core.lapCount(), 1);

  // Method 1: /patrol/resume while COMPLETED restarts from wp 0 with lap_count reset
  bool accepted = false;
  std::string msg;
  d = core.onUserResume(20.0, accepted, msg);
  EXPECT_TRUE(accepted);
  EXPECT_EQ(d.state, PatrolState::NAVIGATING);
  EXPECT_TRUE(d.send_goal);
  EXPECT_EQ(d.goal_index, 0u);
  EXPECT_EQ(core.lapCount(), 0);

  // Finish round 2
  core.onGoalResult(GoalResultStatus::SUCCEEDED, 25.0);
  core.onGoalResult(GoalResultStatus::SUCCEEDED, 30.0);
  d = core.onGoalResult(GoalResultStatus::SUCCEEDED, 35.0);
  ASSERT_EQ(d.state, PatrolState::COMPLETED);
  ASSERT_EQ(core.lapCount(), 1);

  // Method 2: deactivate -> activate after COMPLETED also restarts cleanly from wp 0
  d = core.onDeactivate(40.0);
  EXPECT_EQ(d.state, PatrolState::IDLE);
  EXPECT_EQ(core.currentIndex(), 0u);
  EXPECT_EQ(core.lapCount(), 0);

  d = core.onActivate(45.0);
  EXPECT_EQ(d.state, PatrolState::NAVIGATING);
  EXPECT_TRUE(d.send_goal);
  EXPECT_EQ(d.goal_index, 0u);
}

namespace
{
std::array<double, kScanAngularBins> makeCorridorScan(
  double front_wall_m, double side_wall_m, double noise_m = 0.0, int num_beams = 360)
{
  // Front-facing +/-90 deg scan inside a straight rectangular corridor
  std::vector<float> ranges;
  ranges.reserve(static_cast<std::size_t>(num_beams));
  const double angle_min = -1.5707963;
  const double angle_inc = 3.1415926 / static_cast<double>(num_beams - 1);
  for (int i = 0; i < num_beams; ++i) {
    const double theta = angle_min + i * angle_inc;
    const double cos_t = std::max(1e-3, std::cos(theta));
    const double sin_t = std::max(1e-3, std::abs(std::sin(theta)));
    const double r_front = front_wall_m / cos_t;
    const double r_side = side_wall_m / sin_t;
    double r = std::min(r_front, r_side);
    // Add deterministic small +/-noise_m ripple
    r += ((i % 2 == 0) ? noise_m : -noise_m);
    ranges.push_back(static_cast<float>(r));
  }
  return binLaserScan(ranges, angle_min, angle_inc, 0.12, 12.0);
}
}  // namespace

TEST(PatrolCoreTest, Bug17AirborneOrHighCameraSlipLocksEvenWhenDistanceRemainingDrops)
{
  // Reproduces Bug #17: wheels spin freely in air or slip on floor while blocked at high camera,
  // dragging /odom & AMCL so distance_remaining fluctuates/drops (1.19 -> 1.42 -> 0.90 m),
  // yet /scan stays stationary (only +/-2cm lidar noise).
  PatrolConfig cfg;
  cfg.enable_stall_detection = true;
  cfg.enable_slip_detection = true;
  cfg.slip_timeout_sec = 3.5;
  cfg.slip_min_odom_dist_m = 0.25;
  cfg.slip_min_odom_yaw_rad = 0.70;
  cfg.slip_max_scan_delta_m = 0.08;
  cfg.slip_min_valid_bins = 10;

  PatrolCore core(cfg, makeSampleWaypoints());
  core.onActivate(10.0);

  // Wheels spinning at 0.20 m/s in /odom while physical room in /scan never moves
  const double fake_dists[] = {1.19, 1.17, 1.42, 1.35, 1.02, 0.90, 0.75, 0.60};
  for (int step = 0; step < 8; ++step) {
    const double t = 10.0 + step * 0.5;
    core.onOdometry(step * 0.10, 0.0, 0.0, t);
    auto scan = makeCorridorScan(4.0, 0.9, 0.015, (step % 2 == 0) ? 360 : 365);
    // Inject 4 noisy corner bins jumping by 0.5m (P94 must ignore them!)
    scan[50] = (step % 2 == 0) ? 4.5 : 3.9;
    scan[51] = (step % 2 == 0) ? 4.5 : 3.9;
    scan[128] = (step % 2 == 0) ? 3.8 : 4.4;
    scan[129] = (step % 2 == 0) ? 3.8 : 4.4;
    core.onLaserScan(scan, t);
    core.onGoalFeedback(fake_dists[step], t);

    auto d = core.tick(t);
    if (t < 13.5) {
      EXPECT_EQ(d.state, PatrolState::NAVIGATING);
    } else {
      EXPECT_EQ(d.state, PatrolState::FAULT_LOCKED);
      EXPECT_EQ(d.fault_reason, FaultReason::STUCK_TIMEOUT);
      EXPECT_TRUE(d.cancel_goal);
      EXPECT_EQ(d.alert_event, AlertEvent::STUCK_FAULT_LOCK);
      EXPECT_EQ(d.led_mode, LedMode::FAULT_STUCK_RED);
      break;
    }
  }
  EXPECT_EQ(core.state(), PatrolState::FAULT_LOCKED);
}

TEST(PatrolCoreTest, Bug17NormalCorridorDrivingDoesNotFalseTriggerSlip)
{
  // Narrow straight corridor: side walls stay constant, front wall shortens as robot truly drives.
  PatrolConfig cfg;
  cfg.enable_stall_detection = true;
  cfg.enable_slip_detection = true;
  cfg.slip_timeout_sec = 3.5;
  cfg.slip_min_odom_dist_m = 0.25;
  cfg.slip_max_scan_delta_m = 0.08;
  cfg.slip_min_valid_bins = 10;

  PatrolCore core(cfg, makeSampleWaypoints());
  core.onActivate(0.0);

  for (int step = 0; step <= 20; ++step) {
    const double t = step * 0.5;           // 0.0 -> 10.0 s
    const double x = step * 0.10;          // 0.20 m/s real forward motion
    const double front_wall = 6.5 - x;     // narrow 1.7m x 6.5m corridor (lab_v4_clean scale)
    core.onOdometry(x, 0.0, 0.0, t);
    core.onLaserScan(makeCorridorScan(front_wall, 0.85, 0.01, (step % 2 == 0) ? 360 : 356), t);
    core.onGoalFeedback(std::max(0.5, 4.5 - x), t);

    auto d = core.tick(t);
    EXPECT_EQ(d.state, PatrolState::NAVIGATING) << "False slip trigger at t=" << t;
  }
}

TEST(PatrolCoreTest, Bug17OscillatingDistanceWithoutNetProgressTriggersStallLock)
{
  // Reproduces distance_remaining bouncing backward/up-and-down (max-min > 0.05m but net progress < 0.05m)
  PatrolConfig cfg;
  cfg.enable_stall_detection = true;
  cfg.enable_slip_detection = false;
  cfg.stall_grace_sec = 2.0;
  cfg.stall_timeout_sec = 5.0;
  cfg.stall_min_progress_m = 0.05;
  cfg.stall_near_goal_ignore_m = 0.40;

  PatrolCore core(cfg, makeSampleWaypoints());
  core.onActivate(0.0);

  core.onGoalFeedback(1.19, 3.0);
  core.onGoalFeedback(1.17, 4.0);
  core.onGoalFeedback(1.42, 5.0);
  core.onGoalFeedback(1.35, 6.0);
  core.onGoalFeedback(1.28, 7.0);
  core.onGoalFeedback(1.22, 8.2);

  auto d = core.tick(8.2);
  EXPECT_EQ(d.state, PatrolState::FAULT_LOCKED);
  EXPECT_EQ(d.fault_reason, FaultReason::STUCK_TIMEOUT);
  EXPECT_TRUE(d.cancel_goal);
  EXPECT_EQ(d.led_mode, LedMode::FAULT_STUCK_RED);
}

TEST(PatrolCoreTest, Bug17LidarDropoutDoesNotMisreportAsSlip)
{
  PatrolConfig cfg;
  cfg.enable_stall_detection = false;
  cfg.enable_slip_detection = true;
  cfg.slip_timeout_sec = 3.5;
  cfg.slip_min_odom_dist_m = 0.25;

  PatrolCore core(cfg, makeSampleWaypoints());
  core.onActivate(0.0);

  // Only one scan at t=0.0, then lidar drops out while odom continues
  core.onOdometry(0.0, 0.0, 0.0, 0.0);
  core.onLaserScan(makeCorridorScan(4.0, 0.9), 0.0);
  for (int step = 1; step <= 10; ++step) {
    const double t = step * 0.5;
    core.onOdometry(step * 0.10, 0.0, 0.0, t);
    EXPECT_EQ(core.tick(t).state, PatrolState::NAVIGATING);
  }
}

TEST(PatrolCoreTest, RegressionInPlaceRotationWithChangingScanDoesNotFalseTriggerStall)
{
  // Reproduces real-robot log (2026-12-16): robot spinning in place at wp_2_down (0.08 -> 0.40m)
  // or turning at departure (3.07 -> 3.37m for 6s). While /scan changes due to true rotation,
  // distance_remaining stall must NOT false-trigger.
  PatrolConfig cfg;
  cfg.enable_stall_detection = true;
  cfg.enable_slip_detection = true;
  cfg.stall_grace_sec = 2.0;
  cfg.stall_timeout_sec = 5.0;
  cfg.stall_min_progress_m = 0.05;
  cfg.stall_near_goal_ignore_m = 0.40;  // even with tight 0.40m threshold, live /scan protects spin
  cfg.slip_timeout_sec = 3.5;
  cfg.slip_min_odom_yaw_rad = 0.70;
  cfg.slip_max_scan_delta_m = 0.08;

  PatrolCore core(cfg, makeSampleWaypoints());
  core.onActivate(0.0);

  // Spin in place for 8s while distance_remaining stays around 3.07 -> 3.37 -> 3.10 m
  const double dists[] = {3.07, 3.07, 3.07, 3.15, 3.37, 3.30, 3.25, 3.20, 3.10};
  for (int step = 0; step < 9; ++step) {
    const double t = static_cast<double>(step);
    const double yaw = step * 0.35;  // real rotation ~20 deg/s
    core.onOdometry(0.0, 0.0, yaw, t);
    // Changing scan as room rotates in lidar frame
    core.onLaserScan(makeCorridorScan(3.5 + 0.4 * std::sin(yaw), 0.9 + 0.3 * std::cos(yaw)), t);
    core.onGoalFeedback(dists[step], t);
    EXPECT_EQ(core.tick(t).state, PatrolState::NAVIGATING) << "False stall during spin at t=" << t;
  }
}

TEST(PatrolCoreTest, LedPriorityArbitrationP1ThroughP6)
{
  PatrolConfig cfg;
  cfg.max_retries = 0;
  cfg.yellow_alert_hold_sec = 3.0;
  cfg.enable_stall_detection = false;

  PatrolCore core(cfg, makeSampleWaypoints());
  core.onActivate(0.0);
  EXPECT_EQ(core.currentLedMode(0.0), LedMode::OFF);

  // P5 transient skip blink (t=1..4s)
  core.onGoalResult(GoalResultStatus::ABORTED, 1.0);
  EXPECT_EQ(core.currentLedMode(1.5), LedMode::SKIP_YELLOW_BLINK);

  // P4 PAUSED_BY_USER overrides P5 transient skip
  core.onUserPause(2.0);
  EXPECT_EQ(core.currentLedMode(2.0), LedMode::PAUSE_BLUE);

  // P3 safety FAULT overrides P4 PAUSED_BY_USER
  core.onSafetyState("FAULT");
  EXPECT_EQ(core.currentLedMode(2.1), LedMode::SAFETY_YELLOW);

  // P2 DRIFT_HOLD overrides P3 safety FAULT
  core.onSafetyState("DRIFT_HOLD");
  EXPECT_EQ(core.currentLedMode(2.2), LedMode::DRIFT_PURPLE);

  // Clear safety state -> falls back to P4 PAUSED_BY_USER
  core.onSafetyState("NORMAL");
  EXPECT_EQ(core.currentLedMode(2.3), LedMode::PAUSE_BLUE);
}

TEST(PatrolCoreTest, WaypointSpeakKeyMapping)
{
  const std::vector<Waypoint> lab_wps = {
    {"wp_1_right", 1.0, 0.0, 0.0},
    {"wp_2_down", 2.0, 0.0, 0.0},
    {"wp_3_left", 3.0, 0.0, 0.0},
    {"wp_4_origin_up", 0.0, 0.0, 0.0},
  };
  EXPECT_EQ(waypointSpeakKey(0, lab_wps), "go_p1");
  EXPECT_EQ(waypointSpeakKey(1, lab_wps), "go_p2");
  EXPECT_EQ(waypointSpeakKey(2, lab_wps), "go_p3");
  EXPECT_EQ(waypointSpeakKey(3, lab_wps), "go_home");
  EXPECT_EQ(waypointSpeakKey(4, lab_wps), "");
}

TEST(PatrolCoreTest, VoiceControlNavigationSafetyAndAckLed)
{
  const std::vector<Waypoint> lab_wps = {
    {"wp_1_right", 1.0, 0.0, 0.0},
    {"wp_2_down", 2.0, 0.0, 0.0},
    {"wp_3_left", 3.0, 0.0, 0.0},
    {"wp_4_origin_up", 0.0, 0.0, 0.0},
  };

  std::size_t idx = 99;
  EXPECT_TRUE(resolveVoiceWaypointIndex("cmd:go_p1", lab_wps, idx));
  EXPECT_EQ(idx, 0u);
  EXPECT_TRUE(resolveVoiceWaypointIndex("cmd:go_p3", lab_wps, idx));
  EXPECT_EQ(idx, 2u);
  EXPECT_TRUE(resolveVoiceWaypointIndex("cmd:go_home", lab_wps, idx));
  EXPECT_EQ(idx, 3u);
  EXPECT_FALSE(resolveVoiceWaypointIndex("cmd:forward", lab_wps, idx));

  PatrolConfig cfg;
  cfg.voice_ack_hold_sec = 0.15;
  cfg.enable_stall_detection = false;
  cfg.max_estop_trips_in_window = 2;

  PatrolCore core(cfg, lab_wps);

  // IDLE rejects voice commands
  bool accepted = false;
  std::string msg;
  auto d = core.onVoiceGoToWaypoint(1, 0.0, accepted, msg);
  EXPECT_FALSE(accepted);
  EXPECT_FALSE(d.send_goal);

  // Activate -> heading to wp_1
  core.onActivate(1.0);
  EXPECT_EQ(core.state(), PatrolState::NAVIGATING);
  EXPECT_EQ(core.currentIndex(), 0u);

  // Voice jump to wp_3 during NAVIGATING -> cancel previous goal + send wp_3 + VOICE_ACK_WHITE
  d = core.onVoiceGoToWaypoint(2, 2.0, accepted, msg);
  EXPECT_TRUE(accepted);
  EXPECT_TRUE(d.cancel_goal);
  EXPECT_TRUE(d.send_goal);
  EXPECT_EQ(d.goal_index, 2u);
  EXPECT_EQ(d.led_mode, LedMode::VOICE_ACK_WHITE);
  EXPECT_EQ(core.currentLedMode(2.10), LedMode::VOICE_ACK_WHITE);
  EXPECT_EQ(core.currentLedMode(2.20), LedMode::OFF);

  // Voice stop -> PAUSED_BY_USER (PAUSE_BLUE overrides VOICE_ACK_WHITE)
  d = core.onVoiceStop(3.0, accepted, msg);
  EXPECT_TRUE(accepted);
  EXPECT_EQ(core.state(), PatrolState::PAUSED_BY_USER);
  EXPECT_TRUE(d.cancel_goal);
  EXPECT_EQ(d.led_mode, LedMode::PAUSE_BLUE);

  // Resume to home directly from PAUSED_BY_USER via voice
  d = core.onVoiceGoToWaypoint(3, 4.0, accepted, msg);
  EXPECT_TRUE(accepted);
  EXPECT_FALSE(d.cancel_goal);
  EXPECT_TRUE(d.send_goal);
  EXPECT_EQ(core.state(), PatrolState::NAVIGATING);
  EXPECT_EQ(core.currentIndex(), 3u);
  EXPECT_EQ(d.led_mode, LedMode::VOICE_ACK_WHITE);

  // Non-NORMAL safety state rejects voice commands & P2/P3 overrides P5
  core.onSafetyState("DRIFT_HOLD");
  EXPECT_EQ(core.currentLedMode(4.05), LedMode::DRIFT_PURPLE);
  d = core.onVoiceGoToWaypoint(0, 4.1, accepted, msg);
  EXPECT_FALSE(accepted);
  EXPECT_FALSE(d.send_goal);

  // Recover to NORMAL, then trip FAULT_LOCKED -> rejects voice navigation & wakeup flash
  core.onSafetyState("NORMAL");
  core.onSafetyEstop(true, 5.0);
  core.onSafetyEstop(false, 5.5);
  core.onSafetyEstop(true, 6.0);
  EXPECT_EQ(core.state(), PatrolState::FAULT_LOCKED);
  d = core.onVoiceGoToWaypoint(1, 6.5, accepted, msg);
  EXPECT_FALSE(accepted);
  EXPECT_FALSE(d.send_goal);
  auto wakeup_locked = core.onVoiceWakeup(6.6);
  EXPECT_EQ(wakeup_locked.led_mode, LedMode::FAULT_ESTOP_RED_BLINK);
}

TEST(PatrolCoreTest, VoiceWakeupFlashesWhiteWithoutInterruptingPatrol)
{
  PatrolConfig cfg;
  cfg.voice_ack_hold_sec = 0.40;
  cfg.enable_stall_detection = false;
  PatrolCore core(cfg, makeSampleWaypoints());

  // IDLE ignores wakeup flash
  EXPECT_EQ(core.onVoiceWakeup(0.5).led_mode, LedMode::OFF);

  // Active NAVIGATING flashes VOICE_ACK_WHITE for 0.40s without canceling or resending goal
  core.onActivate(1.0);
  auto d = core.onVoiceWakeup(1.5);
  EXPECT_EQ(d.state, PatrolState::NAVIGATING);
  EXPECT_FALSE(d.cancel_goal);
  EXPECT_FALSE(d.send_goal);
  EXPECT_EQ(d.led_mode, LedMode::VOICE_ACK_WHITE);
  EXPECT_EQ(core.currentLedMode(1.85), LedMode::VOICE_ACK_WHITE);
  EXPECT_EQ(core.currentLedMode(1.95), LedMode::OFF);

  // Non-NORMAL safety state suppresses wakeup flash
  core.onSafetyState("DRIFT_HOLD");
  EXPECT_EQ(core.onVoiceWakeup(2.0).led_mode, LedMode::DRIFT_PURPLE);
}

TEST(PatrolCoreTest, VoiceControlAfterCompletedSinglePointDoesNotRestartPatrolLoop)
{
  PatrolConfig cfg;
  cfg.max_laps = 1;
  cfg.dwell_time_sec = 2.0;
  cfg.enable_stall_detection = false;

  PatrolCore core(cfg, makeSampleWaypoints());
  core.onActivate(0.0);

  // Finish full 3-waypoint lap -> COMPLETED
  for (std::size_t i = 0; i < 3; ++i) {
    const double t = 10.0 * static_cast<double>(i + 1);
    core.onGoalResult(GoalResultStatus::SUCCEEDED, t);
    core.tick(t + 2.1);
  }
  ASSERT_EQ(core.state(), PatrolState::COMPLETED);

  // Voice command after completion -> single-point mode, returns straight to COMPLETED on arrival
  bool accepted = false;
  std::string msg;
  auto d = core.onVoiceGoToWaypoint(1, 40.0, accepted, msg);
  EXPECT_TRUE(accepted);
  EXPECT_TRUE(core.voiceSingleGoalMode());
  EXPECT_EQ(d.state, PatrolState::NAVIGATING);
  EXPECT_EQ(d.goal_index, 1u);

  d = core.onGoalResult(GoalResultStatus::SUCCEEDED, 50.0);
  EXPECT_EQ(d.state, PatrolState::COMPLETED);
  EXPECT_FALSE(d.send_goal);
  EXPECT_FALSE(core.voiceSingleGoalMode());

  // Stop mid-way during another post-completion voice move, then redirect -> still stops at target
  d = core.onVoiceGoToWaypoint(0, 60.0, accepted, msg);
  EXPECT_TRUE(accepted);
  EXPECT_TRUE(core.voiceSingleGoalMode());
  d = core.onVoiceStop(62.0, accepted, msg);
  EXPECT_TRUE(accepted);
  EXPECT_EQ(core.state(), PatrolState::PAUSED_BY_USER);
  EXPECT_TRUE(core.voiceSingleGoalMode());

  d = core.onVoiceGoToWaypoint(2, 65.0, accepted, msg);
  EXPECT_TRUE(accepted);
  EXPECT_TRUE(core.voiceSingleGoalMode());
  d = core.onGoalResult(GoalResultStatus::SUCCEEDED, 75.0);
  EXPECT_EQ(d.state, PatrolState::COMPLETED);
  EXPECT_FALSE(d.send_goal);
  EXPECT_FALSE(core.voiceSingleGoalMode());

  // Explicit /patrol/resume from COMPLETED starts a full patrol lap again
  d = core.onUserResume(80.0, accepted, msg);
  EXPECT_TRUE(accepted);
  EXPECT_FALSE(core.voiceSingleGoalMode());
  EXPECT_EQ(d.state, PatrolState::NAVIGATING);
  EXPECT_EQ(d.goal_index, 0u);
}

TEST(PatrolCoreTest, WaypointDetectColorAndColorSpeakMapping)
{
  auto with_flags = buildWaypoints(
    {"p1", "p2", "p3", "p4"},
    {0.0, 1.0, 2.0, 3.0},
    {0.0, 0.0, 0.0, 0.0},
    {0.0, 90.0, 180.0, 270.0},
    {true, false, true, true});
  ASSERT_TRUE(with_flags.valid);
  ASSERT_EQ(with_flags.waypoints.size(), 4u);
  EXPECT_TRUE(with_flags.waypoints[0].detect_color);
  EXPECT_FALSE(with_flags.waypoints[1].detect_color);
  EXPECT_TRUE(with_flags.waypoints[2].detect_color);
  EXPECT_TRUE(with_flags.waypoints[3].detect_color);

  // Mismatched detect_colors length must fail validation
  auto bad_len = buildWaypoints(
    {"p1", "p2"}, {0.0, 1.0}, {0.0, 0.0}, {0.0, 0.0}, {true});
  EXPECT_FALSE(bad_len.valid);

  // Empty detect_colors defaults to all false
  auto empty_flags = buildWaypoints({"p1", "p2"}, {0.0, 1.0}, {0.0, 0.0}, {0.0, 0.0});
  ASSERT_TRUE(empty_flags.valid);
  EXPECT_FALSE(empty_flags.waypoints[0].detect_color);
  EXPECT_FALSE(empty_flags.waypoints[1].detect_color);

  EXPECT_EQ(colorResultToVoiceSpeakKey("red ratio=0.18 votes=5/5"), "detected_red");
  EXPECT_EQ(colorResultToVoiceSpeakKey("green ratio=0.07 votes=4/5"), "detected_green");
  EXPECT_EQ(colorResultToVoiceSpeakKey("BLUE ratio=0.12 votes=5/5"), "detected_blue");
  EXPECT_EQ(colorResultToVoiceSpeakKey("yellow ratio=0.20 votes=3/5"), "detected_yellow");
  EXPECT_EQ(colorResultToVoiceSpeakKey("unknown ratio=0.00 votes=0/5 reason=below_min_area"), "");
  EXPECT_EQ(colorResultToVoiceSpeakKey(""), "");
}

TEST(PatrolCoreTest, DwellingLightsSolidGreenAndYieldsToHigherPriorityAlerts)
{
  PatrolConfig cfg;
  cfg.dwell_time_sec = 3.0;
  cfg.enable_stall_detection = false;

  PatrolCore core(cfg, makeSampleWaypoints());
  core.onActivate(0.0);
  EXPECT_EQ(core.currentLedMode(0.5), LedMode::OFF);

  auto d = core.onGoalResult(GoalResultStatus::SUCCEEDED, 10.0);
  EXPECT_EQ(d.state, PatrolState::DWELLING);
  EXPECT_EQ(d.led_mode, LedMode::READY_GREEN);
  EXPECT_EQ(core.currentLedMode(12.9), LedMode::READY_GREEN);

  // Higher priority safety estop overrides dwelling green with SAFETY_YELLOW
  auto estop_d = core.onSafetyEstop(true, 11.0);
  EXPECT_EQ(estop_d.state, PatrolState::PAUSED_BY_SAFETY);
  EXPECT_EQ(estop_d.led_mode, LedMode::SAFETY_YELLOW);
}

namespace
{
struct Quat
{
  double w, x, y, z;
};

Quat mulQuat(const Quat & a, const Quat & b)
{
  return {
    a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
    a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
    a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
    a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}

// Simulate upside-down mounted IMU (base pitch = pi) under arbitrary world yaw and roll tilt
Quat makeUpsideDownImuQuat(double yaw_deg, double roll_tilt_deg)
{
  constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
  const double hy = 0.5 * yaw_deg * kDegToRad;
  const double hr = 0.5 * roll_tilt_deg * kDegToRad;
  const Quat q_mount{0.0, 0.0, 1.0, 0.0};  // pitch = pi (upside down)
  const Quat q_yaw{std::cos(hy), 0.0, 0.0, std::sin(hy)};
  const Quat q_roll{std::cos(hr), std::sin(hr), 0.0, 0.0};
  return mulQuat(q_roll, mulQuat(q_yaw, q_mount));
}
}  // namespace

TEST(PatrolCoreTest, UpsideDownImuYawRotationZeroFalsePositiveAndTiltTriggersIn03Sec)
{
  PatrolConfig cfg;
  cfg.enable_stall_detection = false;
  cfg.enable_slip_detection = false;
  cfg.enable_imu_tilt_detection = true;
  cfg.imu_max_tilt_deg = 9.0;
  cfg.imu_tilt_duration_sec = 0.30;
  cfg.enable_imu_yaw_slip_detection = false;

  PatrolCore core(cfg, makeSampleWaypoints());

  // Stationary upside-down IMU before activation -> locked as reference gravity on activate
  const Quat q_flat0 = makeUpsideDownImuQuat(0.0, 0.0);
  core.onImu(q_flat0.w, q_flat0.x, q_flat0.y, q_flat0.z, 0.0, 0.5);
  core.onActivate(1.0);
  ASSERT_TRUE(core.hasImuRefGravity());

  // Full 360-deg in-place yaw rotation (including crossing +/-180 deg): must report ~0 deg tilt
  for (int deg = 0; deg <= 360; deg += 30) {
    const double t = 1.0 + deg / 180.0;
    const Quat q = makeUpsideDownImuQuat(static_cast<double>(deg), 0.0);
    core.onImu(q.w, q.x, q.y, q.z, -0.5, t);
    EXPECT_NEAR(core.lastImuTiltDeg(), 0.0, 1e-3);
    EXPECT_EQ(core.tick(t).state, PatrolState::NAVIGATING);
  }

  // Brief floor-seam bump (12 deg for 0.20s < 0.30s) followed by recovery -> zero false positive
  const Quat q_bump = makeUpsideDownImuQuat(120.0, 12.0);
  core.onImu(q_bump.w, q_bump.x, q_bump.y, q_bump.z, 0.0, 4.00);
  EXPECT_NEAR(core.lastImuTiltDeg(), 12.0, 1e-2);
  EXPECT_EQ(core.tick(4.20).state, PatrolState::NAVIGATING);
  const Quat q_recover = makeUpsideDownImuQuat(120.0, 1.0);
  core.onImu(q_recover.w, q_recover.x, q_recover.y, q_recover.z, 0.0, 4.25);
  EXPECT_EQ(core.tick(4.50).state, PatrolState::NAVIGATING);

  // Side pickup (15 deg sustained >= 0.30s) -> immediate FAULT_LOCKED
  const Quat q_lift = makeUpsideDownImuQuat(210.0, 15.0);
  core.onImu(q_lift.w, q_lift.x, q_lift.y, q_lift.z, 0.0, 5.00);
  EXPECT_EQ(core.tick(5.25).state, PatrolState::NAVIGATING);
  core.onImu(q_lift.w, q_lift.x, q_lift.y, q_lift.z, 0.0, 5.30);
  auto d = core.tick(5.30);
  EXPECT_EQ(d.state, PatrolState::FAULT_LOCKED);
  EXPECT_EQ(d.fault_reason, FaultReason::STUCK_TIMEOUT);
  EXPECT_EQ(d.alert_event, AlertEvent::STUCK_FAULT_LOCK);
  EXPECT_EQ(d.led_mode, LedMode::FAULT_STUCK_RED);
  EXPECT_TRUE(d.cancel_goal);

  // Place robot flat again and manually resume -> clears lock cleanly
  core.onImu(q_flat0.w, q_flat0.x, q_flat0.y, q_flat0.z, 0.0, 6.00);
  bool accepted = false;
  std::string msg;
  auto res = core.onUserResume(6.10, accepted, msg);
  EXPECT_TRUE(accepted);
  EXPECT_EQ(res.state, PatrolState::NAVIGATING);
  core.onImu(q_flat0.w, q_flat0.x, q_flat0.y, q_flat0.z, 0.0, 6.50);
  EXPECT_EQ(core.tick(6.50).state, PatrolState::NAVIGATING);
}

TEST(PatrolCoreTest, ImuYawRateDivergenceCatchesCornerPinSlipIn1Sec)
{
  PatrolConfig cfg;
  cfg.enable_stall_detection = false;
  cfg.enable_slip_detection = false;
  cfg.enable_imu_tilt_detection = false;
  cfg.enable_imu_yaw_slip_detection = true;
  cfg.imu_yaw_slip_duration_sec = 1.0;
  cfg.imu_yaw_slip_odom_min_rad_s = 0.30;
  cfg.imu_yaw_slip_imu_max_rad_s = 0.05;
  cfg.imu_yaw_slip_diff_rad_s = 0.35;

  PatrolCore core(cfg, makeSampleWaypoints());
  const Quat q_flat = makeUpsideDownImuQuat(0.0, 0.0);
  core.onActivate(0.0);

  // 1. Normal upside-down spin (opposite signs, matching magnitudes) -> zero false positive
  for (int i = 0; i <= 20; ++i) {
    const double t = i * 0.1;
    core.onOdomRaw(+0.80, t);
    core.onImu(q_flat.w, q_flat.x, q_flat.y, q_flat.z, -0.78, t);
    EXPECT_EQ(core.tick(t).state, PatrolState::NAVIGATING);
  }

  // 2. Transient divergence (0.5s < 1.0s) then back to consistent -> timer resets, no fault
  for (int i = 0; i < 5; ++i) {
    const double t = 3.0 + i * 0.1;
    core.onOdomRaw(+0.45, t);
    core.onImu(q_flat.w, q_flat.x, q_flat.y, q_flat.z, -0.01, t);
    EXPECT_EQ(core.tick(t).state, PatrolState::NAVIGATING);
  }
  core.onOdomRaw(+0.45, 3.6);
  core.onImu(q_flat.w, q_flat.x, q_flat.y, q_flat.z, -0.44, 3.6);
  EXPECT_EQ(core.tick(3.6).state, PatrolState::NAVIGATING);

  // 3. Corner-pinned rotational wheel slip: |odom_raw|>=0.30 & |imu|<=0.05 for 1.0s -> FAULT_LOCKED
  for (int i = 0; i <= 9; ++i) {
    const double t = 5.0 + i * 0.1;
    core.onOdomRaw(+0.35, t);
    core.onImu(q_flat.w, q_flat.x, q_flat.y, q_flat.z, -0.02, t);
    EXPECT_EQ(core.tick(t).state, PatrolState::NAVIGATING);
  }
  core.onOdomRaw(+0.35, 6.0);
  core.onImu(q_flat.w, q_flat.x, q_flat.y, q_flat.z, -0.02, 6.0);
  auto d = core.tick(6.0);
  EXPECT_EQ(d.state, PatrolState::FAULT_LOCKED);
  EXPECT_EQ(d.fault_reason, FaultReason::STUCK_TIMEOUT);
  EXPECT_EQ(d.alert_event, AlertEvent::STUCK_FAULT_LOCK);
  EXPECT_EQ(d.led_mode, LedMode::FAULT_STUCK_RED);
  EXPECT_TRUE(d.cancel_goal);

  // 4. Resume and test large magnitude divergence (|0.65 - 0.20| = 0.45 >= 0.35) for 1.0s
  bool accepted = false;
  std::string msg;
  core.onUserResume(7.0, accepted, msg);
  ASSERT_TRUE(accepted);
  for (int i = 0; i <= 10; ++i) {
    const double t = 7.5 + i * 0.1;
    core.onOdomRaw(-0.65, t);
    core.onImu(q_flat.w, q_flat.x, q_flat.y, q_flat.z, +0.20, t);
    auto td = core.tick(t);
    if (i < 10) {
      EXPECT_EQ(td.state, PatrolState::NAVIGATING);
    } else {
      EXPECT_EQ(td.state, PatrolState::FAULT_LOCKED);
      EXPECT_EQ(td.fault_reason, FaultReason::STUCK_TIMEOUT);
    }
  }
}

TEST(PatrolCoreTest, ConsecutiveBlockedWaypointsTriggerRedFaultLockAndResetOnSuccess)
{
  PatrolConfig cfg;
  cfg.max_retries = 1;
  cfg.max_consecutive_skips = 2;
  cfg.max_laps = 1;
  cfg.dwell_time_sec = 0.0;
  cfg.enable_stall_detection = false;
  cfg.enable_slip_detection = false;

  PatrolCore core(cfg, makeSampleWaypoints());  // 3 waypoints
  core.onActivate(0.0);

  // Skip wp 0 (consecutive_skips = 1) -> amber blink and move to wp 1
  core.onGoalResult(GoalResultStatus::ABORTED, 1.0);
  auto d = core.onGoalResult(GoalResultStatus::ABORTED, 2.0);
  EXPECT_EQ(d.state, PatrolState::NAVIGATING);
  EXPECT_EQ(d.goal_index, 1u);
  EXPECT_EQ(d.led_mode, LedMode::SKIP_YELLOW_BLINK);

  // Reach wp 1 -> resets consecutive skip counter and advances to wp 2
  d = core.onGoalResult(GoalResultStatus::SUCCEEDED, 5.0);
  EXPECT_EQ(d.state, PatrolState::NAVIGATING);
  EXPECT_EQ(d.goal_index, 2u);

  // Skip wp 2 (consecutive_skips = 1 again, does NOT lock yet) -> wraps to lap 2 / completed
  // Test consecutive 2 skips on a 3-waypoint patrol starting fresh
  PatrolCore core2(cfg, makeSampleWaypoints());
  core2.onActivate(0.0);
  core2.onGoalResult(GoalResultStatus::ABORTED, 1.0);
  d = core2.onGoalResult(GoalResultStatus::ABORTED, 2.0);
  EXPECT_EQ(d.state, PatrolState::NAVIGATING);
  EXPECT_EQ(d.goal_index, 1u);

  // 2nd consecutive skip on wp 1 -> immediate FAULT_LOCKED red
  core2.onGoalResult(GoalResultStatus::ABORTED, 3.0);
  d = core2.onGoalResult(GoalResultStatus::ABORTED, 4.0);
  EXPECT_EQ(d.state, PatrolState::FAULT_LOCKED);
  EXPECT_EQ(d.fault_reason, FaultReason::STUCK_TIMEOUT);
  EXPECT_EQ(d.alert_event, AlertEvent::STUCK_FAULT_LOCK);
  EXPECT_EQ(d.led_mode, LedMode::FAULT_STUCK_RED);
  EXPECT_EQ(core2.skippedCount(), 2);

  // Manual resume after clearing obstacles continues cleanly
  bool accepted = false;
  std::string msg;
  auto res = core2.onUserResume(10.0, accepted, msg);
  EXPECT_TRUE(accepted);
  EXPECT_EQ(res.state, PatrolState::NAVIGATING);
}

TEST(PatrolCoreTest, StartupAlreadyTiltedUpsideDownImuRefusesBadRefAndLocksIn03Sec)
{
  PatrolConfig cfg;
  cfg.enable_stall_detection = false;
  cfg.enable_slip_detection = false;
  cfg.enable_imu_tilt_detection = true;
  cfg.imu_max_tilt_deg = 9.0;
  cfg.imu_startup_max_tilt_deg = 12.0;
  cfg.imu_tilt_duration_sec = 0.30;
  cfg.enable_imu_yaw_slip_detection = false;

  PatrolCore core(cfg, makeSampleWaypoints());

  // Robot is already pitched/tilted 15 deg at startup (upside-down IMU)
  const Quat q_tilted = makeUpsideDownImuQuat(30.0, 15.0);
  core.onImu(q_tilted.w, q_tilted.x, q_tilted.y, q_tilted.z, 0.0, 0.5);
  core.onActivate(1.0);

  core.onImu(q_tilted.w, q_tilted.x, q_tilted.y, q_tilted.z, 0.0, 1.00);
  EXPECT_NEAR(core.lastImuTiltDeg(), 15.0, 1e-2);
  EXPECT_EQ(core.tick(1.20).state, PatrolState::NAVIGATING);

  core.onImu(q_tilted.w, q_tilted.x, q_tilted.y, q_tilted.z, 0.0, 1.30);
  auto d = core.tick(1.30);
  EXPECT_EQ(d.state, PatrolState::FAULT_LOCKED);
  EXPECT_EQ(d.fault_reason, FaultReason::STUCK_TIMEOUT);
  EXPECT_EQ(d.led_mode, LedMode::FAULT_STUCK_RED);

  // Place robot level (with 2 deg benign mounting offset) and resume -> runs cleanly
  const Quat q_level = makeUpsideDownImuQuat(30.0, 2.0);
  core.onImu(q_level.w, q_level.x, q_level.y, q_level.z, 0.0, 2.0);
  bool accepted = false;
  std::string msg;
  auto res = core.onUserResume(2.1, accepted, msg);
  EXPECT_TRUE(accepted);
  EXPECT_EQ(res.state, PatrolState::NAVIGATING);
  core.onImu(q_level.w, q_level.x, q_level.y, q_level.z, 0.0, 2.5);
  EXPECT_NEAR(core.lastImuTiltDeg(), 0.0, 1e-3);
  EXPECT_EQ(core.tick(2.5).state, PatrolState::NAVIGATING);
}

TEST(PatrolCoreTest, ImuDeadbandRotationImmunityFiltersBiasAndProtectsTrueTurn)
{
  PatrolConfig cfg;
  cfg.enable_stall_detection = true;
  cfg.stall_grace_sec = 2.0;
  cfg.stall_timeout_sec = 5.0;
  cfg.stall_min_progress_m = 0.05;
  cfg.stall_near_goal_ignore_m = 0.55;
  cfg.enable_slip_detection = false;
  cfg.enable_imu_tilt_detection = false;
  cfg.enable_imu_yaw_slip_detection = false;
  cfg.enable_imu_rotation_immunity = true;
  cfg.imu_rotation_deadband_rad_s = 0.05;
  cfg.imu_rotation_immunity_min_deg = 8.0;

  const Quat q_flat = makeUpsideDownImuQuat(0.0, 0.0);

  // 1. Stationary gyro bias (~0.01~0.04 rad/s <= 0.05 deadband) must integrate to 0 deg
  //    and MUST NOT falsely immunize a real physical stall.
  PatrolCore core_bias(cfg, makeSampleWaypoints());
  core_bias.onActivate(0.0);
  for (int i = 0; i <= 75; ++i) {
    const double t = i * 0.1;
    core_bias.onImu(q_flat.w, q_flat.x, q_flat.y, q_flat.z, 0.015, t);
    if (i % 5 == 0) {
      core_bias.onGoalFeedback(3.10, t);
    }
    auto d = core_bias.tick(t);
    if (t < 7.0) {
      EXPECT_EQ(d.state, PatrolState::NAVIGATING);
    } else if (t >= 7.1) {
      EXPECT_NEAR(core_bias.imuWindowYawDeg(t), 0.0, 1e-6);
      EXPECT_EQ(d.state, PatrolState::FAULT_LOCKED);
      EXPECT_EQ(d.fault_reason, FaultReason::STUCK_TIMEOUT);
      break;
    }
  }

  // 2. Real in-place turn (|wz|=0.25 rad/s) facing featureless wall (flat distance_remaining)
  //    integrates >= 8.0 deg and cleanly immunizes isStalled(); after stopping >5s, stall resumes.
  PatrolCore core_turn(cfg, makeSampleWaypoints());
  core_turn.onActivate(0.0);
  for (int i = 0; i <= 100; ++i) {
    const double t = i * 0.1;
    core_turn.onImu(q_flat.w, q_flat.x, q_flat.y, q_flat.z, -0.25, t);
    if (i % 5 == 0) {
      core_turn.onGoalFeedback(3.10, t);
    }
    EXPECT_EQ(core_turn.tick(t).state, PatrolState::NAVIGATING) << "False stall at t=" << t;
  }
  EXPECT_GT(core_turn.imuWindowYawDeg(10.0), 60.0);

  // Stop rotating from t=10.1s onward -> after 5s window expires (~15.2s), stall lock triggers
  bool locked_after_stop = false;
  for (int i = 101; i <= 160; ++i) {
    const double t = i * 0.1;
    core_turn.onImu(q_flat.w, q_flat.x, q_flat.y, q_flat.z, 0.01, t);
    if (i % 5 == 0) {
      core_turn.onGoalFeedback(3.10, t);
    }
    auto d = core_turn.tick(t);
    if (d.state == PatrolState::FAULT_LOCKED) {
      locked_after_stop = true;
      EXPECT_GE(t, 14.5);
      EXPECT_EQ(d.fault_reason, FaultReason::STUCK_TIMEOUT);
      break;
    }
  }
  EXPECT_TRUE(locked_after_stop);

  // 3. Back-and-forth oscillation (+0.30 / -0.30 rad/s every 0.2s) while stuck against a corner:
  //    signed net rotation cancels to ~0 deg -> MUST NOT falsely immunize stall lock.
  PatrolCore core_wiggle(cfg, makeSampleWaypoints());
  core_wiggle.onActivate(0.0);
  bool locked_during_wiggle = false;
  for (int i = 0; i <= 80; ++i) {
    const double t = i * 0.1;
    const double wz = ((i / 2) % 2 == 0) ? +0.30 : -0.30;
    core_wiggle.onImu(q_flat.w, q_flat.x, q_flat.y, q_flat.z, wz, t);
    if (i % 5 == 0) {
      core_wiggle.onGoalFeedback(3.10, t);
    }
    auto d = core_wiggle.tick(t);
    if (d.state == PatrolState::FAULT_LOCKED) {
      locked_during_wiggle = true;
      EXPECT_LT(core_wiggle.imuWindowYawDeg(t), 8.0);
      EXPECT_EQ(d.fault_reason, FaultReason::STUCK_TIMEOUT);
      break;
    }
  }
  EXPECT_TRUE(locked_during_wiggle);
}

TEST(PatrolCoreTest, MapPoseTfDisplacementStallIgnoresReplanJitterAndCatchesPhysicalBlock)
{
  PatrolConfig cfg;
  cfg.enable_stall_detection = true;
  cfg.stall_grace_sec = 1.5;
  cfg.stall_timeout_sec = 5.0;
  cfg.stall_min_progress_m = 0.05;
  cfg.stall_near_goal_ignore_m = 0.55;
  cfg.plan_blocked_timeout_sec = 10.0;
  cfg.enable_slip_detection = false;
  cfg.enable_imu_tilt_detection = false;
  cfg.enable_imu_yaw_slip_detection = false;
  cfg.enable_imu_rotation_immunity = false;

  // 1. Detour around obstacle: distance_remaining increases due to replanning (2.0 -> 2.8m),
  //    but real TF (map -> base_footprint) moves steadily -> ZERO false stall!
  PatrolCore core_detour(cfg, makeSampleWaypoints());
  core_detour.onActivate(0.0);
  for (int i = 0; i <= 80; ++i) {
    const double t = i * 0.1;
    core_detour.onMapPose(0.05 * t, 0.03 * t, t);  // ~0.058 m/s => ~0.29 m per 5s window
    if (i % 5 == 0) {
      core_detour.onGoalFeedback(2.0 + 0.1 * t, t);  // distance_remaining gets WORSE
    }
    EXPECT_EQ(core_detour.tick(t).state, PatrolState::NAVIGATING) << "False stall at t=" << t;
  }

  // 2. Physical block: TF map pose stays stationary (< 0.05m) even while distance_remaining
  //    oscillates/drops slightly due to planner jitter -> triggers FAULT_LOCKED at grace+5.0s!
  PatrolCore core_block(cfg, makeSampleWaypoints());
  core_block.onActivate(0.0);
  bool locked = false;
  for (int i = 0; i <= 75; ++i) {
    const double t = i * 0.1;
    core_block.onMapPose(1.00 + 0.005 * std::sin(t), 0.50, t);
    if (i % 5 == 0) {
      core_block.onGoalFeedback(2.50 - 0.02 * t, t);  // misleadingly decreasing feedback
    }
    auto d = core_block.tick(t);
    if (d.state == PatrolState::FAULT_LOCKED) {
      locked = true;
      EXPECT_GE(t, 6.4);
      EXPECT_EQ(d.fault_reason, FaultReason::STUCK_TIMEOUT);
      break;
    }
  }
  EXPECT_TRUE(locked);

  // 3. Planner failure (dist_m = 0.00 m) with stationary TF still does NOT hijack into FAULT_LOCKED
  PatrolCore core_zero(cfg, makeSampleWaypoints());
  core_zero.onActivate(0.0);
  for (int i = 0; i <= 80; ++i) {
    const double t = i * 0.1;
    core_zero.onMapPose(0.0, 0.0, t);
    if (i % 5 == 0) {
      core_zero.onGoalFeedback(0.0, t);
    }
    EXPECT_EQ(core_zero.tick(t).state, PatrolState::NAVIGATING);
  }
}

}  // namespace
}  // namespace patrol_scheduler

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
