#ifndef PATROL_SCHEDULER__PATROL_CORE_HPP_
#define PATROL_SCHEDULER__PATROL_CORE_HPP_

#include <array>
#include <cstddef>
#include <deque>
#include <string>
#include <utility>
#include <vector>

namespace patrol_scheduler
{

constexpr std::size_t kScanAngularBins = 180;

struct Waypoint
{
  std::string name;
  double x{0.0};
  double y{0.0};
  double yaw_deg{0.0};
  bool detect_color{false};
};

struct PatrolConfig
{
  bool loop_patrol{false};
  // Number of patrol laps: 1 = single pass (default), >1 = exact lap count, 0 = infinite loop
  int max_laps{1};
  double goal_timeout_sec{45.0};
  int max_retries{2};
  int max_consecutive_skips{2};
  double dwell_time_sec{2.0};
  double feedback_log_interval_sec{1.0};
  bool auto_resume_after_estop{true};
  double estop_resume_delay_sec{1.0};

  // Stall protection (sliding-window net-progress check; ignores initial Nav2 stale feedback)
  bool enable_stall_detection{true};
  double stall_timeout_sec{5.0};
  double stall_min_progress_m{0.05};
  double stall_grace_sec{2.5};
  double stall_near_goal_ignore_m{0.55};
  // Fast retry/skip when Nav2 planner keeps emitting 0.00 m (blocked goal) instead of backing up forever
  double plan_blocked_timeout_sec{10.0};

  // Wheel-slip / airborne-spin detection (/scan stillness vs /odom cumulative travel)
  bool enable_slip_detection{true};
  double slip_timeout_sec{3.5};
  double slip_min_odom_dist_m{0.25};
  double slip_min_odom_yaw_rad{0.70};
  double slip_max_scan_delta_m{0.08};
  double slip_scan_percentile{0.94};
  int slip_min_valid_bins{20};

  // Layer 1 (0.3s): IMU relative tilt detection (/imu/data, yaw-invariant & upside-down safe)
  bool enable_imu_tilt_detection{true};
  double imu_max_tilt_deg{9.0};
  double imu_startup_max_tilt_deg{12.0};
  double imu_tilt_duration_sec{0.30};

  // Layer 2 (1.0s): /odom_raw vs /imu/data angular-velocity divergence (rotational wheel-slip)
  bool enable_imu_yaw_slip_detection{true};
  double imu_yaw_slip_duration_sec{1.0};
  double imu_yaw_slip_odom_min_rad_s{0.30};
  double imu_yaw_slip_imu_max_rad_s{0.05};
  double imu_yaw_slip_diff_rad_s{0.35};

  // Bug #10: IMU real-rotation stall immunity (deadband filters ~0.01 rad/s stationary gyro bias)
  bool enable_imu_rotation_immunity{true};
  double imu_rotation_deadband_rad_s{0.05};
  double imu_rotation_immunity_min_deg{8.0};

  // Circuit breaker for repeated safety E-Stop / lidar dropouts
  int max_estop_trips_in_window{3};
  double estop_window_sec{60.0};

  // Visual alert settings
  double yellow_alert_hold_sec{3.0};
  double voice_ack_hold_sec{0.40};
};

enum class PatrolState
{
  IDLE,
  NAVIGATING,
  DWELLING,
  PAUSED_BY_USER,
  PAUSED_BY_SAFETY,
  RESUME_WAIT,
  COMPLETED,
  FAULT_LOCKED
};

enum class FaultReason
{
  NONE,
  STUCK_TIMEOUT,
  FREQUENT_ESTOP
};

enum class LedMode
{
  OFF,
  READY_GREEN,
  SKIP_YELLOW_BLINK,
  VOICE_ACK_WHITE,
  PAUSE_BLUE,
  SAFETY_YELLOW,
  DRIFT_PURPLE,
  FAULT_STUCK_RED,
  FAULT_ESTOP_RED_BLINK
};

enum class GoalResultStatus
{
  SUCCEEDED,
  ABORTED,
  CANCELED,
  UNKNOWN
};

enum class AlertEvent
{
  NONE,
  WAYPOINT_REACHED,
  WAYPOINT_BLOCKED_SKIP,
  STUCK_FAULT_LOCK,
  FREQUENT_ESTOP_LOCK
};

struct PatrolDecision
{
  PatrolState state{PatrolState::IDLE};
  PatrolState previous_state{PatrolState::IDLE};
  FaultReason fault_reason{FaultReason::NONE};
  LedMode led_mode{LedMode::OFF};

  bool send_goal{false};
  bool cancel_goal{false};
  std::size_t goal_index{0};

  AlertEvent alert_event{AlertEvent::NONE};
  std::string event_message;
};

struct WaypointValidationResult
{
  bool valid{false};
  std::string error_message;
  std::vector<Waypoint> waypoints;
};

/// Build and validate waypoints from ROS 2 flat parameter arrays.
WaypointValidationResult buildWaypoints(
  const std::vector<std::string> & names,
  const std::vector<double> & xs,
  const std::vector<double> & ys,
  const std::vector<double> & yaw_degs,
  const std::vector<bool> & detect_colors = {});

/// Resample a raw LaserScan into fixed angular bins (median valid range per bin, -1.0 if empty).
std::array<double, kScanAngularBins> binLaserScan(
  const std::vector<float> & ranges,
  double angle_min,
  double angle_increment,
  double range_min,
  double range_max);

/// Compute percentile of absolute range differences across overlapping valid bins (-1.0 if too few).
double computeScanDeltaPercentile(
  const std::array<double, kScanAngularBins> & ref_bins,
  const std::array<double, kScanAngularBins> & cur_bins,
  double percentile = 0.94,
  int min_valid_bins = 20);

/// Extract body-frame unit gravity vector R(q)^T * [0, 0, 1] from quaternion (yaw-invariant).
bool quaternionToGravityBody(
  double qw, double qx, double qy, double qz,
  std::array<double, 3> & out_gravity);

/// Compute relative tilt angle (degrees) between two body-frame unit gravity vectors.
double computeRelativeTiltDeg(
  const std::array<double, 3> & ref_gravity,
  const std::array<double, 3> & cur_gravity);

std::string stateToString(PatrolState state);
std::string faultReasonToString(FaultReason reason);
std::string ledModeToString(LedMode mode);

/// Map a waypoint index/name to a /voice/speak key (e.g., go_p1..go_p4, go_home), or "" if unmapped.
std::string waypointSpeakKey(std::size_t index, const std::vector<Waypoint> & waypoints);

/// Map a /voice/event command ("cmd:go_p1".."cmd:go_p4", "cmd:go_home") to waypoint index.
bool resolveVoiceWaypointIndex(
  const std::string & event_name,
  const std::vector<Waypoint> & waypoints,
  std::size_t & out_index);

/// Map /vision/detect_color Trigger.Response.message (first token) to /voice/speak key, or "" if unknown.
std::string colorResultToVoiceSpeakKey(const std::string & message);

class PatrolCore
{
public:
  PatrolCore(const PatrolConfig & config, std::vector<Waypoint> waypoints);

  const PatrolConfig & config() const { return config_; }
  const std::vector<Waypoint> & waypoints() const { return waypoints_; }

  PatrolState state() const { return state_; }
  FaultReason faultReason() const { return fault_reason_; }
  std::size_t currentIndex() const { return current_index_; }
  int retryCount() const { return retry_count_; }
  int lapCount() const { return lap_count_; }
  int completedCount() const { return completed_count_; }
  int skippedCount() const { return skipped_count_; }
  bool isEstopActive() const { return estop_active_; }
  std::size_t recentEstopTrips() const { return estop_trip_timestamps_.size(); }
  double lastDistanceRemaining() const { return last_distance_remaining_; }
  double goalElapsedSec(double now_sec) const;
  LedMode currentLedMode(double now_sec) const;

  PatrolDecision onActivate(double now_sec);
  PatrolDecision onDeactivate(double now_sec);

  PatrolDecision onGoalRejected(double now_sec);
  PatrolDecision onGoalFeedback(double distance_remaining_m, double now_sec);
  PatrolDecision onGoalResult(GoalResultStatus result, double now_sec);

  void onOdometry(double x_m, double y_m, double yaw_rad, double now_sec);
  void onMapPose(double x_m, double y_m, double now_sec);
  void onOdomRaw(double angular_vel_z, double now_sec);
  void onImu(
    double qw, double qx, double qy, double qz,
    double angular_vel_z, double now_sec);
  void onLaserScan(const std::array<double, kScanAngularBins> & binned_ranges, double now_sec);
  double lastScanDeltaP80() const { return last_scan_delta_p80_; }
  double slipOdomDistM() const;
  double slipOdomYawRad() const;
  double lastImuTiltDeg() const { return last_imu_tilt_deg_; }
  bool hasImuRefGravity() const { return has_imu_ref_gravity_; }
  double imuWindowYawDeg(double now_sec) const;

  PatrolDecision onSafetyEstop(bool estop_active, double now_sec);
  void onSafetyState(const std::string & safety_state);
  bool isSafetyDriftHold() const { return safety_drift_hold_; }
  bool voiceSingleGoalMode() const { return voice_single_goal_mode_; }
  PatrolDecision onUserPause(double now_sec);
  PatrolDecision onUserResume(double now_sec, bool & accepted, std::string & message);
  PatrolDecision onVoiceGoToWaypoint(
    std::size_t target_index, double now_sec, bool & accepted, std::string & message);
  PatrolDecision onVoiceStop(double now_sec, bool & accepted, std::string & message);
  PatrolDecision onVoiceWakeup(double now_sec);

  PatrolDecision tick(double now_sec);

private:
  PatrolDecision makeBaseDecision(PatrolState prev_state, double now_sec) const;
  void beginNavigatingCurrent(double now_sec, PatrolDecision & decision);
  void handleWaypointFailure(double now_sec, const std::string & reason, PatrolDecision & decision);
  void advanceWaypointOrFinish(double now_sec, PatrolDecision & decision);
  void pruneEstopWindow(double now_sec);
  void resetStallTracker(double now_sec);
  void lockImuRefGravity();
  void updateImuYawSlipTracker(double now_sec);
  bool isImuTilted(double now_sec) const;
  bool isImuYawSlipping(double now_sec) const;
  bool isStalled(double now_sec);
  bool isSlipping(double now_sec) const;
  void enterFaultLock(
    FaultReason reason, AlertEvent alert, double now_sec,
    const std::string & msg, bool cancel_active_goal, PatrolDecision & decision);

  PatrolConfig config_;
  std::vector<Waypoint> waypoints_;

  PatrolState state_{PatrolState::IDLE};
  FaultReason fault_reason_{FaultReason::NONE};
  std::size_t current_index_{0};
  int retry_count_{0};
  int lap_count_{0};
  int completed_count_{0};
  int skipped_count_{0};
  int consecutive_skipped_count_{0};

  bool estop_active_{false};
  bool safety_drift_hold_{false};
  bool safety_fault_active_{false};
  bool voice_single_goal_mode_{false};
  std::deque<double> estop_trip_timestamps_;

  double goal_sent_time_sec_{0.0};
  double dwell_start_time_sec_{0.0};
  double resume_ready_time_sec_{0.0};
  double yellow_alert_until_sec_{-1.0};
  double voice_ack_until_sec_{-1.0};

  // Sliding-window stall tracker (post-grace period only)
  struct MapPoseSample
  {
    double t{0.0};
    double x{0.0};
    double y{0.0};
  };
  std::deque<std::pair<double, double>> progress_samples_;
  std::deque<MapPoseSample> map_pose_samples_;
  double last_map_pose_time_sec_{-1.0};
  double last_distance_remaining_{-1.0};
  double last_feedback_time_sec_{0.0};
  double zero_plan_since_sec_{-1.0};

  // Wheel-slip / airborne-spin tracker (/scan stillness vs /odom cumulative motion)
  bool has_odom_{false};
  double prev_odom_x_{0.0};
  double prev_odom_y_{0.0};
  double prev_odom_yaw_{0.0};
  double cumulative_odom_dist_m_{0.0};
  double cumulative_odom_yaw_rad_{0.0};

  bool has_slip_anchor_{false};
  double slip_anchor_time_sec_{0.0};
  double slip_anchor_odom_dist_m_{0.0};
  double slip_anchor_odom_yaw_rad_{0.0};
  std::array<double, kScanAngularBins> slip_anchor_scan_{};
  double last_scan_time_sec_{-1.0};
  double last_scan_delta_p80_{-1.0};

  // Layer 1 & Layer 2 IMU tilt + angular-velocity divergence trackers
  bool has_latest_imu_gravity_{false};
  std::array<double, 3> latest_imu_gravity_{0.0, 0.0, 1.0};
  bool has_imu_ref_gravity_{false};
  std::array<double, 3> imu_ref_gravity_{0.0, 0.0, 1.0};
  double last_imu_time_sec_{-1.0};
  double last_imu_tilt_deg_{0.0};
  double imu_tilt_since_sec_{-1.0};

  double last_imu_wz_{0.0};
  double last_imu_wz_time_sec_{-1.0};
  double last_odom_raw_wz_{0.0};
  double last_odom_raw_time_sec_{-1.0};
  double imu_yaw_slip_since_sec_{-1.0};

  // Sliding-window deadband-filtered IMU real rotation tracker (for Bug #10 stall immunity)
  std::deque<std::pair<double, double>> imu_yaw_samples_;
  double last_imu_yaw_int_time_sec_{-1.0};
};

}  // namespace patrol_scheduler

#endif  // PATROL_SCHEDULER__PATROL_CORE_HPP_
