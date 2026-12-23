#include "patrol_scheduler/patrol_core.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace patrol_scheduler
{

namespace
{
constexpr double kPi = 3.14159265358979323846;

double normalizeAngleRad(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

bool isOriginWaypointName(const std::string & name)
{
  std::string lower;
  lower.reserve(name.size());
  for (unsigned char c : name) {
    lower.push_back(static_cast<char>(std::tolower(c)));
  }
  return lower.find("origin") != std::string::npos || lower.find("home") != std::string::npos;
}
}  // namespace

WaypointValidationResult buildWaypoints(
  const std::vector<std::string> & names,
  const std::vector<double> & xs,
  const std::vector<double> & ys,
  const std::vector<double> & yaw_degs,
  const std::vector<bool> & detect_colors)
{
  WaypointValidationResult result;

  if (xs.empty()) {
    result.error_message = "Waypoint list is empty (waypoint_x has 0 elements).";
    return result;
  }

  if (names.size() != xs.size() || ys.size() != xs.size() || yaw_degs.size() != xs.size()) {
    std::ostringstream oss;
    oss << "Waypoint array lengths mismatch: names=" << names.size()
        << ", x=" << xs.size()
        << ", y=" << ys.size()
        << ", yaw_deg=" << yaw_degs.size() << ".";
    result.error_message = oss.str();
    return result;
  }

  if (!detect_colors.empty() && detect_colors.size() != xs.size()) {
    std::ostringstream oss;
    oss << "waypoint_detect_color length mismatch: detect_color=" << detect_colors.size()
        << ", expected=" << xs.size() << ".";
    result.error_message = oss.str();
    return result;
  }

  result.waypoints.reserve(xs.size());
  for (std::size_t i = 0; i < xs.size(); ++i) {
    if (!std::isfinite(xs[i]) || !std::isfinite(ys[i]) || !std::isfinite(yaw_degs[i])) {
      std::ostringstream oss;
      oss << "Waypoint index " << i << " contains non-finite coordinate or yaw.";
      result.error_message = oss.str();
      result.waypoints.clear();
      return result;
    }

    Waypoint wp;
    wp.name = names[i].empty() ? ("wp_" + std::to_string(i + 1)) : names[i];
    wp.x = xs[i];
    wp.y = ys[i];
    wp.yaw_deg = yaw_degs[i];
    wp.detect_color = !detect_colors.empty() ? detect_colors[i] : false;
    result.waypoints.push_back(std::move(wp));
  }

  result.valid = true;
  return result;
}

std::string colorResultToVoiceSpeakKey(const std::string & message)
{
  std::istringstream iss(message);
  std::string first;
  if (!(iss >> first)) {
    return "";
  }
  std::string lower;
  lower.reserve(first.size());
  for (unsigned char c : first) {
    lower.push_back(static_cast<char>(std::tolower(c)));
  }
  if (lower == "red") {
    return "detected_red";
  }
  if (lower == "green") {
    return "detected_green";
  }
  if (lower == "blue") {
    return "detected_blue";
  }
  if (lower == "yellow") {
    return "detected_yellow";
  }
  return "";
}

std::array<double, kScanAngularBins> binLaserScan(
  const std::vector<float> & ranges,
  double angle_min,
  double angle_increment,
  double range_min,
  double range_max)
{
  std::array<double, kScanAngularBins> binned;
  binned.fill(-1.0);
  if (ranges.empty() || !std::isfinite(angle_min) || !std::isfinite(angle_increment) ||
    std::abs(angle_increment) < 1e-9)
  {
    return binned;
  }

  const double min_r = std::max(0.05, std::isfinite(range_min) ? range_min : 0.05);
  const double max_r = (std::isfinite(range_max) && range_max > min_r) ? range_max : 30.0;
  constexpr double kTwoPi = 2.0 * kPi;

  std::array<std::vector<double>, kScanAngularBins> buckets;
  for (std::size_t i = 0; i < ranges.size(); ++i) {
    const double r = static_cast<double>(ranges[i]);
    if (!std::isfinite(r) || r < min_r || r > max_r) {
      continue;
    }
    const double angle = angle_min + static_cast<double>(i) * angle_increment;
    double wrapped = std::fmod(angle + kPi, kTwoPi);
    if (wrapped < 0.0) {
      wrapped += kTwoPi;
    }
    std::size_t bin = static_cast<std::size_t>((wrapped / kTwoPi) * kScanAngularBins);
    if (bin >= kScanAngularBins) {
      bin = kScanAngularBins - 1;
    }
    buckets[bin].push_back(r);
  }

  for (std::size_t b = 0; b < kScanAngularBins; ++b) {
    auto & vals = buckets[b];
    if (vals.empty()) {
      continue;
    }
    const std::size_t mid = vals.size() / 2;
    std::nth_element(vals.begin(), vals.begin() + static_cast<std::ptrdiff_t>(mid), vals.end());
    binned[b] = vals[mid];
  }
  return binned;
}

double computeScanDeltaPercentile(
  const std::array<double, kScanAngularBins> & ref_bins,
  const std::array<double, kScanAngularBins> & cur_bins,
  double percentile,
  int min_valid_bins)
{
  std::vector<double> diffs;
  diffs.reserve(kScanAngularBins);
  for (std::size_t b = 0; b < kScanAngularBins; ++b) {
    if (ref_bins[b] > 0.0 && cur_bins[b] > 0.0) {
      diffs.push_back(std::abs(cur_bins[b] - ref_bins[b]));
    }
  }
  if (static_cast<int>(diffs.size()) < std::max(1, min_valid_bins)) {
    return -1.0;
  }
  const double clamped_p = std::clamp(percentile, 0.0, 1.0);
  const std::size_t idx =
    static_cast<std::size_t>(std::floor(clamped_p * static_cast<double>(diffs.size() - 1)));
  std::nth_element(diffs.begin(), diffs.begin() + static_cast<std::ptrdiff_t>(idx), diffs.end());
  return diffs[idx];
}

bool quaternionToGravityBody(
  double qw, double qx, double qy, double qz,
  std::array<double, 3> & out_gravity)
{
  if (!std::isfinite(qw) || !std::isfinite(qx) || !std::isfinite(qy) || !std::isfinite(qz)) {
    return false;
  }
  const double norm = std::sqrt(qw * qw + qx * qx + qy * qy + qz * qz);
  if (!std::isfinite(norm) || norm < 1e-6) {
    return false;
  }
  const double w = qw / norm;
  const double x = qx / norm;
  const double y = qy / norm;
  const double z = qz / norm;

  // World +Z unit vector rotated into sensor/body frame: R(q)^T * [0, 0, 1]^T
  // Strictly invariant to world-Z yaw rotation and immune to upside-down (pitch=pi) mounting.
  out_gravity[0] = 2.0 * (x * z - w * y);
  out_gravity[1] = 2.0 * (y * z + w * x);
  out_gravity[2] = 1.0 - 2.0 * (x * x + y * y);
  return true;
}

double computeRelativeTiltDeg(
  const std::array<double, 3> & ref_gravity,
  const std::array<double, 3> & cur_gravity)
{
  const double dot =
    ref_gravity[0] * cur_gravity[0] +
    ref_gravity[1] * cur_gravity[1] +
    ref_gravity[2] * cur_gravity[2];
  const double clamped = std::clamp(dot, -1.0, 1.0);
  return std::acos(clamped) * (180.0 / kPi);
}

std::string stateToString(PatrolState state)
{
  switch (state) {
    case PatrolState::IDLE:
      return "IDLE";
    case PatrolState::NAVIGATING:
      return "NAVIGATING";
    case PatrolState::DWELLING:
      return "DWELLING";
    case PatrolState::PAUSED_BY_USER:
      return "PAUSED_BY_USER";
    case PatrolState::PAUSED_BY_SAFETY:
      return "PAUSED_BY_SAFETY";
    case PatrolState::RESUME_WAIT:
      return "RESUME_WAIT";
    case PatrolState::COMPLETED:
      return "COMPLETED";
    case PatrolState::FAULT_LOCKED:
      return "FAULT_LOCKED";
  }
  return "UNKNOWN";
}

std::string faultReasonToString(FaultReason reason)
{
  switch (reason) {
    case FaultReason::NONE:
      return "none";
    case FaultReason::STUCK_TIMEOUT:
      return "stuck_timeout";
    case FaultReason::FREQUENT_ESTOP:
      return "frequent_estop";
  }
  return "unknown";
}

std::string ledModeToString(LedMode mode)
{
  switch (mode) {
    case LedMode::OFF:
      return "off";
    case LedMode::READY_GREEN:
      return "ready_green";
    case LedMode::SKIP_YELLOW_BLINK:
      return "skip_yellow_blink";
    case LedMode::VOICE_ACK_WHITE:
      return "voice_ack_white";
    case LedMode::PAUSE_BLUE:
      return "pause_blue";
    case LedMode::SAFETY_YELLOW:
      return "safety_yellow";
    case LedMode::DRIFT_PURPLE:
      return "drift_purple";
    case LedMode::FAULT_STUCK_RED:
      return "fault_stuck_red";
    case LedMode::FAULT_ESTOP_RED_BLINK:
      return "fault_estop_red_blink";
  }
  return "off";
}

std::string waypointSpeakKey(std::size_t index, const std::vector<Waypoint> & waypoints)
{
  if (index >= waypoints.size()) {
    return "";
  }
  if (isOriginWaypointName(waypoints[index].name)) {
    return "go_home";
  }
  if (index < 4) {
    return "go_p" + std::to_string(index + 1);
  }
  return "";
}

bool resolveVoiceWaypointIndex(
  const std::string & event_name,
  const std::vector<Waypoint> & waypoints,
  std::size_t & out_index)
{
  if (waypoints.empty()) {
    return false;
  }
  if (event_name == "cmd:go_p1") {
    out_index = 0;
  } else if (event_name == "cmd:go_p2") {
    out_index = 1;
  } else if (event_name == "cmd:go_p3") {
    out_index = 2;
  } else if (event_name == "cmd:go_p4") {
    out_index = 3;
  } else if (event_name == "cmd:go_home") {
    for (std::size_t i = 0; i < waypoints.size(); ++i) {
      if (isOriginWaypointName(waypoints[i].name)) {
        out_index = i;
        return true;
      }
    }
    out_index = waypoints.size() - 1;
    return true;
  } else {
    return false;
  }
  return out_index < waypoints.size();
}

PatrolCore::PatrolCore(const PatrolConfig & config, std::vector<Waypoint> waypoints)
: config_(config), waypoints_(std::move(waypoints))
{
}

double PatrolCore::goalElapsedSec(double now_sec) const
{
  if (state_ != PatrolState::NAVIGATING) {
    return 0.0;
  }
  return std::max(0.0, now_sec - goal_sent_time_sec_);
}

LedMode PatrolCore::currentLedMode(double now_sec) const
{
  // P1: FAULT_LOCKED (highest priority, first-latch)
  if (state_ == PatrolState::FAULT_LOCKED) {
    if (fault_reason_ == FaultReason::FREQUENT_ESTOP) {
      return LedMode::FAULT_ESTOP_RED_BLINK;
    }
    return LedMode::FAULT_STUCK_RED;
  }
  // P2: DRIFT_HOLD from safety_watchdog
  if (safety_drift_hold_) {
    return LedMode::DRIFT_PURPLE;
  }
  // P3: Temporary safety E-Stop / recovering
  if (safety_fault_active_ ||
    state_ == PatrolState::PAUSED_BY_SAFETY ||
    state_ == PatrolState::RESUME_WAIT)
  {
    return LedMode::SAFETY_YELLOW;
  }
  // P4: Manual pause by user
  if (state_ == PatrolState::PAUSED_BY_USER) {
    return LedMode::PAUSE_BLUE;
  }
  // P5: Transient waypoint blocked skip blink / VOICE_ACK cold-white flash (never overrides P1~P4)
  if (yellow_alert_until_sec_ >= 0.0 && now_sec < yellow_alert_until_sec_) {
    return LedMode::SKIP_YELLOW_BLINK;
  }
  if (voice_ack_until_sec_ >= 0.0 && now_sec < voice_ack_until_sec_) {
    return LedMode::VOICE_ACK_WHITE;
  }
  // P5.5: Arrived at waypoint & dwelling -> solid pure green for dwell duration
  if (state_ == PatrolState::DWELLING) {
    return LedMode::READY_GREEN;
  }
  // P6: Normal navigating / completed / idle
  return LedMode::OFF;
}

PatrolDecision PatrolCore::makeBaseDecision(PatrolState prev_state, double now_sec) const
{
  PatrolDecision d;
  d.state = state_;
  d.previous_state = prev_state;
  d.fault_reason = fault_reason_;
  d.led_mode = currentLedMode(now_sec);
  return d;
}

void PatrolCore::resetStallTracker(double now_sec)
{
  progress_samples_.clear();
  map_pose_samples_.clear();
  last_map_pose_time_sec_ = -1.0;
  last_distance_remaining_ = -1.0;
  last_feedback_time_sec_ = now_sec;
  zero_plan_since_sec_ = -1.0;

  has_slip_anchor_ = false;
  slip_anchor_time_sec_ = now_sec;
  slip_anchor_odom_dist_m_ = cumulative_odom_dist_m_;
  slip_anchor_odom_yaw_rad_ = cumulative_odom_yaw_rad_;
  slip_anchor_scan_.fill(-1.0);
  last_scan_delta_p80_ = -1.0;

  imu_tilt_since_sec_ = -1.0;
  imu_yaw_slip_since_sec_ = -1.0;
  imu_yaw_samples_.clear();
  last_imu_yaw_int_time_sec_ = -1.0;
}

void PatrolCore::lockImuRefGravity()
{
  if (has_latest_imu_gravity_) {
    const double abs_gz = std::clamp(std::abs(latest_imu_gravity_[2]), 0.0, 1.0);
    const double startup_level_tilt_deg = std::acos(abs_gz) * (180.0 / kPi);
    if (config_.imu_startup_max_tilt_deg > 0.0 &&
      startup_level_tilt_deg >= config_.imu_startup_max_tilt_deg)
    {
      // Robot is already visibly tilted/pitched at startup (e.g. lidar pointing into floor):
      // refuse to accept the tilted pose as reference; fall back to ideal level gravity
      // (preserving upright/upside-down sign of g_z) so Layer 1 catches it within 0.3s.
      imu_ref_gravity_ = {0.0, 0.0, latest_imu_gravity_[2] >= 0.0 ? 1.0 : -1.0};
    } else {
      imu_ref_gravity_ = latest_imu_gravity_;
    }
    has_imu_ref_gravity_ = true;
  } else {
    has_imu_ref_gravity_ = false;
  }
  last_imu_tilt_deg_ = 0.0;
  imu_tilt_since_sec_ = -1.0;
}

void PatrolCore::updateImuYawSlipTracker(double now_sec)
{
  if (state_ != PatrolState::NAVIGATING || !config_.enable_imu_yaw_slip_detection) {
    imu_yaw_slip_since_sec_ = -1.0;
    return;
  }
  if (last_odom_raw_time_sec_ < 0.0 || last_imu_wz_time_sec_ < 0.0 ||
    (now_sec - last_odom_raw_time_sec_) > 1.0 || (now_sec - last_imu_wz_time_sec_) > 1.0)
  {
    imu_yaw_slip_since_sec_ = -1.0;
    return;
  }

  // Compare magnitudes directly so upside-down IMU Z-axis sign inversion is automatically handled
  const double abs_odom_wz = std::abs(last_odom_raw_wz_);
  const double abs_imu_wz = std::abs(last_imu_wz_);
  const double wz_diff = std::abs(abs_odom_wz - abs_imu_wz);

  const bool wheel_spin_imu_still =
    (config_.imu_yaw_slip_odom_min_rad_s > 0.0 &&
     abs_odom_wz >= config_.imu_yaw_slip_odom_min_rad_s &&
     abs_imu_wz <= config_.imu_yaw_slip_imu_max_rad_s);
  const bool large_divergence =
    (config_.imu_yaw_slip_diff_rad_s > 0.0 && wz_diff >= config_.imu_yaw_slip_diff_rad_s);

  if (wheel_spin_imu_still || large_divergence) {
    if (imu_yaw_slip_since_sec_ < 0.0) {
      imu_yaw_slip_since_sec_ = now_sec;
    }
  } else {
    imu_yaw_slip_since_sec_ = -1.0;
  }
}

bool PatrolCore::isImuTilted(double now_sec) const
{
  if (!config_.enable_imu_tilt_detection ||
    config_.imu_max_tilt_deg <= 0.0 ||
    config_.imu_tilt_duration_sec <= 0.0)
  {
    return false;
  }
  if (!has_imu_ref_gravity_ || last_imu_time_sec_ < 0.0 || (now_sec - last_imu_time_sec_) > 1.5) {
    return false;
  }
  return imu_tilt_since_sec_ >= 0.0 &&
         ((now_sec - imu_tilt_since_sec_) + 1e-9) >= config_.imu_tilt_duration_sec;
}

bool PatrolCore::isImuYawSlipping(double now_sec) const
{
  if (!config_.enable_imu_yaw_slip_detection || config_.imu_yaw_slip_duration_sec <= 0.0) {
    return false;
  }
  if (last_odom_raw_time_sec_ < 0.0 || last_imu_wz_time_sec_ < 0.0 ||
    (now_sec - last_odom_raw_time_sec_) > 1.0 || (now_sec - last_imu_wz_time_sec_) > 1.0)
  {
    return false;
  }
  return imu_yaw_slip_since_sec_ >= 0.0 &&
         ((now_sec - imu_yaw_slip_since_sec_) + 1e-9) >= config_.imu_yaw_slip_duration_sec;
}

double PatrolCore::imuWindowYawDeg(double now_sec) const
{
  const double cutoff = now_sec - std::max(0.0, config_.stall_timeout_sec);
  double signed_total_deg = 0.0;
  for (const auto & sample : imu_yaw_samples_) {
    if (sample.first >= cutoff) {
      signed_total_deg += sample.second;
    }
  }
  return std::abs(signed_total_deg);
}

double PatrolCore::slipOdomDistM() const
{
  if (!has_slip_anchor_) {
    return 0.0;
  }
  return std::max(0.0, cumulative_odom_dist_m_ - slip_anchor_odom_dist_m_);
}

double PatrolCore::slipOdomYawRad() const
{
  if (!has_slip_anchor_) {
    return 0.0;
  }
  return std::max(0.0, cumulative_odom_yaw_rad_ - slip_anchor_odom_yaw_rad_);
}

bool PatrolCore::isSlipping(double now_sec) const
{
  if (!config_.enable_slip_detection || config_.slip_timeout_sec <= 0.0) {
    return false;
  }
  if (!has_slip_anchor_ || !has_odom_) {
    return false;
  }
  // If lidar stream itself stopped, let safety_watchdog handle lidar dropout instead of slip
  if (last_scan_time_sec_ < 0.0 || (now_sec - last_scan_time_sec_) > 1.5) {
    return false;
  }
  if ((now_sec - slip_anchor_time_sec_) < config_.slip_timeout_sec) {
    return false;
  }

  const double odom_dist = slipOdomDistM();
  const double odom_yaw = slipOdomYawRad();
  const bool dist_exceeded =
    (config_.slip_min_odom_dist_m > 0.0 && odom_dist >= config_.slip_min_odom_dist_m);
  const bool yaw_exceeded =
    (config_.slip_min_odom_yaw_rad > 0.0 && odom_yaw >= config_.slip_min_odom_yaw_rad);
  return dist_exceeded || yaw_exceeded;
}

bool PatrolCore::isStalled(double now_sec)
{
  if (!config_.enable_stall_detection || config_.stall_timeout_sec <= 0.0) {
    return false;
  }

  const double grace = std::max(0.0, config_.stall_grace_sec);
  const double window = config_.stall_timeout_sec;
  const double elapsed = now_sec - goal_sent_time_sec_;

  // Never evaluate stall before grace + full stall window has elapsed
  if (elapsed < (grace + window)) {
    return false;
  }

  // Near-goal final orientation alignment (e.g. 0.03~0.55 m) and Nav2 planner failure
  // (exact 0.00 m while Nav2 executes BackUp/Spin recovery before returning ABORTED):
  // do NOT hijack into FAULT_LOCKED (STUCK_TIMEOUT); let Nav2 ABORTED / goal_timeout_sec
  // drive the retry-and-skip workflow for blocked waypoints.
  if (last_distance_remaining_ >= 0.0 &&
    last_distance_remaining_ <= config_.stall_near_goal_ignore_m)
  {
    return false;
  }

  // If live /scan confirms the physical robot is actively moving or rotating in place
  // (e.g. 180-deg spin at waypoint or detouring around an obstacle), do not false-trigger
  // distance_remaining stall.
  const bool live_scan_fresh =
    config_.enable_slip_detection && has_slip_anchor_ &&
    last_scan_time_sec_ >= 0.0 && (now_sec - last_scan_time_sec_) <= 1.5;
  if (live_scan_fresh && (now_sec - slip_anchor_time_sec_) < window) {
    return false;
  }

  // If live IMU confirms genuine physical rotation above gyro-bias deadband
  // (e.g. slow/in-place turn facing an open corridor where /scan delta is small),
  // do not false-trigger distance_remaining stall.
  const bool live_imu_fresh =
    config_.enable_imu_rotation_immunity &&
    config_.imu_rotation_immunity_min_deg > 0.0 &&
    last_imu_wz_time_sec_ >= 0.0 && (now_sec - last_imu_wz_time_sec_) <= 1.5;
  if (live_imu_fresh && imuWindowYawDeg(now_sec) >= config_.imu_rotation_immunity_min_deg) {
    return false;
  }

  // Primary stall metric (Bug #7 upgrade): real-world TF (map -> base_footprint) displacement
  // over the stall window. Completely immune to Nav2 replanning spikes and stale initial feedback.
  const bool live_map_pose_fresh =
    last_map_pose_time_sec_ >= 0.0 && (now_sec - last_map_pose_time_sec_) <= 1.5;
  if (live_map_pose_fresh && !map_pose_samples_.empty()) {
    const double cutoff = now_sec - window;
    while (map_pose_samples_.size() >= 2 && map_pose_samples_[1].t <= cutoff) {
      map_pose_samples_.pop_front();
    }
    if ((now_sec - map_pose_samples_.front().t) < window) {
      return false;
    }
    const double map_disp_m = std::hypot(
      map_pose_samples_.back().x - map_pose_samples_.front().x,
      map_pose_samples_.back().y - map_pose_samples_.front().y);
    return map_disp_m < config_.stall_min_progress_m;
  }

  // Fallback metric (when TF map pose is unavailable, e.g. pure state-machine unit tests):
  // Case 1: Feedback stream stopped completely for >= stall_timeout_sec after grace
  if (progress_samples_.empty()) {
    return (now_sec - std::max(last_feedback_time_sec_, goal_sent_time_sec_ + grace)) >= window;
  }

  // Keep samples inside [now_sec - window, now_sec] while retaining one anchor just before window
  const double cutoff = now_sec - window;
  while (progress_samples_.size() >= 2 && progress_samples_[1].first <= cutoff) {
    progress_samples_.pop_front();
  }

  // Wait until we have observed at least a full stall_timeout_sec span of post-grace samples
  if ((now_sec - progress_samples_.front().first) < window) {
    return false;
  }

  // Require meaningful net closing progress toward the goal over the window
  // (catches flat stalls, plan-failure 0.00m, and oscillating/pushed-back jitter).
  const double net_progress_m = progress_samples_.front().second - progress_samples_.back().second;
  return net_progress_m < config_.stall_min_progress_m;
}

void PatrolCore::beginNavigatingCurrent(double now_sec, PatrolDecision & decision)
{
  state_ = PatrolState::NAVIGATING;
  goal_sent_time_sec_ = now_sec;
  resetStallTracker(now_sec);

  decision.state = state_;
  decision.send_goal = true;
  decision.goal_index = current_index_;
  decision.led_mode = currentLedMode(now_sec);
}

void PatrolCore::pruneEstopWindow(double now_sec)
{
  const double window = std::max(0.0, config_.estop_window_sec);
  while (!estop_trip_timestamps_.empty() && (now_sec - estop_trip_timestamps_.front()) > window) {
    estop_trip_timestamps_.pop_front();
  }
}

void PatrolCore::enterFaultLock(
  FaultReason reason, AlertEvent alert, double now_sec,
  const std::string & msg, bool cancel_active_goal, PatrolDecision & decision)
{
  state_ = PatrolState::FAULT_LOCKED;
  fault_reason_ = reason;
  decision.state = state_;
  decision.fault_reason = fault_reason_;
  decision.cancel_goal = cancel_active_goal;
  decision.alert_event = alert;
  decision.led_mode = currentLedMode(now_sec);
  decision.event_message = msg;
}

void PatrolCore::advanceWaypointOrFinish(double now_sec, PatrolDecision & decision)
{
  if (waypoints_.empty()) {
    voice_single_goal_mode_ = false;
    state_ = PatrolState::COMPLETED;
    decision.state = state_;
    decision.led_mode = currentLedMode(now_sec);
    return;
  }

  if (voice_single_goal_mode_) {
    voice_single_goal_mode_ = false;
    retry_count_ = 0;
    state_ = PatrolState::COMPLETED;
    decision.state = state_;
    decision.led_mode = currentLedMode(now_sec);
    if (decision.event_message.empty()) {
      decision.event_message = "【语音单点到达】已到达指定航点 '" +
        waypoints_[current_index_].name + "'，停稳待命（等待下一条语音指令）。";
    }
    return;
  }

  if (current_index_ + 1 < waypoints_.size()) {
    ++current_index_;
    retry_count_ = 0;
    beginNavigatingCurrent(now_sec, decision);
    return;
  }

  // Reached end of waypoint list
  ++lap_count_;
  retry_count_ = 0;

  const bool infinite_loop =
    (config_.max_laps == 0) || (config_.loop_patrol && config_.max_laps <= 1);
  const bool more_laps_remaining = (!infinite_loop && lap_count_ < config_.max_laps);

  if (infinite_loop || more_laps_remaining) {
    current_index_ = 0;
    beginNavigatingCurrent(now_sec, decision);
    if (decision.event_message.empty()) {
      std::ostringstream oss;
      oss << "已完成第 " << lap_count_ << " 圈巡检，开始第 " << (lap_count_ + 1)
          << (infinite_loop ? " 圈（无限循环）。"
                            : ("/" + std::to_string(config_.max_laps) + " 圈。"));
      decision.event_message = oss.str();
    }
  } else {
    state_ = PatrolState::COMPLETED;
    decision.state = state_;
    decision.led_mode = currentLedMode(now_sec);
    if (decision.event_message.empty()) {
      std::ostringstream oss;
      oss << "已完成全部 " << lap_count_ << " 圈多点巡检，机器人已停稳并关闭车灯。";
      decision.event_message = oss.str();
    }
  }
}

void PatrolCore::handleWaypointFailure(
  double now_sec, const std::string & reason, PatrolDecision & decision)
{
  if (retry_count_ < config_.max_retries) {
    ++retry_count_;
    std::ostringstream oss;
    oss << "航点 [" << (current_index_ + 1) << "/" << waypoints_.size() << "] '"
        << waypoints_[current_index_].name << "' 导航失败(" << reason
        << ")，开始第 " << retry_count_ << "/" << config_.max_retries << " 次重试。";
    decision.event_message = oss.str();
    beginNavigatingCurrent(now_sec, decision);
    return;
  }

  // Exhausted retries: waypoint blocked -> amber fast blink 3s, then skip
  ++skipped_count_;
  ++consecutive_skipped_count_;
  const std::string skipped_name = waypoints_[current_index_].name;
  const std::size_t skipped_idx_1based = current_index_ + 1;

  if (!voice_single_goal_mode_ &&
    config_.max_consecutive_skips > 0 &&
    consecutive_skipped_count_ >= config_.max_consecutive_skips)
  {
    const int skips = consecutive_skipped_count_;
    consecutive_skipped_count_ = 0;
    retry_count_ = 0;
    std::ostringstream oss;
    oss << "【严重故障-连续航点堵死受困停机】已连续跳过 " << skips
        << " 个航点（最新失败 '" << skipped_name << "'，原因=" << reason
        << "）-> 判定机器人被困在原地无法前行，立即停机锁死，纯红常亮！请检查车身姿态与周围障碍后手动恢复巡检。";
    enterFaultLock(
      FaultReason::STUCK_TIMEOUT, AlertEvent::STUCK_FAULT_LOCK,
      now_sec, oss.str(), decision.cancel_goal, decision);
    return;
  }

  yellow_alert_until_sec_ = now_sec + std::max(0.0, config_.yellow_alert_hold_sec);
  decision.alert_event = AlertEvent::WAYPOINT_BLOCKED_SKIP;

  std::ostringstream oss;
  oss << "【警告-航点完全堵死已跳过】航点 [" << skipped_idx_1based << "/" << waypoints_.size()
      << "] '" << skipped_name << "' 重试 " << config_.max_retries << " 次仍不可达(" << reason
      << ") -> 琥珀黄快闪(" << config_.yellow_alert_hold_sec
      << "s)，自动前往下一个航点。";
  decision.event_message = oss.str();

  advanceWaypointOrFinish(now_sec, decision);
}

PatrolDecision PatrolCore::onActivate(double now_sec)
{
  const PatrolState prev = state_;
  PatrolDecision d = makeBaseDecision(prev, now_sec);

  if (waypoints_.empty()) {
    state_ = PatrolState::COMPLETED;
    d.state = state_;
    d.led_mode = currentLedMode(now_sec);
    d.event_message = "未配置航点，保持 COMPLETED。";
    return d;
  }

  // Operator reactivating lifecycle resets previous fault lock and restarts if previously completed
  fault_reason_ = FaultReason::NONE;
  estop_trip_timestamps_.clear();
  yellow_alert_until_sec_ = -1.0;
  voice_ack_until_sec_ = -1.0;
  voice_single_goal_mode_ = false;
  lockImuRefGravity();

  if (current_index_ >= waypoints_.size() || prev == PatrolState::COMPLETED) {
    current_index_ = 0;
    lap_count_ = 0;
    retry_count_ = 0;
    consecutive_skipped_count_ = 0;
  }

  if (estop_active_) {
    state_ = PatrolState::PAUSED_BY_SAFETY;
    d.state = state_;
    d.led_mode = currentLedMode(now_sec);
    d.event_message = "激活时检测到 /safety/estop=true，已挂起等待看门狗释放。";
    return d;
  }

  beginNavigatingCurrent(now_sec, d);
  d.event_message = "巡检已启动，前往航点 '" + waypoints_[current_index_].name + "'（正常巡检灭灯）。";
  return d;
}

PatrolDecision PatrolCore::onDeactivate(double now_sec)
{
  const PatrolState prev = state_;
  const bool had_active_goal = (state_ == PatrolState::NAVIGATING);

  state_ = PatrolState::IDLE;
  yellow_alert_until_sec_ = -1.0;
  voice_ack_until_sec_ = -1.0;
  voice_single_goal_mode_ = false;

  // If patrol had already finished all laps, reset index & lap counter so next activate starts fresh
  if (prev == PatrolState::COMPLETED) {
    current_index_ = 0;
    lap_count_ = 0;
    retry_count_ = 0;
    consecutive_skipped_count_ = 0;
  }

  PatrolDecision d = makeBaseDecision(prev, now_sec);
  d.cancel_goal = had_active_goal;
  d.event_message = (prev == PatrolState::COMPLETED)
    ? "巡检已完成并停用，已重置起点下标 0（下次激活将开启新一轮巡检），车灯已关闭。"
    : ("巡检已停用，保留断点下标 " + std::to_string(current_index_) + "，车灯已关闭。");
  return d;
}

PatrolDecision PatrolCore::onGoalRejected(double now_sec)
{
  const PatrolState prev = state_;
  PatrolDecision d = makeBaseDecision(prev, now_sec);

  if (state_ != PatrolState::NAVIGATING) {
    return d;
  }
  if (estop_active_) {
    state_ = PatrolState::PAUSED_BY_SAFETY;
    d.state = state_;
    d.led_mode = currentLedMode(now_sec);
    d.event_message = "急停期间目标被拒，保持安全挂起断点。";
    return d;
  }

  handleWaypointFailure(now_sec, "goal_rejected", d);
  return d;
}

PatrolDecision PatrolCore::onGoalFeedback(double distance_remaining_m, double now_sec)
{
  const PatrolState prev = state_;
  PatrolDecision d = makeBaseDecision(prev, now_sec);

  if (state_ != PatrolState::NAVIGATING) {
    return d;
  }

  if (!std::isfinite(distance_remaining_m) || distance_remaining_m < 0.0) {
    return d;
  }

  last_distance_remaining_ = distance_remaining_m;
  last_feedback_time_sec_ = now_sec;

  // Ignore stale feedback frames emitted immediately after dispatching a new goal
  const double grace_end = goal_sent_time_sec_ + std::max(0.0, config_.stall_grace_sec);
  if (now_sec < grace_end) {
    return d;
  }

  if (distance_remaining_m < 0.005) {
    if (zero_plan_since_sec_ < 0.0) {
      zero_plan_since_sec_ = now_sec;
    }
    // Do not pollute net-progress stall samples with planner-failure 0.00 m frames
    return d;
  }

  if (zero_plan_since_sec_ >= 0.0) {
    // Planner just recovered a valid path after 0.00 m: restart net-progress window cleanly
    zero_plan_since_sec_ = -1.0;
    progress_samples_.clear();
  }

  progress_samples_.emplace_back(now_sec, distance_remaining_m);
  const double cutoff = now_sec - std::max(0.0, config_.stall_timeout_sec);
  while (progress_samples_.size() >= 2 && progress_samples_[1].first <= cutoff) {
    progress_samples_.pop_front();
  }

  return d;
}

void PatrolCore::onOdometry(double x_m, double y_m, double yaw_rad, double /*now_sec*/)
{
  if (!std::isfinite(x_m) || !std::isfinite(y_m) || !std::isfinite(yaw_rad)) {
    return;
  }
  if (!has_odom_) {
    has_odom_ = true;
    prev_odom_x_ = x_m;
    prev_odom_y_ = y_m;
    prev_odom_yaw_ = yaw_rad;
    return;
  }

  const double ds = std::hypot(x_m - prev_odom_x_, y_m - prev_odom_y_);
  const double dyaw = std::abs(normalizeAngleRad(yaw_rad - prev_odom_yaw_));
  prev_odom_x_ = x_m;
  prev_odom_y_ = y_m;
  prev_odom_yaw_ = yaw_rad;

  // Reject single-step odom resets/teleports
  if (ds <= 1.0 && dyaw <= 1.5) {
    cumulative_odom_dist_m_ += ds;
    cumulative_odom_yaw_rad_ += dyaw;
  }
}

void PatrolCore::onMapPose(double x_m, double y_m, double now_sec)
{
  if (!std::isfinite(x_m) || !std::isfinite(y_m)) {
    return;
  }
  if (state_ != PatrolState::NAVIGATING) {
    return;
  }
  last_map_pose_time_sec_ = now_sec;

  const double grace_end = goal_sent_time_sec_ + std::max(0.0, config_.stall_grace_sec);
  if (now_sec < grace_end) {
    return;
  }

  map_pose_samples_.push_back(MapPoseSample{now_sec, x_m, y_m});
  const double cutoff = now_sec - std::max(0.0, config_.stall_timeout_sec);
  while (map_pose_samples_.size() >= 2 && map_pose_samples_[1].t <= cutoff) {
    map_pose_samples_.pop_front();
  }
}

void PatrolCore::onOdomRaw(double angular_vel_z, double now_sec)
{
  if (!std::isfinite(angular_vel_z)) {
    return;
  }
  last_odom_raw_wz_ = angular_vel_z;
  last_odom_raw_time_sec_ = now_sec;
  updateImuYawSlipTracker(now_sec);
}

void PatrolCore::onImu(
  double qw, double qx, double qy, double qz,
  double angular_vel_z, double now_sec)
{
  std::array<double, 3> cur_gravity{};
  if (quaternionToGravityBody(qw, qx, qy, qz, cur_gravity)) {
    latest_imu_gravity_ = cur_gravity;
    has_latest_imu_gravity_ = true;
    last_imu_time_sec_ = now_sec;

    if (state_ == PatrolState::NAVIGATING) {
      if (!has_imu_ref_gravity_) {
        lockImuRefGravity();
      }
      last_imu_tilt_deg_ = computeRelativeTiltDeg(imu_ref_gravity_, cur_gravity);
      if (config_.enable_imu_tilt_detection && config_.imu_max_tilt_deg > 0.0 &&
        last_imu_tilt_deg_ >= config_.imu_max_tilt_deg)
      {
        if (imu_tilt_since_sec_ < 0.0) {
          imu_tilt_since_sec_ = now_sec;
        }
      } else {
        imu_tilt_since_sec_ = -1.0;
      }
    } else {
      imu_tilt_since_sec_ = -1.0;
    }
  }

  if (std::isfinite(angular_vel_z)) {
    last_imu_wz_ = angular_vel_z;
    last_imu_wz_time_sec_ = now_sec;

    if (state_ == PatrolState::NAVIGATING && config_.enable_imu_rotation_immunity) {
      if (last_imu_yaw_int_time_sec_ >= 0.0) {
        const double dt = now_sec - last_imu_yaw_int_time_sec_;
        if (dt > 0.0 && dt <= 0.25) {
          if (std::abs(angular_vel_z) > config_.imu_rotation_deadband_rad_s) {
            imu_yaw_samples_.emplace_back(now_sec, angular_vel_z * dt * (180.0 / kPi));
          }
        }
      }
      last_imu_yaw_int_time_sec_ = now_sec;
      const double yaw_cutoff = now_sec - std::max(0.0, config_.stall_timeout_sec);
      while (!imu_yaw_samples_.empty() && imu_yaw_samples_.front().first < yaw_cutoff) {
        imu_yaw_samples_.pop_front();
      }
    } else {
      imu_yaw_samples_.clear();
      last_imu_yaw_int_time_sec_ = -1.0;
    }

    updateImuYawSlipTracker(now_sec);
  }
}

void PatrolCore::onLaserScan(
  const std::array<double, kScanAngularBins> & binned_ranges,
  double now_sec)
{
  last_scan_time_sec_ = now_sec;

  if (state_ != PatrolState::NAVIGATING || !config_.enable_slip_detection) {
    return;
  }

  int valid_count = 0;
  for (double r : binned_ranges) {
    if (r > 0.0) {
      ++valid_count;
    }
  }
  if (valid_count < std::max(1, config_.slip_min_valid_bins)) {
    return;
  }

  if (!has_slip_anchor_) {
    has_slip_anchor_ = true;
    slip_anchor_time_sec_ = now_sec;
    slip_anchor_odom_dist_m_ = cumulative_odom_dist_m_;
    slip_anchor_odom_yaw_rad_ = cumulative_odom_yaw_rad_;
    slip_anchor_scan_ = binned_ranges;
    last_scan_delta_p80_ = 0.0;
    return;
  }

  const double p_delta = computeScanDeltaPercentile(
    slip_anchor_scan_, binned_ranges, config_.slip_scan_percentile, config_.slip_min_valid_bins);
  last_scan_delta_p80_ = p_delta;

  if (p_delta < 0.0 || p_delta >= config_.slip_max_scan_delta_m) {
    // Physical laser environment moved significantly -> reset slip anchor
    slip_anchor_time_sec_ = now_sec;
    slip_anchor_odom_dist_m_ = cumulative_odom_dist_m_;
    slip_anchor_odom_yaw_rad_ = cumulative_odom_yaw_rad_;
    slip_anchor_scan_ = binned_ranges;
  }
}

PatrolDecision PatrolCore::onGoalResult(GoalResultStatus result, double now_sec)
{
  const PatrolState prev = state_;
  PatrolDecision d = makeBaseDecision(prev, now_sec);

  if (state_ != PatrolState::NAVIGATING) {
    return d;
  }

  if (estop_active_) {
    state_ = PatrolState::PAUSED_BY_SAFETY;
    d.state = state_;
    d.led_mode = currentLedMode(now_sec);
    d.event_message = "急停期间目标已取消，保留断点不计失败。";
    return d;
  }

  switch (result) {
    case GoalResultStatus::SUCCEEDED: {
      ++completed_count_;
      retry_count_ = 0;
      consecutive_skipped_count_ = 0;
      const std::string reached_name = waypoints_[current_index_].name;
      const std::size_t idx_1based = current_index_ + 1;

      d.alert_event = AlertEvent::WAYPOINT_REACHED;
      const double effective_dwell = voice_single_goal_mode_ ? 0.0 : config_.dwell_time_sec;

      if (effective_dwell > 0.0) {
        state_ = PatrolState::DWELLING;
        dwell_start_time_sec_ = now_sec;
        d.state = state_;
        d.led_mode = currentLedMode(now_sec);
        std::ostringstream oss;
        oss << "已到达航点 [" << idx_1based << "/" << waypoints_.size() << "] '" << reached_name
            << "' -> 亮纯绿灯停顿 " << effective_dwell << "s 后继续。";
        d.event_message = oss.str();
      } else {
        d.event_message = "已到达航点 '" + reached_name + "'，立即前往下一航点。";
        advanceWaypointOrFinish(now_sec, d);
      }
      return d;
    }

    case GoalResultStatus::ABORTED:
      handleWaypointFailure(now_sec, "nav2_aborted", d);
      return d;

    case GoalResultStatus::CANCELED:
      handleWaypointFailure(now_sec, "goal_canceled", d);
      return d;

    case GoalResultStatus::UNKNOWN:
      handleWaypointFailure(now_sec, "unknown_result", d);
      return d;
  }

  return d;
}

PatrolDecision PatrolCore::onSafetyEstop(bool estop_active, double now_sec)
{
  const PatrolState prev = state_;
  const bool rising_edge = (!estop_active_ && estop_active);
  estop_active_ = estop_active;

  PatrolDecision d = makeBaseDecision(prev, now_sec);

  if (estop_active) {
    if (rising_edge) {
      pruneEstopWindow(now_sec);
      estop_trip_timestamps_.push_back(now_sec);

      if (config_.max_estop_trips_in_window > 0 &&
        static_cast<int>(estop_trip_timestamps_.size()) >= config_.max_estop_trips_in_window &&
        state_ != PatrolState::IDLE &&
        state_ != PatrolState::COMPLETED)
      {
        const bool cancel_goal = (state_ == PatrolState::NAVIGATING);
        std::ostringstream oss;
        oss << "【严重故障-雷达连续掉线停机】" << config_.estop_window_sec
            << "s 内安全急停已触发 " << estop_trip_timestamps_.size()
            << " 次 -> 立即停机锁死，纯红慢闪(1Hz)！请排查雷达 USB/供电后手动恢复巡检。";
        enterFaultLock(
          FaultReason::FREQUENT_ESTOP, AlertEvent::FREQUENT_ESTOP_LOCK,
          now_sec, oss.str(), cancel_goal, d);
        return d;
      }
    }

    if (state_ == PatrolState::NAVIGATING ||
      state_ == PatrolState::DWELLING ||
      state_ == PatrolState::RESUME_WAIT)
    {
      const bool cancel_goal = (state_ == PatrolState::NAVIGATING);
      state_ = PatrolState::PAUSED_BY_SAFETY;
      d.state = state_;
      d.cancel_goal = cancel_goal;
      d.led_mode = currentLedMode(now_sec);
      d.event_message =
        "【安全挂起-雷达/看门狗急停】已暂停巡检并保留断点，亮呼吸黄灯(效应3)，等待雷达自愈恢复。";
    }
    return d;
  }

  // estop_active == false
  if (state_ == PatrolState::FAULT_LOCKED) {
    return d;
  }

  if (state_ == PatrolState::PAUSED_BY_SAFETY) {
    if (config_.auto_resume_after_estop) {
      if (config_.estop_resume_delay_sec > 0.0) {
        state_ = PatrolState::RESUME_WAIT;
        resume_ready_time_sec_ = now_sec + config_.estop_resume_delay_sec;
        d.state = state_;
        d.led_mode = currentLedMode(now_sec);
        d.event_message = "安全急停已解除，静待恢复延时后自动断点续巡。";
      } else {
        beginNavigatingCurrent(now_sec, d);
        d.event_message = "安全急停已解除，立即断点续巡（灯带已关闭）。";
      }
    } else {
      state_ = PatrolState::PAUSED_BY_USER;
      d.state = state_;
      d.led_mode = currentLedMode(now_sec);
      d.event_message = "安全急停已解除，等待人工确认后手动恢复巡检。";
    }
  }

  return d;
}

void PatrolCore::onSafetyState(const std::string & safety_state)
{
  safety_drift_hold_ = (safety_state == "DRIFT_HOLD");
  safety_fault_active_ = (safety_state == "FAULT" || safety_state == "RECOVERING");
}

PatrolDecision PatrolCore::onUserPause(double now_sec)
{
  const PatrolState prev = state_;
  PatrolDecision d = makeBaseDecision(prev, now_sec);

  if (state_ == PatrolState::NAVIGATING ||
    state_ == PatrolState::DWELLING ||
    state_ == PatrolState::RESUME_WAIT)
  {
    const bool cancel_goal = (state_ == PatrolState::NAVIGATING);
    state_ = PatrolState::PAUSED_BY_USER;
    d.state = state_;
    d.cancel_goal = cancel_goal;
    d.led_mode = currentLedMode(now_sec);
    d.event_message = "【人工暂停】已取消当前目标并保留断点（纯蓝常亮），等待人工恢复后继续巡检。";
  }

  return d;
}

PatrolDecision PatrolCore::onUserResume(double now_sec, bool & accepted, std::string & message)
{
  const PatrolState prev = state_;
  PatrolDecision d = makeBaseDecision(prev, now_sec);

  if (state_ == PatrolState::IDLE) {
    accepted = false;
    message = "节点尚未激活(IDLE)，请先执行 lifecycle configure & activate。";
    return d;
  }

  if (estop_active_) {
    accepted = false;
    message = "当前 /safety/estop 仍为 true（安全急停未解除），拒绝发车。";
    return d;
  }

  if (state_ == PatrolState::NAVIGATING || state_ == PatrolState::DWELLING) {
    accepted = true;
    message = "巡检正在运行中。";
    return d;
  }

  if (waypoints_.empty()) {
    accepted = false;
    message = "未配置任何航点。";
    return d;
  }

  if (state_ == PatrolState::FAULT_LOCKED) {
    fault_reason_ = FaultReason::NONE;
    estop_trip_timestamps_.clear();
    retry_count_ = 0;
    consecutive_skipped_count_ = 0;
    lockImuRefGravity();
    beginNavigatingCurrent(now_sec, d);
    accepted = true;
    message = "故障锁死已人工解除，关闭告警灯并从断点 '" +
      waypoints_[current_index_].name + "' 继续巡检。";
    d.event_message = message;
    return d;
  }

  if (state_ == PatrolState::COMPLETED) {
    voice_single_goal_mode_ = false;
    current_index_ = 0;
    lap_count_ = 0;
    retry_count_ = 0;
    consecutive_skipped_count_ = 0;
    beginNavigatingCurrent(now_sec, d);
    accepted = true;
    message = "重新开始新一轮巡检，前往起点 '" + waypoints_[0].name + "'。";
    d.event_message = message;
    return d;
  }

  beginNavigatingCurrent(now_sec, d);
  accepted = true;
  message = "已恢复巡检，前往断点 '" + waypoints_[current_index_].name + "'。";
  d.event_message = message;
  return d;
}

PatrolDecision PatrolCore::onVoiceGoToWaypoint(
  std::size_t target_index, double now_sec, bool & accepted, std::string & message)
{
  const PatrolState prev = state_;
  PatrolDecision d = makeBaseDecision(prev, now_sec);

  if (state_ == PatrolState::IDLE) {
    accepted = false;
    message = "巡检节点处于 IDLE（未激活），拒绝语音导航指令。";
    return d;
  }

  if (estop_active_ || safety_fault_active_ || safety_drift_hold_ ||
    state_ == PatrolState::PAUSED_BY_SAFETY || state_ == PatrolState::RESUME_WAIT)
  {
    accepted = false;
    message = "当前安全状态非 NORMAL（急停/恢复/漂移锁死），拒绝语音导航指令。";
    return d;
  }

  if (state_ == PatrolState::FAULT_LOCKED) {
    accepted = false;
    message = "当前处于 FAULT_LOCKED 故障锁死态，请先排障后通过 /patrol/resume 人工解锁。";
    return d;
  }

  if (target_index >= waypoints_.size()) {
    accepted = false;
    message = "语音指定航点超出当前路线范围，已忽略。";
    return d;
  }

  voice_ack_until_sec_ = now_sec + std::max(0.0, config_.voice_ack_hold_sec);

  if (prev == PatrolState::NAVIGATING && current_index_ == target_index) {
    accepted = true;
    d.led_mode = currentLedMode(now_sec);
    message = "【语音控车】已在前往航点 [" + std::to_string(target_index + 1) + "/" +
      std::to_string(waypoints_.size()) + "] '" + waypoints_[target_index].name + "'（冷白单闪确认）。";
    d.event_message = message;
    return d;
  }

  if (prev == PatrolState::COMPLETED) {
    lap_count_ = 0;
    voice_single_goal_mode_ = true;
  } else if (prev == PatrolState::PAUSED_BY_USER && voice_single_goal_mode_) {
    // Keep single-goal mode when resuming/redirecting a post-completion voice move
    voice_single_goal_mode_ = true;
  }

  const bool cancel_goal = (prev == PatrolState::NAVIGATING);
  current_index_ = target_index;
  retry_count_ = 0;
  yellow_alert_until_sec_ = -1.0;

  beginNavigatingCurrent(now_sec, d);
  d.cancel_goal = cancel_goal;
  accepted = true;
  message = "【语音控车】冷白单闪确认，前往航点 [" + std::to_string(current_index_ + 1) + "/" +
    std::to_string(waypoints_.size()) + "] '" + waypoints_[current_index_].name + "'。";
  d.event_message = message;
  return d;
}

PatrolDecision PatrolCore::onVoiceStop(double now_sec, bool & accepted, std::string & message)
{
  const PatrolState prev = state_;
  PatrolDecision d = makeBaseDecision(prev, now_sec);

  if (state_ == PatrolState::IDLE) {
    accepted = false;
    message = "巡检节点处于 IDLE（未激活），忽略语音停止指令。";
    return d;
  }

  if (state_ == PatrolState::FAULT_LOCKED || state_ == PatrolState::PAUSED_BY_SAFETY ||
    estop_active_ || safety_fault_active_ || safety_drift_hold_)
  {
    accepted = false;
    message = "当前已处于安全急停或故障锁死停机状态。";
    return d;
  }

  if (state_ == PatrolState::PAUSED_BY_USER || state_ == PatrolState::COMPLETED) {
    accepted = true;
    message = "机器人已处于停止待命状态。";
    return d;
  }

  d = onUserPause(now_sec);
  accepted = true;
  message = "【语音控车】已执行停止并进入 PAUSED_BY_USER（纯蓝常亮），可语音指定航点或调用 /patrol/resume 恢复。";
  d.event_message = message;
  return d;
}

PatrolDecision PatrolCore::onVoiceWakeup(double now_sec)
{
  const PatrolState prev = state_;
  PatrolDecision d = makeBaseDecision(prev, now_sec);

  if (estop_active_ || safety_fault_active_ || safety_drift_hold_) {
    return d;
  }

  if (state_ == PatrolState::NAVIGATING ||
    state_ == PatrolState::DWELLING ||
    state_ == PatrolState::COMPLETED)
  {
    voice_ack_until_sec_ = now_sec + std::max(0.0, config_.voice_ack_hold_sec);
    d.led_mode = currentLedMode(now_sec);
    if (d.led_mode == LedMode::VOICE_ACK_WHITE) {
      d.event_message = "【语音应答】收到唤醒应答（我在），触发冷白闪光提示。";
    }
  }
  return d;
}

PatrolDecision PatrolCore::tick(double now_sec)
{
  const PatrolState prev = state_;
  PatrolDecision d = makeBaseDecision(prev, now_sec);

  pruneEstopWindow(now_sec);

  if (state_ == PatrolState::DWELLING) {
    if ((now_sec - dwell_start_time_sec_) >= config_.dwell_time_sec) {
      advanceWaypointOrFinish(now_sec, d);
    }
    return d;
  }

  if (state_ == PatrolState::RESUME_WAIT) {
    if (!estop_active_ && now_sec >= resume_ready_time_sec_) {
      beginNavigatingCurrent(now_sec, d);
      d.event_message = "恢复延时结束，自动断点续巡至 '" + waypoints_[current_index_].name + "'。";
    }
    return d;
  }

  if (state_ == PatrolState::NAVIGATING) {
    // 0a. Layer 1 (0.3s): IMU relative tilt detection (pickup / side-tilt)
    if (isImuTilted(now_sec)) {
      std::ostringstream oss;
      oss << std::fixed << std::setprecision(1)
          << "【严重故障-IMU倾角异常停机】航点 '" << waypoints_[current_index_].name
          << "' 相对基准倾角达 " << last_imu_tilt_deg_ << "° (>= "
          << config_.imu_max_tilt_deg << "°) 且持续 " << std::setprecision(2)
          << (now_sec - imu_tilt_since_sec_)
          << "s -> 判定车体被提起离地或异常侧倾，立即刹停锁死，纯红常亮！请放平着地后手动恢复巡检。";
      enterFaultLock(
        FaultReason::STUCK_TIMEOUT, AlertEvent::STUCK_FAULT_LOCK,
        now_sec, oss.str(), true, d);
      return d;
    }

    // 0b. Layer 2 (1.0s): /odom_raw vs /imu/data angular-velocity divergence (rotational slip)
    if (isImuYawSlipping(now_sec)) {
      std::ostringstream oss;
      oss << std::fixed << std::setprecision(2)
          << "【严重故障-IMU角速度背离打滑停机】航点 '" << waypoints_[current_index_].name
          << "' 连续 " << (now_sec - imu_yaw_slip_since_sec_)
          << "s 轮式角速度(|odom_raw.wz|=" << std::abs(last_odom_raw_wz_)
          << " rad/s) 与 IMU 实测角速度(|imu.wz|=" << std::abs(last_imu_wz_)
          << " rad/s) 严重背离 -> 判定车角顶死旋转打滑，立即停机锁死，纯红常亮！请排除障碍后手动恢复巡检。";
      enterFaultLock(
        FaultReason::STUCK_TIMEOUT, AlertEvent::STUCK_FAULT_LOCK,
        now_sec, oss.str(), true, d);
      return d;
    }

    // 1. Layer 3 (3.5s): Wheel-slip / airborne-spin detection (/scan stillness vs /odom motion consistency)
    if (isSlipping(now_sec)) {
      std::ostringstream oss;
      oss << std::fixed << std::setprecision(2)
          << "【严重故障-轮子空转/打滑停机】航点 '" << waypoints_[current_index_].name
          << "' 连续 " << (now_sec - slip_anchor_time_sec_)
          << "s 里程计累积运动(" << slipOdomDistM() << "m/" << slipOdomYawRad()
          << "rad)但激光画面静止(P"
          << static_cast<int>(std::round(config_.slip_scan_percentile * 100.0))
          << "=" << last_scan_delta_p80_ << "m < "
          << config_.slip_max_scan_delta_m
          << "m) -> 判定悬空空转或高处顶死打滑，立即停机锁死，纯红常亮！请排查障碍/车体离地后手动恢复巡检。";
      enterFaultLock(
        FaultReason::STUCK_TIMEOUT, AlertEvent::STUCK_FAULT_LOCK,
        now_sec, oss.str(), true, d);
      return d;
    }

    // 2. Sliding-window net-progress stall detection
    if (isStalled(now_sec)) {
      std::ostringstream oss;
      oss << "【严重故障-物理卡住停机】航点 '" << waypoints_[current_index_].name
          << "' 连续 " << config_.stall_timeout_sec
          << "s 无有效净靠近进展(剩余 " << last_distance_remaining_
          << "m) -> 立即停机锁死，纯红常亮！请排查障碍/高位相机后手动恢复巡检。";
      enterFaultLock(
        FaultReason::STUCK_TIMEOUT, AlertEvent::STUCK_FAULT_LOCK,
        now_sec, oss.str(), true, d);
      return d;
    }

    // 3. Fast retry/skip when Nav2 planner stays blocked (dist_m == 0.00) to avoid endless BackUp loops
    if (config_.plan_blocked_timeout_sec > 0.0 &&
      zero_plan_since_sec_ >= 0.0 &&
      (now_sec - zero_plan_since_sec_) >= config_.plan_blocked_timeout_sec)
    {
      d.cancel_goal = true;
      handleWaypointFailure(now_sec, "plan_blocked", d);
      return d;
    }

    // 4. Overall single-waypoint timeout
    if (config_.goal_timeout_sec > 0.0 &&
      (now_sec - goal_sent_time_sec_) >= config_.goal_timeout_sec)
    {
      d.cancel_goal = true;
      handleWaypointFailure(now_sec, "goal_timeout", d);
      return d;
    }
  }

  return d;
}

}  // namespace patrol_scheduler
