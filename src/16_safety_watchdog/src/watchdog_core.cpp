#include "safety_watchdog/watchdog_core.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>

namespace safety_watchdog
{

namespace
{
constexpr double kPi = 3.14159265358979323846;
}  // namespace

double normalizeAngle(double angle_rad)
{
  double wrapped = std::fmod(angle_rad + kPi, 2.0 * kPi);
  if (wrapped < 0.0) {
    wrapped += 2.0 * kPi;
  }
  return wrapped - kPi;
}

std::string stateToString(WatchdogState state)
{
  switch (state) {
    case WatchdogState::kWaitingStartup:
      return "WAITING_STARTUP";
    case WatchdogState::kNormal:
      return "NORMAL";
    case WatchdogState::kFault:
      return "FAULT";
    case WatchdogState::kRecovering:
      return "RECOVERING";
    case WatchdogState::kDriftHold:
      return "DRIFT_HOLD";
  }
  return "UNKNOWN";
}

std::string faultsToString(std::uint32_t faults)
{
  if (faults == FaultFlags::kNone) {
    return "NONE";
  }
  std::ostringstream oss;
  bool first = true;
  auto append = [&oss, &first](const char * label) {
      if (!first) {
        oss << "|";
      }
      oss << label;
      first = false;
    };
  if ((faults & FaultFlags::kScanTimeout) != 0U) {
    append("SCAN_TIMEOUT");
  }
  if ((faults & FaultFlags::kOdomTimeout) != 0U) {
    append("ODOM_TIMEOUT");
  }
  if ((faults & FaultFlags::kTfStale) != 0U) {
    append("TF_STALE");
  }
  return oss.str();
}

WatchdogCore::WatchdogCore(const WatchdogConfig & config)
: config_(config)
{
  if (config_.recovery_stable_scans < 1) {
    config_.recovery_stable_scans = 1;
  }
}

void WatchdogCore::start(double now_sec)
{
  started_ = true;
  start_time_sec_ = now_sec;
}

void WatchdogCore::onScan(double now_sec)
{
  if (!started_) {
    start(now_sec);
  }
  has_scan_ = true;
  last_scan_time_sec_ = now_sec;
  ++scan_sequence_;
}

void WatchdogCore::onOdom(double now_sec, const Pose2D & pose)
{
  if (!started_) {
    start(now_sec);
  }
  has_odom_ = true;
  last_odom_time_sec_ = now_sec;
  last_odom_pose_ = pose;
  last_odom_pose_.valid = true;
}

void WatchdogCore::onTfCheck(double now_sec, bool available, double tf_age_sec)
{
  if (!started_) {
    start(now_sec);
  }
  has_tf_check_ = true;
  last_tf_check_time_sec_ = now_sec;
  last_tf_available_ = available;
  last_tf_age_sec_ = std::max(0.0, tf_age_sec);
}

std::uint32_t WatchdogCore::computeActiveFaults(double now_sec) const
{
  std::uint32_t faults = FaultFlags::kNone;

  // /scan check
  if (!has_scan_ || (now_sec - last_scan_time_sec_) > config_.scan_timeout_sec) {
    faults |= FaultFlags::kScanTimeout;
  }

  // /odom check
  if (config_.monitor_odom) {
    if (!has_odom_ || (now_sec - last_odom_time_sec_) > config_.odom_timeout_sec) {
      faults |= FaultFlags::kOdomTimeout;
    }
  }

  // TF check
  if (config_.monitor_tf) {
    if (!has_tf_check_ ||
      !last_tf_available_ ||
      (now_sec - last_tf_check_time_sec_) > config_.tf_timeout_sec ||
      last_tf_age_sec_ > config_.tf_timeout_sec)
    {
      faults |= FaultFlags::kTfStale;
    }
  }

  return faults;
}

void WatchdogCore::computeDriftSinceFault(
  double & linear_drift_m, double & angular_drift_rad) const
{
  if (!config_.monitor_odom || !has_fault_snapshot_ || !fault_snapshot_pose_.valid ||
    !last_odom_pose_.valid)
  {
    linear_drift_m = 0.0;
    angular_drift_rad = 0.0;
    return;
  }
  const double dx = last_odom_pose_.x - fault_snapshot_pose_.x;
  const double dy = last_odom_pose_.y - fault_snapshot_pose_.y;
  linear_drift_m = std::hypot(dx, dy);
  angular_drift_rad = std::abs(normalizeAngle(last_odom_pose_.yaw - fault_snapshot_pose_.yaw));
}

WatchdogDecision WatchdogCore::evaluate(double now_sec)
{
  if (!started_) {
    start(now_sec);
  }

  WatchdogDecision decision;
  decision.previous_state = state_;
  const std::uint32_t faults = computeActiveFaults(now_sec);
  decision.faults = faults;

  switch (state_) {
    case WatchdogState::kWaitingStartup: {
        if (faults == FaultFlags::kNone) {
          state_ = WatchdogState::kNormal;
        } else if ((now_sec - start_time_sec_) >= config_.startup_grace_sec) {
          state_ = WatchdogState::kFault;
          stable_scan_count_ = 0;
          last_recovery_scan_seq_ = scan_sequence_;
          if (!has_fault_snapshot_ && last_odom_pose_.valid) {
            fault_snapshot_pose_ = last_odom_pose_;
            has_fault_snapshot_ = true;
          }
          decision.just_entered_fault = true;
        }
        break;
      }

    case WatchdogState::kNormal: {
        if (faults != FaultFlags::kNone) {
          state_ = WatchdogState::kFault;
          stable_scan_count_ = 0;
          last_recovery_scan_seq_ = scan_sequence_;
          has_fault_snapshot_ = last_odom_pose_.valid;
          fault_snapshot_pose_ = last_odom_pose_;
          last_linear_drift_m_ = 0.0;
          last_angular_drift_rad_ = 0.0;
          decision.just_entered_fault = true;
        }
        break;
      }

    case WatchdogState::kFault: {
        if (faults == FaultFlags::kNone) {
          state_ = WatchdogState::kRecovering;
          stable_scan_count_ = 1;
          last_recovery_scan_seq_ = scan_sequence_;
          if (stable_scan_count_ >= config_.recovery_stable_scans) {
            computeDriftSinceFault(last_linear_drift_m_, last_angular_drift_rad_);
            const bool drift_ok =
              (last_linear_drift_m_ <= config_.max_resume_linear_drift_m) &&
              (last_angular_drift_rad_ <= config_.max_resume_angular_drift_rad);
            if (config_.auto_resume_on_recovery && drift_ok) {
              state_ = WatchdogState::kNormal;
              has_fault_snapshot_ = false;
              stable_scan_count_ = 0;
              decision.just_recovered_normal = true;
            } else {
              state_ = WatchdogState::kDriftHold;
              decision.just_entered_drift_hold = true;
            }
          }
        } else {
          stable_scan_count_ = 0;
          last_recovery_scan_seq_ = scan_sequence_;
        }
        break;
      }

    case WatchdogState::kRecovering: {
        if (faults != FaultFlags::kNone) {
          // Dropped again before stabilizing: keep original fault_snapshot_pose_!
          state_ = WatchdogState::kFault;
          stable_scan_count_ = 0;
          last_recovery_scan_seq_ = scan_sequence_;
        } else {
          if (scan_sequence_ > last_recovery_scan_seq_) {
            const std::uint64_t delta = scan_sequence_ - last_recovery_scan_seq_;
            stable_scan_count_ += static_cast<int>(delta);
            last_recovery_scan_seq_ = scan_sequence_;
          }
          if (stable_scan_count_ >= config_.recovery_stable_scans) {
            computeDriftSinceFault(last_linear_drift_m_, last_angular_drift_rad_);
            const bool drift_ok =
              (last_linear_drift_m_ <= config_.max_resume_linear_drift_m) &&
              (last_angular_drift_rad_ <= config_.max_resume_angular_drift_rad);
            if (config_.auto_resume_on_recovery && drift_ok) {
              state_ = WatchdogState::kNormal;
              has_fault_snapshot_ = false;
              stable_scan_count_ = 0;
              decision.just_recovered_normal = true;
            } else {
              state_ = WatchdogState::kDriftHold;
              decision.just_entered_drift_hold = true;
            }
          }
        }
        break;
      }

    case WatchdogState::kDriftHold: {
        // Latch in DRIFT_HOLD even if sensors flicker again; only manualReset() can unlock.
        computeDriftSinceFault(last_linear_drift_m_, last_angular_drift_rad_);
        break;
      }
  }

  decision.state = state_;
  decision.estop_active =
    (state_ == WatchdogState::kFault) ||
    (state_ == WatchdogState::kRecovering) ||
    (state_ == WatchdogState::kDriftHold);
  decision.resume_linear_drift_m = last_linear_drift_m_;
  decision.resume_angular_drift_rad = last_angular_drift_rad_;
  decision.stable_scan_count = stable_scan_count_;

  return decision;
}

bool WatchdogCore::manualReset(double now_sec)
{
  if (!started_) {
    start(now_sec);
  }
  const std::uint32_t faults = computeActiveFaults(now_sec);
  if (faults != FaultFlags::kNone) {
    return false;
  }
  state_ = WatchdogState::kNormal;
  has_fault_snapshot_ = false;
  stable_scan_count_ = 0;
  last_linear_drift_m_ = 0.0;
  last_angular_drift_rad_ = 0.0;
  return true;
}

}  // namespace safety_watchdog
