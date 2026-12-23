#ifndef SAFETY_WATCHDOG__WATCHDOG_CORE_HPP_
#define SAFETY_WATCHDOG__WATCHDOG_CORE_HPP_

#include <cstdint>
#include <string>

namespace safety_watchdog
{

enum class WatchdogState
{
  kWaitingStartup = 0,
  kNormal,
  kFault,
  kRecovering,
  kDriftHold
};

struct FaultFlags
{
  static constexpr std::uint32_t kNone = 0U;
  static constexpr std::uint32_t kScanTimeout = 1U << 0U;
  static constexpr std::uint32_t kOdomTimeout = 1U << 1U;
  static constexpr std::uint32_t kTfStale = 1U << 2U;
};

struct Pose2D
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
  bool valid{false};
};

struct WatchdogConfig
{
  double startup_grace_sec{3.0};
  double scan_timeout_sec{0.8};
  double odom_timeout_sec{0.5};
  double tf_timeout_sec{0.5};
  bool monitor_odom{true};
  bool monitor_tf{true};
  int recovery_stable_scans{15};
  bool auto_resume_on_recovery{true};
  double max_resume_linear_drift_m{0.05};
  double max_resume_angular_drift_rad{0.0524};  // ~3.0 deg
};

struct WatchdogDecision
{
  WatchdogState state{WatchdogState::kWaitingStartup};
  WatchdogState previous_state{WatchdogState::kWaitingStartup};
  std::uint32_t faults{FaultFlags::kNone};
  bool estop_active{false};
  bool just_entered_fault{false};
  bool just_recovered_normal{false};
  bool just_entered_drift_hold{false};
  double resume_linear_drift_m{0.0};
  double resume_angular_drift_rad{0.0};
  int stable_scan_count{0};
};

double normalizeAngle(double angle_rad);
std::string stateToString(WatchdogState state);
std::string faultsToString(std::uint32_t faults);

class WatchdogCore
{
public:
  explicit WatchdogCore(const WatchdogConfig & config = WatchdogConfig{});

  void start(double now_sec);
  void onScan(double now_sec);
  void onOdom(double now_sec, const Pose2D & pose);
  void onTfCheck(double now_sec, bool available, double tf_age_sec);

  WatchdogDecision evaluate(double now_sec);

  // Manual reset (e.g. from DRIFT_HOLD after operator confirms map alignment).
  // Returns false if sensors/TF are still faulty.
  bool manualReset(double now_sec);

  WatchdogState state() const {return state_;}
  const WatchdogConfig & config() const {return config_;}

private:
  std::uint32_t computeActiveFaults(double now_sec) const;
  void computeDriftSinceFault(double & linear_drift_m, double & angular_drift_rad) const;

  WatchdogConfig config_;
  WatchdogState state_{WatchdogState::kWaitingStartup};

  bool started_{false};
  double start_time_sec_{0.0};

  bool has_scan_{false};
  double last_scan_time_sec_{0.0};
  std::uint64_t scan_sequence_{0U};
  std::uint64_t last_recovery_scan_seq_{0U};

  bool has_odom_{false};
  double last_odom_time_sec_{0.0};
  Pose2D last_odom_pose_{};

  bool has_tf_check_{false};
  bool last_tf_available_{false};
  double last_tf_check_time_sec_{0.0};
  double last_tf_age_sec_{0.0};

  bool has_fault_snapshot_{false};
  Pose2D fault_snapshot_pose_{};

  int stable_scan_count_{0};
  double last_linear_drift_m_{0.0};
  double last_angular_drift_rad_{0.0};
};

}  // namespace safety_watchdog

#endif  // SAFETY_WATCHDOG__WATCHDOG_CORE_HPP_
