#include "safety_watchdog/safety_watchdog_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace safety_watchdog
{

namespace
{

double quaternionToYaw(const geometry_msgs::msg::Quaternion & q)
{
  const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  return std::atan2(siny_cosp, cosy_cosp);
}

}  // namespace

SafetyWatchdogNode::SafetyWatchdogNode(const rclcpp::NodeOptions & options)
: Node("safety_watchdog_node", options)
{
  WatchdogConfig cfg;
  cfg.startup_grace_sec = this->declare_parameter<double>("startup_grace_sec", 3.0);
  cfg.scan_timeout_sec = this->declare_parameter<double>("scan_timeout_sec", 0.8);
  cfg.odom_timeout_sec = this->declare_parameter<double>("odom_timeout_sec", 0.5);
  cfg.tf_timeout_sec = this->declare_parameter<double>("tf_timeout_sec", 0.5);
  cfg.monitor_odom = this->declare_parameter<bool>("monitor_odom", true);
  cfg.monitor_tf = this->declare_parameter<bool>("monitor_tf", true);
  cfg.recovery_stable_scans = this->declare_parameter<int>("recovery_stable_scans", 15);
  cfg.auto_resume_on_recovery = this->declare_parameter<bool>("auto_resume_on_recovery", true);
  cfg.max_resume_linear_drift_m =
    this->declare_parameter<double>("max_resume_linear_drift_m", 0.05);
  cfg.max_resume_angular_drift_rad =
    this->declare_parameter<double>("max_resume_angular_drift_rad", 0.0524);

  scan_topic_ = this->declare_parameter<std::string>("scan_topic", "/scan");
  odom_topic_ = this->declare_parameter<std::string>("odom_topic", "/odom");
  cmd_vel_topic_ = this->declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
  buzzer_topic_ = this->declare_parameter<std::string>("buzzer_topic", "/Buzzer");
  odom_frame_ = this->declare_parameter<std::string>("odom_frame", "odom");
  base_frame_ = this->declare_parameter<std::string>("base_frame", "base_footprint");
  laser_frame_ = this->declare_parameter<std::string>("laser_frame", "laser");
  check_laser_tf_ = this->declare_parameter<bool>("check_laser_tf", true);
  cancel_nav2_on_fault_ = this->declare_parameter<bool>("cancel_nav2_on_fault", true);
  enable_buzzer_ = this->declare_parameter<bool>("enable_buzzer", true);
  buzzer_fault_duration_sec_ =
    this->declare_parameter<double>("buzzer_fault_duration_sec", 0.35);
  buzzer_recover_duration_sec_ =
    this->declare_parameter<double>("buzzer_recover_duration_sec", 0.12);
  control_rate_hz_ = std::max(5.0, this->declare_parameter<double>("control_rate_hz", 20.0));

  core_ = std::make_unique<WatchdogCore>(cfg);

  // Use SensorDataQoS (BEST_EFFORT + VOLATILE) to match YDLIDAR 4ROS and Gazebo scan publishers
  scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
    scan_topic_, rclcpp::SensorDataQoS(),
    std::bind(&SafetyWatchdogNode::scanCallback, this, std::placeholders::_1));

  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    odom_topic_, rclcpp::QoS(10),
    std::bind(&SafetyWatchdogNode::odomCallback, this, std::placeholders::_1));

  cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic_, 10);
  estop_pub_ = this->create_publisher<std_msgs::msg::Bool>("/safety/estop", 10);
  state_pub_ = this->create_publisher<std_msgs::msg::String>(
    "/safety/state", rclcpp::QoS(1).reliable().transient_local());
  status_pub_ = this->create_publisher<std_msgs::msg::String>("/safety/status", 10);

  if (enable_buzzer_) {
    buzzer_pub_ = this->create_publisher<std_msgs::msg::Bool>(buzzer_topic_, 10);
  }

  reset_srv_ = this->create_service<std_srvs::srv::Trigger>(
    "/safety/reset",
    std::bind(
      &SafetyWatchdogNode::resetServiceCallback, this,
      std::placeholders::_1, std::placeholders::_2));

  if (cancel_nav2_on_fault_) {
    cancel_nav_pose_client_ = this->create_client<action_msgs::srv::CancelGoal>(
      "/navigate_to_pose/_action/cancel_goal");
    cancel_waypoints_client_ = this->create_client<action_msgs::srv::CancelGoal>(
      "/follow_waypoints/_action/cancel_goal");
  }

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  const auto period = std::chrono::duration<double>(1.0 / control_rate_hz_);
  timer_ = this->create_wall_timer(
    std::chrono::duration_cast<std::chrono::milliseconds>(period),
    std::bind(&SafetyWatchdogNode::controlLoopCallback, this));

  std_msgs::msg::String init_state_msg;
  init_state_msg.data = stateToString(WatchdogState::kWaitingStartup);
  state_pub_->publish(init_state_msg);
  has_published_state_ = true;
  last_published_state_ = WatchdogState::kWaitingStartup;

  RCLCPP_INFO(
    this->get_logger(),
    "safety_watchdog started: scan=%s (timeout=%.2fs), odom=%s (monitor=%s, timeout=%.2fs), "
    "tf=%s->%s (monitor=%s, timeout=%.2fs), recovery_scans=%d, max_drift=(%.3fm, %.1fdeg)",
    scan_topic_.c_str(), cfg.scan_timeout_sec,
    odom_topic_.c_str(), cfg.monitor_odom ? "true" : "false", cfg.odom_timeout_sec,
    odom_frame_.c_str(), base_frame_.c_str(),
    cfg.monitor_tf ? "true" : "false", cfg.tf_timeout_sec,
    cfg.recovery_stable_scans,
    cfg.max_resume_linear_drift_m,
    cfg.max_resume_angular_drift_rad * 180.0 / 3.14159265358979323846);
}

SafetyWatchdogNode::~SafetyWatchdogNode()
{
  if (buzzer_pub_ && buzzer_on_) {
    std_msgs::msg::Bool off_msg;
    off_msg.data = false;
    buzzer_pub_->publish(off_msg);
    buzzer_on_ = false;
  }
}

void SafetyWatchdogNode::scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr /*msg*/)
{
  const double now_sec = this->now().seconds();
  if (now_sec <= 0.0) {
    return;
  }
  if (!clock_initialized_) {
    core_->start(now_sec);
    clock_initialized_ = true;
  }
  core_->onScan(now_sec);
}

void SafetyWatchdogNode::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  const double now_sec = this->now().seconds();
  if (now_sec <= 0.0) {
    return;
  }
  if (!clock_initialized_) {
    core_->start(now_sec);
    clock_initialized_ = true;
  }
  Pose2D pose;
  pose.x = msg->pose.pose.position.x;
  pose.y = msg->pose.pose.position.y;
  pose.yaw = quaternionToYaw(msg->pose.pose.orientation);
  pose.valid = true;
  core_->onOdom(now_sec, pose);
}

void SafetyWatchdogNode::pollTfHealth(double now_sec)
{
  if (!core_->config().monitor_tf) {
    return;
  }

  try {
    const auto odom_to_base = tf_buffer_->lookupTransform(
      odom_frame_, base_frame_, tf2::TimePointZero);

    double tf_age = 0.0;
    const rclcpp::Time tf_stamp(odom_to_base.header.stamp);
    if (tf_stamp.nanoseconds() > 0) {
      tf_age = std::max(0.0, now_sec - tf_stamp.seconds());
    }

    bool laser_tf_ok = true;
    if (check_laser_tf_) {
      try {
        (void)tf_buffer_->lookupTransform(base_frame_, laser_frame_, tf2::TimePointZero);
      } catch (const tf2::TransformException &) {
        laser_tf_ok = false;
      }
    }

    core_->onTfCheck(now_sec, laser_tf_ok, tf_age);
  } catch (const tf2::TransformException &) {
    core_->onTfCheck(now_sec, false, core_->config().tf_timeout_sec + 1.0);
  }
}

void SafetyWatchdogNode::publishZeroVelocity()
{
  geometry_msgs::msg::Twist stop_msg;
  cmd_vel_pub_->publish(stop_msg);
}

void SafetyWatchdogNode::cancelNav2Goals()
{
  if (!cancel_nav2_on_fault_) {
    return;
  }

  auto try_cancel = [this](
    const rclcpp::Client<action_msgs::srv::CancelGoal>::SharedPtr & client,
    const char * action_name)
    {
      if (!client || !client->service_is_ready()) {
        return;
      }
      auto req = std::make_shared<action_msgs::srv::CancelGoal::Request>();
      // All-zero UUID + zero stamp cancels all active goals per ROS 2 action spec
      client->async_send_request(req);
      RCLCPP_WARN(this->get_logger(), "Sent CancelGoal to %s", action_name);
    };

  try_cancel(cancel_nav_pose_client_, "/navigate_to_pose");
  try_cancel(cancel_waypoints_client_, "/follow_waypoints");
}

void SafetyWatchdogNode::triggerBuzzerPulse(double now_sec, double duration_sec)
{
  if (!enable_buzzer_ || !buzzer_pub_ || duration_sec <= 0.0) {
    return;
  }
  std_msgs::msg::Bool on_msg;
  on_msg.data = true;
  buzzer_pub_->publish(on_msg);
  buzzer_on_ = true;
  buzzer_off_deadline_sec_ = now_sec + duration_sec;
}

void SafetyWatchdogNode::updateBuzzer(double now_sec)
{
  if (buzzer_on_ && now_sec >= buzzer_off_deadline_sec_) {
    if (buzzer_pub_) {
      std_msgs::msg::Bool off_msg;
      off_msg.data = false;
      buzzer_pub_->publish(off_msg);
    }
    buzzer_on_ = false;
  }
}

void SafetyWatchdogNode::publishStatus(
  const WatchdogDecision & decision, double now_sec, bool force)
{
  std_msgs::msg::Bool estop_msg;
  estop_msg.data = decision.estop_active;
  estop_pub_->publish(estop_msg);

  if (!has_published_state_ || decision.state != last_published_state_) {
    std_msgs::msg::String state_msg;
    state_msg.data = stateToString(decision.state);
    state_pub_->publish(state_msg);
    has_published_state_ = true;
    last_published_state_ = decision.state;
  }

  if (!force && (now_sec - last_status_pub_sec_) < 0.5) {
    return;
  }
  last_status_pub_sec_ = now_sec;

  std::ostringstream oss;
  oss << "state=" << stateToString(decision.state)
      << " estop=" << (decision.estop_active ? "true" : "false")
      << " faults=" << faultsToString(decision.faults)
      << " stable_scans=" << decision.stable_scan_count << "/"
      << core_->config().recovery_stable_scans
      << std::fixed << std::setprecision(3)
      << " drift_m=" << decision.resume_linear_drift_m
      << " drift_deg=" << std::setprecision(1)
      << (decision.resume_angular_drift_rad * 180.0 / 3.14159265358979323846);

  std_msgs::msg::String status_msg;
  status_msg.data = oss.str();
  status_pub_->publish(status_msg);
}

void SafetyWatchdogNode::controlLoopCallback()
{
  const double now_sec = this->now().seconds();
  if (now_sec <= 0.0) {
    return;
  }
  if (!clock_initialized_) {
    core_->start(now_sec);
    clock_initialized_ = true;
  }

  updateBuzzer(now_sec);
  pollTfHealth(now_sec);

  const WatchdogDecision decision = core_->evaluate(now_sec);
  const bool state_changed = (decision.state != decision.previous_state);

  if (decision.just_entered_fault) {
    RCLCPP_ERROR(
      this->get_logger(),
      "[E-STOP TRIGGERED] faults=%s! Halting robot (zero /cmd_vel). "
      "Please stop teleop input immediately and wait for lidar respawn...",
      faultsToString(decision.faults).c_str());
    cancelNav2Goals();
    triggerBuzzerPulse(now_sec, buzzer_fault_duration_sec_);
  }

  if (decision.just_recovered_normal) {
    RCLCPP_INFO(
      this->get_logger(),
      "[SAFE TO RESUME] Sensors recovered and stable (drift: %.3f m, %.1f deg). "
      "E-STOP released; slam_toolbox can continue mapping seamlessly!",
      decision.resume_linear_drift_m,
      decision.resume_angular_drift_rad * 180.0 / 3.14159265358979323846);
    triggerBuzzerPulse(now_sec, buzzer_recover_duration_sec_);
  }

  if (decision.just_entered_drift_hold) {
    RCLCPP_WARN(
      this->get_logger(),
      "[DRIFT HOLD] Sensors recovered, but robot moved during outage "
      "(drift: %.3f m, %.1f deg > limit %.3f m / %.1f deg). "
      "Keeping E-STOP active to prevent SLAM ghosting! "
      "Inspect Foxglove alignment, then call /safety/reset to resume or restart mapping.",
      decision.resume_linear_drift_m,
      decision.resume_angular_drift_rad * 180.0 / 3.14159265358979323846,
      core_->config().max_resume_linear_drift_m,
      core_->config().max_resume_angular_drift_rad * 180.0 / 3.14159265358979323846);
    triggerBuzzerPulse(now_sec, buzzer_fault_duration_sec_);
  }

  if (decision.estop_active) {
    publishZeroVelocity();
  } else if (prev_estop_active_) {
    // Publish one final zero twist on release to leave chassis cleanly stopped
    publishZeroVelocity();
  }

  prev_estop_active_ = decision.estop_active;
  publishStatus(decision, now_sec, state_changed);
}

void SafetyWatchdogNode::resetServiceCallback(
  const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
  std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  const double now_sec = this->now().seconds();
  if (now_sec <= 0.0) {
    response->success = false;
    response->message = "Clock not initialized yet.";
    return;
  }

  pollTfHealth(now_sec);
  if (core_->manualReset(now_sec)) {
    prev_estop_active_ = false;
    publishZeroVelocity();
    std_msgs::msg::String state_msg;
    state_msg.data = stateToString(WatchdogState::kNormal);
    state_pub_->publish(state_msg);
    has_published_state_ = true;
    last_published_state_ = WatchdogState::kNormal;
    RCLCPP_INFO(this->get_logger(), "[MANUAL RESET] E-STOP released by operator.");
    response->success = true;
    response->message = "Watchdog reset to NORMAL.";
  } else {
    RCLCPP_WARN(
      this->get_logger(),
      "[MANUAL RESET REJECTED] Sensors/TF still faulty; keeping E-STOP active.");
    response->success = false;
    response->message = "Cannot reset while sensors or TF are still faulty.";
  }
}

}  // namespace safety_watchdog
