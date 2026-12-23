#include "patrol_scheduler/patrol_scheduler_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <vector>

namespace patrol_scheduler
{

namespace
{

constexpr double kPi = 3.14159265358979323846;

geometry_msgs::msg::Quaternion yawDegToQuaternion(double yaw_deg)
{
  const double half_yaw = (yaw_deg * kPi / 180.0) * 0.5;
  geometry_msgs::msg::Quaternion q;
  q.x = 0.0;
  q.y = 0.0;
  q.z = std::sin(half_yaw);
  q.w = std::cos(half_yaw);
  return q;
}

}  // namespace

PatrolSchedulerNode::PatrolSchedulerNode(const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("patrol_scheduler_node", options)
{
  this->declare_parameter<bool>("autostart", false);
  this->declare_parameter<std::string>("frame_id", "map");
  this->declare_parameter<std::string>("base_frame_id", "base_footprint");
  this->declare_parameter<std::string>("nav_action_name", "/navigate_to_pose");
  this->declare_parameter<bool>("require_nav2_lifecycle_active", true);
  this->declare_parameter<std::string>(
    "nav2_lifecycle_service", "/lifecycle_manager_navigation/is_active");
  this->declare_parameter<std::string>(
    "nav2_localization_lifecycle_service", "/lifecycle_manager_localization/is_active");
  this->declare_parameter<std::string>("estop_topic", "/safety/estop");
  this->declare_parameter<std::string>("safety_state_topic", "/safety/state");
  this->declare_parameter<std::string>("odom_topic", "/odom");
  this->declare_parameter<std::string>("odom_raw_topic", "/odom_raw");
  this->declare_parameter<std::string>("imu_topic", "/imu/data");
  this->declare_parameter<std::string>("scan_topic", "/scan");
  this->declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
  this->declare_parameter<std::string>("rgb_color_topic", "/RGBColor");
  this->declare_parameter<std::string>("rgb_light_topic", "/RGBLight");
  this->declare_parameter<std::string>("voice_speak_topic", "/voice/speak");
  this->declare_parameter<std::string>("voice_event_topic", "/voice/event");

  this->declare_parameter<bool>("loop_patrol", false);
  this->declare_parameter<int>("max_laps", 1);
  this->declare_parameter<bool>("exit_on_complete", true);
  this->declare_parameter<double>("goal_timeout_sec", 45.0);
  this->declare_parameter<int>("max_retries", 2);
  this->declare_parameter<int>("max_consecutive_skips", 2);
  this->declare_parameter<double>("dwell_time_sec", 2.0);
  this->declare_parameter<double>("feedback_log_interval_sec", 1.0);
  this->declare_parameter<bool>("auto_resume_after_estop", true);
  this->declare_parameter<double>("estop_resume_delay_sec", 1.0);

  this->declare_parameter<bool>("enable_stall_detection", true);
  this->declare_parameter<double>("stall_timeout_sec", 5.0);
  this->declare_parameter<double>("stall_min_progress_m", 0.05);
  this->declare_parameter<double>("stall_grace_sec", 2.5);
  this->declare_parameter<double>("stall_near_goal_ignore_m", 0.55);
  this->declare_parameter<double>("plan_blocked_timeout_sec", 10.0);

  this->declare_parameter<bool>("enable_slip_detection", true);
  this->declare_parameter<double>("slip_timeout_sec", 3.5);
  this->declare_parameter<double>("slip_min_odom_dist_m", 0.25);
  this->declare_parameter<double>("slip_min_odom_yaw_rad", 0.70);
  this->declare_parameter<double>("slip_max_scan_delta_m", 0.08);
  this->declare_parameter<double>("slip_scan_percentile", 0.94);
  this->declare_parameter<int>("slip_min_valid_bins", 20);

  this->declare_parameter<bool>("enable_imu_tilt_detection", true);
  this->declare_parameter<double>("imu_max_tilt_deg", 9.0);
  this->declare_parameter<double>("imu_startup_max_tilt_deg", 12.0);
  this->declare_parameter<double>("imu_tilt_duration_sec", 0.30);

  this->declare_parameter<bool>("enable_imu_yaw_slip_detection", true);
  this->declare_parameter<double>("imu_yaw_slip_duration_sec", 1.0);
  this->declare_parameter<double>("imu_yaw_slip_odom_min_rad_s", 0.30);
  this->declare_parameter<double>("imu_yaw_slip_imu_max_rad_s", 0.05);
  this->declare_parameter<double>("imu_yaw_slip_diff_rad_s", 0.35);

  this->declare_parameter<bool>("enable_imu_rotation_immunity", true);
  this->declare_parameter<double>("imu_rotation_deadband_rad_s", 0.05);
  this->declare_parameter<double>("imu_rotation_immunity_min_deg", 8.0);

  this->declare_parameter<int>("max_estop_trips_in_window", 3);
  this->declare_parameter<double>("estop_window_sec", 60.0);

  this->declare_parameter<bool>("enable_rgb_light", true);
  this->declare_parameter<bool>("enable_voice_announce", true);
  this->declare_parameter<bool>("enable_voice_control", true);
  this->declare_parameter<bool>("enable_color_detect", true);
  this->declare_parameter<std::string>("color_detect_service", "/vision/detect_color");
  this->declare_parameter<double>("color_detect_timeout_sec", 2.5);
  this->declare_parameter<int>("startup_flash_count", 2);
  this->declare_parameter<double>("startup_flash_on_sec", 0.25);
  this->declare_parameter<double>("startup_flash_off_sec", 0.20);
  this->declare_parameter<double>("startup_dispatch_delay_sec", 3.0);
  this->declare_parameter<double>("yellow_alert_hold_sec", 3.0);
  this->declare_parameter<double>("voice_ack_hold_sec", 0.40);
  this->declare_parameter<double>("control_rate_hz", 20.0);

  this->declare_parameter<std::vector<std::string>>("waypoint_names", std::vector<std::string>{});
  this->declare_parameter<std::vector<double>>("waypoint_x", std::vector<double>{});
  this->declare_parameter<std::vector<double>>("waypoint_y", std::vector<double>{});
  this->declare_parameter<std::vector<double>>("waypoint_yaw_deg", std::vector<double>{});
  this->declare_parameter<std::vector<bool>>("waypoint_detect_color", std::vector<bool>{});

  // Start lightweight one-shot readiness monitor so startup pure-green double-flash fires once Nav2 is up
  // (works even when autostart:=false and node is waiting in unconfigured state)
  nav_action_name_ = this->get_parameter("nav_action_name").as_string();
  require_nav2_lifecycle_active_ = this->get_parameter("require_nav2_lifecycle_active").as_bool();
  nav2_lifecycle_service_ = this->get_parameter("nav2_lifecycle_service").as_string();
  nav2_loc_lifecycle_service_ =
    this->get_parameter("nav2_localization_lifecycle_service").as_string();
  rgb_color_topic_ = this->get_parameter("rgb_color_topic").as_string();
  rgb_light_topic_ = this->get_parameter("rgb_light_topic").as_string();
  voice_speak_topic_ = this->get_parameter("voice_speak_topic").as_string();
  enable_rgb_light_ = this->get_parameter("enable_rgb_light").as_bool();
  enable_voice_announce_ = this->get_parameter("enable_voice_announce").as_bool();
  startup_flash_count_ = static_cast<int>(this->get_parameter("startup_flash_count").as_int());
  startup_flash_on_sec_ = this->get_parameter("startup_flash_on_sec").as_double();
  startup_flash_off_sec_ = this->get_parameter("startup_flash_off_sec").as_double();
  startup_dispatch_delay_sec_ = std::max(
    0.0, this->get_parameter("startup_dispatch_delay_sec").as_double());

  startup_nav_client_ = rclcpp_action::create_client<NavigateToPose>(this, nav_action_name_);
  if (require_nav2_lifecycle_active_ && !nav2_lifecycle_service_.empty()) {
    nav2_is_active_client_ =
      this->create_client<std_srvs::srv::Trigger>(nav2_lifecycle_service_);
  }
  if (require_nav2_lifecycle_active_ && !nav2_loc_lifecycle_service_.empty()) {
    nav2_loc_is_active_client_ =
      this->create_client<std_srvs::srv::Trigger>(nav2_loc_lifecycle_service_);
  }
  if (enable_voice_announce_) {
    voice_speak_pub_ = this->create_publisher<std_msgs::msg::String>(voice_speak_topic_, 10);
  }
  if (startup_flash_count_ > 0 && startup_flash_on_sec_ > 0.0 && enable_rgb_light_) {
    startup_rgb_color_pub_ = this->create_publisher<std_msgs::msg::ColorRGBA>(rgb_color_topic_, 10);
    startup_rgb_pub_ = this->create_publisher<std_msgs::msg::Int32>(rgb_light_topic_, 10);
  }
  startup_phase_ = StartupCuePhase::WAITING_FOR_NAV2;
  startup_ready_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(50),
    std::bind(&PatrolSchedulerNode::startupReadyTimerCallback, this));
}

PatrolSchedulerNode::~PatrolSchedulerNode()
{
  stopStartupCueImmediately();
  publishZeroVelocity();
  updateLed(LedMode::OFF, 0.0, true);
}

PatrolSchedulerNode::CallbackReturn PatrolSchedulerNode::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  frame_id_ = this->get_parameter("frame_id").as_string();
  base_frame_id_ = this->get_parameter("base_frame_id").as_string();
  nav_action_name_ = this->get_parameter("nav_action_name").as_string();
  require_nav2_lifecycle_active_ = this->get_parameter("require_nav2_lifecycle_active").as_bool();
  nav2_lifecycle_service_ = this->get_parameter("nav2_lifecycle_service").as_string();
  nav2_loc_lifecycle_service_ =
    this->get_parameter("nav2_localization_lifecycle_service").as_string();
  if (require_nav2_lifecycle_active_ && !nav2_lifecycle_service_.empty() && !nav2_is_active_client_) {
    nav2_is_active_client_ =
      this->create_client<std_srvs::srv::Trigger>(nav2_lifecycle_service_);
  }
  if (require_nav2_lifecycle_active_ && !nav2_loc_lifecycle_service_.empty() &&
    !nav2_loc_is_active_client_)
  {
    nav2_loc_is_active_client_ =
      this->create_client<std_srvs::srv::Trigger>(nav2_loc_lifecycle_service_);
  }
  estop_topic_ = this->get_parameter("estop_topic").as_string();
  safety_state_topic_ = this->get_parameter("safety_state_topic").as_string();
  odom_topic_ = this->get_parameter("odom_topic").as_string();
  odom_raw_topic_ = this->get_parameter("odom_raw_topic").as_string();
  imu_topic_ = this->get_parameter("imu_topic").as_string();
  scan_topic_ = this->get_parameter("scan_topic").as_string();
  cmd_vel_topic_ = this->get_parameter("cmd_vel_topic").as_string();
  rgb_color_topic_ = this->get_parameter("rgb_color_topic").as_string();
  rgb_light_topic_ = this->get_parameter("rgb_light_topic").as_string();
  voice_speak_topic_ = this->get_parameter("voice_speak_topic").as_string();
  voice_event_topic_ = this->get_parameter("voice_event_topic").as_string();

  enable_rgb_light_ = this->get_parameter("enable_rgb_light").as_bool();
  enable_voice_announce_ = this->get_parameter("enable_voice_announce").as_bool();
  enable_voice_control_ = this->get_parameter("enable_voice_control").as_bool();
  enable_color_detect_ = this->get_parameter("enable_color_detect").as_bool();
  color_detect_service_ = this->get_parameter("color_detect_service").as_string();
  color_detect_timeout_sec_ = std::max(
    0.2, this->get_parameter("color_detect_timeout_sec").as_double());
  exit_on_complete_ = this->get_parameter("exit_on_complete").as_bool();
  startup_flash_count_ = static_cast<int>(this->get_parameter("startup_flash_count").as_int());
  startup_flash_on_sec_ = this->get_parameter("startup_flash_on_sec").as_double();
  startup_flash_off_sec_ = this->get_parameter("startup_flash_off_sec").as_double();
  startup_dispatch_delay_sec_ = std::max(
    0.0, this->get_parameter("startup_dispatch_delay_sec").as_double());
  control_rate_hz_ = std::max(5.0, this->get_parameter("control_rate_hz").as_double());

  PatrolConfig cfg;
  cfg.loop_patrol = this->get_parameter("loop_patrol").as_bool();
  cfg.max_laps = std::max(0, static_cast<int>(this->get_parameter("max_laps").as_int()));
  cfg.goal_timeout_sec = this->get_parameter("goal_timeout_sec").as_double();
  cfg.max_retries = static_cast<int>(this->get_parameter("max_retries").as_int());
  cfg.max_consecutive_skips =
    static_cast<int>(this->get_parameter("max_consecutive_skips").as_int());
  cfg.dwell_time_sec = this->get_parameter("dwell_time_sec").as_double();
  cfg.feedback_log_interval_sec = this->get_parameter("feedback_log_interval_sec").as_double();
  cfg.auto_resume_after_estop = this->get_parameter("auto_resume_after_estop").as_bool();
  cfg.estop_resume_delay_sec = this->get_parameter("estop_resume_delay_sec").as_double();

  cfg.enable_stall_detection = this->get_parameter("enable_stall_detection").as_bool();
  cfg.stall_timeout_sec = this->get_parameter("stall_timeout_sec").as_double();
  cfg.stall_min_progress_m = this->get_parameter("stall_min_progress_m").as_double();
  cfg.stall_grace_sec = this->get_parameter("stall_grace_sec").as_double();
  cfg.stall_near_goal_ignore_m = this->get_parameter("stall_near_goal_ignore_m").as_double();
  cfg.plan_blocked_timeout_sec = this->get_parameter("plan_blocked_timeout_sec").as_double();

  cfg.enable_slip_detection = this->get_parameter("enable_slip_detection").as_bool();
  cfg.slip_timeout_sec = this->get_parameter("slip_timeout_sec").as_double();
  cfg.slip_min_odom_dist_m = this->get_parameter("slip_min_odom_dist_m").as_double();
  cfg.slip_min_odom_yaw_rad = this->get_parameter("slip_min_odom_yaw_rad").as_double();
  cfg.slip_max_scan_delta_m = this->get_parameter("slip_max_scan_delta_m").as_double();
  cfg.slip_scan_percentile = this->get_parameter("slip_scan_percentile").as_double();
  cfg.slip_min_valid_bins = static_cast<int>(this->get_parameter("slip_min_valid_bins").as_int());

  cfg.enable_imu_tilt_detection = this->get_parameter("enable_imu_tilt_detection").as_bool();
  cfg.imu_max_tilt_deg = this->get_parameter("imu_max_tilt_deg").as_double();
  cfg.imu_startup_max_tilt_deg = this->get_parameter("imu_startup_max_tilt_deg").as_double();
  cfg.imu_tilt_duration_sec = this->get_parameter("imu_tilt_duration_sec").as_double();

  cfg.enable_imu_yaw_slip_detection =
    this->get_parameter("enable_imu_yaw_slip_detection").as_bool();
  cfg.imu_yaw_slip_duration_sec = this->get_parameter("imu_yaw_slip_duration_sec").as_double();
  cfg.imu_yaw_slip_odom_min_rad_s =
    this->get_parameter("imu_yaw_slip_odom_min_rad_s").as_double();
  cfg.imu_yaw_slip_imu_max_rad_s =
    this->get_parameter("imu_yaw_slip_imu_max_rad_s").as_double();
  cfg.imu_yaw_slip_diff_rad_s = this->get_parameter("imu_yaw_slip_diff_rad_s").as_double();

  cfg.enable_imu_rotation_immunity =
    this->get_parameter("enable_imu_rotation_immunity").as_bool();
  cfg.imu_rotation_deadband_rad_s =
    this->get_parameter("imu_rotation_deadband_rad_s").as_double();
  cfg.imu_rotation_immunity_min_deg =
    this->get_parameter("imu_rotation_immunity_min_deg").as_double();

  cfg.max_estop_trips_in_window =
    static_cast<int>(this->get_parameter("max_estop_trips_in_window").as_int());
  cfg.estop_window_sec = this->get_parameter("estop_window_sec").as_double();

  cfg.yellow_alert_hold_sec = this->get_parameter("yellow_alert_hold_sec").as_double();
  cfg.voice_ack_hold_sec = this->get_parameter("voice_ack_hold_sec").as_double();

  const auto names = this->get_parameter("waypoint_names").as_string_array();
  const auto xs = this->get_parameter("waypoint_x").as_double_array();
  const auto ys = this->get_parameter("waypoint_y").as_double_array();
  const auto yaw_degs = this->get_parameter("waypoint_yaw_deg").as_double_array();
  const auto detect_colors = this->get_parameter("waypoint_detect_color").as_bool_array();

  const auto validation = buildWaypoints(names, xs, ys, yaw_degs, detect_colors);
  if (!validation.valid) {
    RCLCPP_ERROR(
      this->get_logger(),
      "Failed to configure patrol_scheduler_node: %s",
      validation.error_message.c_str());
    return CallbackReturn::FAILURE;
  }

  core_ = std::make_unique<PatrolCore>(cfg, validation.waypoints);

  nav_client_ = rclcpp_action::create_client<NavigateToPose>(this, nav_action_name_);
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  if (enable_color_detect_) {
    color_detect_client_ = this->create_client<std_srvs::srv::Trigger>(color_detect_service_);
  }

  estop_sub_ = this->create_subscription<std_msgs::msg::Bool>(
    estop_topic_, rclcpp::QoS(10),
    std::bind(&PatrolSchedulerNode::estopCallback, this, std::placeholders::_1));

  safety_state_sub_ = this->create_subscription<std_msgs::msg::String>(
    safety_state_topic_, rclcpp::QoS(1).reliable().transient_local(),
    std::bind(&PatrolSchedulerNode::safetyStateCallback, this, std::placeholders::_1));

  if (enable_voice_announce_ && !voice_speak_pub_) {
    voice_speak_pub_ = this->create_publisher<std_msgs::msg::String>(voice_speak_topic_, 10);
  }
  if (enable_voice_control_) {
    voice_event_sub_ = this->create_subscription<std_msgs::msg::String>(
      voice_event_topic_, rclcpp::QoS(10),
      std::bind(&PatrolSchedulerNode::voiceEventCallback, this, std::placeholders::_1));
  }

  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    odom_topic_, rclcpp::QoS(10),
    std::bind(&PatrolSchedulerNode::odomCallback, this, std::placeholders::_1));

  odom_raw_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    odom_raw_topic_, rclcpp::QoS(10),
    std::bind(&PatrolSchedulerNode::odomRawCallback, this, std::placeholders::_1));

  imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
    imu_topic_, rclcpp::SensorDataQoS(),
    std::bind(&PatrolSchedulerNode::imuCallback, this, std::placeholders::_1));

  scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
    scan_topic_, rclcpp::SensorDataQoS(),
    std::bind(&PatrolSchedulerNode::scanCallback, this, std::placeholders::_1));

  status_pub_ = this->create_publisher<std_msgs::msg::String>("/patrol/status", 10);
  led_color_pub_ = this->create_publisher<std_msgs::msg::String>("/patrol/led_color", 10);
  cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic_, 10);

  if (enable_rgb_light_) {
    rgb_color_pub_ = this->create_publisher<std_msgs::msg::ColorRGBA>(rgb_color_topic_, 10);
    rgb_light_pub_ = this->create_publisher<std_msgs::msg::Int32>(rgb_light_topic_, 10);
  }

  pause_srv_ = this->create_service<std_srvs::srv::Trigger>(
    "/patrol/pause",
    std::bind(
      &PatrolSchedulerNode::pauseServiceCallback, this,
      std::placeholders::_1, std::placeholders::_2));

  resume_srv_ = this->create_service<std_srvs::srv::Trigger>(
    "/patrol/resume",
    std::bind(
      &PatrolSchedulerNode::resumeServiceCallback, this,
      std::placeholders::_1, std::placeholders::_2));

  // Clear any residual LED effect remembered by STM32 from a previous session
  if (startup_phase_ != StartupCuePhase::PULSING) {
    updateLed(LedMode::OFF, 0.0, true);
  }

  RCLCPP_INFO(
    this->get_logger(),
    "Configured patrol_scheduler_node: %zu waypoints (frame=%s, max_laps=%d[0=inf], "
    "exit_on_complete=%s, timeout=%.1fs, retries=%d, "
    "stall=%.1fs[grace=%.1fs,near<=%.2fm], slip=%s[%.1fs,odom>=%.2fm/%.2frad,scanP%.0f<%.2fm], "
    "imu_tilt=%s[>=%.1fdeg/%.2fs], imu_yaw_slip=%s[odom>=%.2f&imu<=%.2f|diff>=%.2f/%.2fs], "
    "estop_lock=%d/%.0fs, rgb=%s, voice_announce=%s, voice_control=%s).",
    core_->waypoints().size(), frame_id_.c_str(),
    cfg.max_laps, exit_on_complete_ ? "true" : "false",
    cfg.goal_timeout_sec, cfg.max_retries,
    cfg.enable_stall_detection ? cfg.stall_timeout_sec : 0.0,
    cfg.stall_grace_sec, cfg.stall_near_goal_ignore_m,
    cfg.enable_slip_detection ? "on" : "off",
    cfg.slip_timeout_sec, cfg.slip_min_odom_dist_m, cfg.slip_min_odom_yaw_rad,
    cfg.slip_scan_percentile * 100.0, cfg.slip_max_scan_delta_m,
    cfg.enable_imu_tilt_detection ? "on" : "off",
    cfg.imu_max_tilt_deg, cfg.imu_tilt_duration_sec,
    cfg.enable_imu_yaw_slip_detection ? "on" : "off",
    cfg.imu_yaw_slip_odom_min_rad_s, cfg.imu_yaw_slip_imu_max_rad_s,
    cfg.imu_yaw_slip_diff_rad_s, cfg.imu_yaw_slip_duration_sec,
    cfg.max_estop_trips_in_window, cfg.estop_window_sec,
    enable_rgb_light_ ? "on" : "off",
    enable_voice_announce_ ? "on" : "off",
    enable_voice_control_ ? "on" : "off");

  if (!this->get_parameter("autostart").as_bool()) {
    RCLCPP_INFO(
      this->get_logger(),
      "[待命] 巡检节点配置完成（当前 inactive），等待手动激活后发车。");
  }

  return CallbackReturn::SUCCESS;
}

PatrolSchedulerNode::CallbackReturn PatrolSchedulerNode::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (!core_) {
    RCLCPP_ERROR(this->get_logger(), "Cannot activate before configure.");
    return CallbackReturn::FAILURE;
  }

  if (status_pub_) {
    status_pub_->on_activate();
  }
  if (led_color_pub_) {
    led_color_pub_->on_activate();
  }

  is_active_ = true;
  pending_activate_ = true;
  exit_scheduled_ = false;
  exit_ready_sec_ = 0.0;
  deferred_send_goal_ = false;
  deferred_cancel_goal_ = false;
  suppress_next_goal_speak_ = false;
  led_initialized_ = false;
  last_feedback_log_sec_ = -1e9;
  last_status_pub_sec_ = -1e9;
  last_nav_wait_log_sec_ = -1e9;
  last_scan_proc_sec_ = -1e9;
  logged_startup_voice_wait_ = false;

  // Ensure LED starts cleanly OFF when activated (and clear any residual factory effect)
  updateLed(LedMode::OFF, 0.0, true);

  const auto period = std::chrono::duration<double>(1.0 / control_rate_hz_);
  timer_ = this->create_wall_timer(
    std::chrono::duration_cast<std::chrono::milliseconds>(period),
    std::bind(&PatrolSchedulerNode::timerCallback, this));

  const double now_sec = this->now().seconds();
  pollNav2LifecycleActive();
  if (now_sec > 0.0 && isNav2ReadyForDispatch() && isStartupCueAndDelayComplete()) {
    pending_activate_ = false;
    if (has_safety_state_msg_) {
      core_->onSafetyState(latest_safety_state_);
    }
    if (has_estop_msg_) {
      (void)core_->onSafetyEstop(latest_estop_, now_sec);
    }
    const PatrolDecision decision = core_->onActivate(now_sec);
    executeDecision(decision, now_sec);
    publishStatus(now_sec, true);
  } else {
    if (now_sec > 0.0 && isNav2ReadyForDispatch()) {
      RCLCPP_INFO(
        this->get_logger(),
        "Patrol node activated; waiting for initialization cue and %.1fs voice settle before first waypoint...",
        enable_voice_announce_ ? startup_dispatch_delay_sec_ : 0.0);
    } else {
      RCLCPP_INFO(
        this->get_logger(),
        "Patrol node activated; waiting for valid clock, %s action server, and %s=true...",
        nav_action_name_.c_str(),
        require_nav2_lifecycle_active_ ? nav2_lifecycle_service_.c_str() : "(disabled)");
    }
    publishStatus(std::max(0.0, now_sec), true);
  }

  return CallbackReturn::SUCCESS;
}

PatrolSchedulerNode::CallbackReturn PatrolSchedulerNode::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  is_active_ = false;
  pending_activate_ = false;
  deferred_send_goal_ = false;
  deferred_cancel_goal_ = false;
  suppress_next_goal_speak_ = false;
  nav2_lifecycle_active_ = false;
  nav2_is_active_req_in_flight_ = false;
  nav2_loc_lifecycle_active_ = false;
  nav2_loc_is_active_req_in_flight_ = false;

  if (timer_) {
    timer_->cancel();
    timer_.reset();
  }

  const double now_sec = std::max(0.0, this->now().seconds());
  if (core_) {
    const PatrolDecision decision = core_->onDeactivate(now_sec);
    if (decision.cancel_goal) {
      cancelActiveGoal();
    }
    publishZeroVelocity();
    updateLed(LedMode::OFF, now_sec, true);
    publishStatus(now_sec, true);
  } else {
    cancelActiveGoal();
    publishZeroVelocity();
    updateLed(LedMode::OFF, now_sec, true);
  }

  stopStartupCueImmediately();
  cancelColorDetectionTracking();

  if (status_pub_) {
    status_pub_->on_deactivate();
  }
  if (led_color_pub_) {
    led_color_pub_->on_deactivate();
  }

  RCLCPP_INFO(
    this->get_logger(),
    "[已停用] 已取消当前目标并保留断点（灯带已关闭），等待重新激活后从断点继续，或执行关闭退出。");
  return CallbackReturn::SUCCESS;
}

PatrolSchedulerNode::CallbackReturn PatrolSchedulerNode::on_cleanup(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  is_active_ = false;
  pending_activate_ = false;
  deferred_send_goal_ = false;
  deferred_cancel_goal_ = false;
  if (timer_) {
    timer_->cancel();
    timer_.reset();
  }
  cancelActiveGoal();
  cancelColorDetectionTracking();
  updateLed(LedMode::OFF, 0.0, true);

  pause_srv_.reset();
  resume_srv_.reset();
  color_detect_client_.reset();
  estop_sub_.reset();
  safety_state_sub_.reset();
  voice_event_sub_.reset();
  odom_sub_.reset();
  odom_raw_sub_.reset();
  imu_sub_.reset();
  scan_sub_.reset();
  tf_listener_.reset();
  tf_buffer_.reset();
  nav_client_.reset();
  status_pub_.reset();
  led_color_pub_.reset();
  cmd_vel_pub_.reset();
  rgb_color_pub_.reset();
  rgb_light_pub_.reset();
  core_.reset();
  has_estop_msg_ = false;
  latest_estop_ = false;
  has_safety_state_msg_ = false;
  latest_safety_state_.clear();
  nav2_lifecycle_active_ = false;
  nav2_is_active_req_in_flight_ = false;
  nav2_loc_lifecycle_active_ = false;
  nav2_loc_is_active_req_in_flight_ = false;

  RCLCPP_INFO(this->get_logger(), "Patrol scheduler cleaned up.");
  return CallbackReturn::SUCCESS;
}

PatrolSchedulerNode::CallbackReturn PatrolSchedulerNode::on_shutdown(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  is_active_ = false;
  pending_activate_ = false;
  deferred_send_goal_ = false;
  deferred_cancel_goal_ = false;
  if (timer_) {
    timer_->cancel();
    timer_.reset();
  }
  stopStartupCueImmediately();
  cancelColorDetectionTracking();
  cancelActiveGoal();
  publishZeroVelocity();
  updateLed(LedMode::OFF, 0.0, true);

  RCLCPP_INFO(this->get_logger(), "Patrol scheduler shut down cleanly (Zero vel & LED OFF).");
  return CallbackReturn::SUCCESS;
}

void PatrolSchedulerNode::timerCallback()
{
  if (!is_active_ || !core_) {
    return;
  }

  const double now_sec = this->now().seconds();
  if (now_sec <= 0.0) {
    return;
  }

  if (pending_activate_) {
    pollNav2LifecycleActive();
    if (!isNav2ReadyForDispatch()) {
      if ((now_sec - last_nav_wait_log_sec_) >= 2.0) {
        last_nav_wait_log_sec_ = now_sec;
        const bool action_ready = (nav_client_ && nav_client_->action_server_is_ready());
        const bool nav_ready =
          (!require_nav2_lifecycle_active_ || nav2_lifecycle_service_.empty() ||
          nav2_lifecycle_active_);
        const bool loc_ready =
          (!require_nav2_lifecycle_active_ || nav2_loc_lifecycle_service_.empty() ||
          nav2_loc_lifecycle_active_);
        RCLCPP_INFO(
          this->get_logger(),
          "[等待Nav2就绪] action(%s)=%s, nav_lifecycle=%s, loc_lifecycle=%s...",
          nav_action_name_.c_str(), action_ready ? "ready" : "waiting",
          nav_ready ? "active" : "waiting",
          loc_ready ? "active" : "waiting");
      }
      publishStatus(now_sec, false);
      return;
    }

    if (!isStartupCueAndDelayComplete()) {
      if (!logged_startup_voice_wait_) {
        logged_startup_voice_wait_ = true;
        if (enable_voice_announce_ && startup_dispatch_delay_sec_ > 0.0) {
          RCLCPP_INFO(
            this->get_logger(),
            "[就绪等待] 等待系统初始化语音播报完成后 %.1f 秒再启动巡检...",
            startup_dispatch_delay_sec_);
        }
      }
      publishStatus(now_sec, false);
      return;
    }

    pending_activate_ = false;
    if (has_safety_state_msg_) {
      core_->onSafetyState(latest_safety_state_);
    }
    if (has_estop_msg_) {
      (void)core_->onSafetyEstop(latest_estop_, now_sec);
    }
    const PatrolDecision decision = core_->onActivate(now_sec);
    executeDecision(decision, now_sec);
    publishStatus(now_sec, true);
    return;
  }

  // Execute deferred action client calls safely outside rclcpp_action callback locks
  if (deferred_cancel_goal_) {
    deferred_cancel_goal_ = false;
    cancelActiveGoal();
  }
  if (deferred_send_goal_) {
    if (now_sec >= deferred_send_ready_sec_) {
      deferred_send_goal_ = false;
      sendWaypointGoal(deferred_goal_index_, now_sec);
    }
    publishStatus(now_sec, false);
    return;
  }

  checkColorDetectionTimeout(now_sec);

  if (tf_buffer_ && core_->state() == PatrolState::NAVIGATING) {
    try {
      const auto tf_msg = tf_buffer_->lookupTransform(
        frame_id_, base_frame_id_, tf2::TimePointZero);
      core_->onMapPose(
        tf_msg.transform.translation.x,
        tf_msg.transform.translation.y,
        now_sec);
    } catch (const tf2::TransformException &) {
      // TF temporarily unavailable -> PatrolCore falls back safely
    }
  }

  const PatrolDecision decision = core_->tick(now_sec);
  executeDecision(decision, now_sec);
  publishStatus(now_sec, decision.state != decision.previous_state);

  // Cleanly exit once patrol completes (when exit_on_complete:=true)
  if (core_->state() == PatrolState::COMPLETED) {
    if (!exit_on_complete_) {
      if (decision.previous_state != PatrolState::COMPLETED) {
        RCLCPP_INFO(
          this->get_logger(),
          "[已完成-常驻待命] 全部巡检圈数已完成，机器人已停稳熄灯；等待手动触发新一轮巡检或退出。");
      }
    } else {
      if (!exit_scheduled_) {
        exit_scheduled_ = true;
        exit_ready_sec_ = now_sec + 0.3;
        publishStatus(now_sec, true);
      } else if (now_sec >= exit_ready_sec_) {
        RCLCPP_INFO(
          this->get_logger(),
          "全部巡检圈数已完成（exit_on_complete=true），正在自动退出并收尾...");
        publishZeroVelocity();
        updateLed(LedMode::OFF, now_sec, true);
        if (timer_) {
          timer_->cancel();
        }
        rclcpp::shutdown();
      }
    }
  }
}

void PatrolSchedulerNode::estopCallback(const std_msgs::msg::Bool::SharedPtr msg)
{
  latest_estop_ = msg->data;
  has_estop_msg_ = true;

  if (!is_active_ || !core_ || pending_activate_) {
    return;
  }

  const double now_sec = this->now().seconds();
  if (now_sec <= 0.0) {
    return;
  }

  const PatrolDecision decision = core_->onSafetyEstop(msg->data, now_sec);
  executeDecision(decision, now_sec);
  if (decision.state != decision.previous_state || decision.alert_event != AlertEvent::NONE) {
    publishStatus(now_sec, true);
  }
}

void PatrolSchedulerNode::safetyStateCallback(const std_msgs::msg::String::SharedPtr msg)
{
  latest_safety_state_ = msg->data;
  has_safety_state_msg_ = true;

  if (!core_) {
    return;
  }
  const bool prev_drift = core_->isSafetyDriftHold();
  core_->onSafetyState(msg->data);
  const bool now_drift = core_->isSafetyDriftHold();

  if (!is_active_ || pending_activate_) {
    return;
  }

  if (!prev_drift && now_drift) {
    publishVoiceSpeak("alarm");
  }

  const double now_sec = this->now().seconds();
  if (now_sec > 0.0) {
    updateLed(core_->currentLedMode(now_sec), now_sec, false);
  }
}

void PatrolSchedulerNode::voiceEventCallback(const std_msgs::msg::String::SharedPtr msg)
{
  if (!enable_voice_control_ || !is_active_ || !core_ || pending_activate_ || exit_scheduled_ || !msg) {
    return;
  }

  const std::string & event_name = msg->data;
  if (event_name.empty() || event_name == "sleep") {
    return;
  }

  const double now_sec = this->now().seconds();
  if (now_sec <= 0.0) {
    return;
  }

  if (event_name == "wakeup") {
    const PatrolDecision decision = core_->onVoiceWakeup(now_sec);
    if (decision.led_mode == LedMode::VOICE_ACK_WHITE) {
      if (!decision.event_message.empty()) {
        RCLCPP_INFO(this->get_logger(), "%s", decision.event_message.c_str());
      }
      updateLed(decision.led_mode, now_sec, false);
    }
    return;
  }

  if (event_name == "cmd:stop") {
    bool accepted = false;
    std::string message;
    const PatrolDecision decision = core_->onVoiceStop(now_sec, accepted, message);
    if (!accepted) {
      RCLCPP_WARN(this->get_logger(), "%s", message.c_str());
      return;
    }
    suppress_next_goal_speak_ = false;
    if (decision.cancel_goal) {
      publishZeroVelocity();
    }
    executeDecision(decision, now_sec);
    publishStatus(now_sec, true);
    return;
  }

  std::size_t target_index = 0;
  if (!resolveVoiceWaypointIndex(event_name, core_->waypoints(), target_index)) {
    RCLCPP_DEBUG(
      this->get_logger(),
      "Ignoring non-patrol /voice/event '%s'.", event_name.c_str());
    return;
  }

  bool accepted = false;
  std::string message;
  const PatrolDecision decision =
    core_->onVoiceGoToWaypoint(target_index, now_sec, accepted, message);
  if (!accepted) {
    RCLCPP_WARN(this->get_logger(), "%s", message.c_str());
    return;
  }

  if (decision.previous_state == PatrolState::DWELLING &&
    decision.state != PatrolState::DWELLING)
  {
    cancelColorDetectionTracking();
  }

  if (decision.state == PatrolState::DWELLING &&
    decision.previous_state != PatrolState::DWELLING &&
    decision.alert_event == AlertEvent::WAYPOINT_REACHED &&
    core_)
  {
    startColorDetectionForWaypoint(core_->currentIndex(), now_sec);
  }

  if (decision.send_goal) {
    suppress_next_goal_speak_ = true;
    suppress_speak_goal_index_ = decision.goal_index;
  }
  const double delay_sec = decision.cancel_goal ? 0.15 : 0.0;
  executeDecision(decision, now_sec, false, delay_sec);
  publishStatus(now_sec, true);
}

void PatrolSchedulerNode::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  if (!core_ || !msg) {
    return;
  }
  const double now_sec = this->now().seconds();
  if (now_sec <= 0.0) {
    return;
  }
  const auto & p = msg->pose.pose.position;
  const auto & q = msg->pose.pose.orientation;
  const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  const double yaw = std::atan2(siny_cosp, cosy_cosp);
  core_->onOdometry(p.x, p.y, yaw, now_sec);
}

void PatrolSchedulerNode::odomRawCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  if (!core_ || !msg) {
    return;
  }
  const double now_sec = this->now().seconds();
  if (now_sec <= 0.0) {
    return;
  }
  core_->onOdomRaw(msg->twist.twist.angular.z, now_sec);
}

void PatrolSchedulerNode::imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
{
  if (!core_ || !msg) {
    return;
  }
  const double now_sec = this->now().seconds();
  if (now_sec <= 0.0) {
    return;
  }
  const auto & q = msg->orientation;
  core_->onImu(q.w, q.x, q.y, q.z, msg->angular_velocity.z, now_sec);
}

void PatrolSchedulerNode::scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
  if (!is_active_ || !core_ || !msg) {
    return;
  }
  const double now_sec = this->now().seconds();
  if (now_sec <= 0.0 || (now_sec - last_scan_proc_sec_) < 0.2) {
    return;
  }
  last_scan_proc_sec_ = now_sec;

  const auto binned = binLaserScan(
    msg->ranges,
    static_cast<double>(msg->angle_min),
    static_cast<double>(msg->angle_increment),
    static_cast<double>(msg->range_min),
    static_cast<double>(msg->range_max));
  core_->onLaserScan(binned, now_sec);
}

void PatrolSchedulerNode::pauseServiceCallback(
  const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
  std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  if (!is_active_ || !core_) {
    response->success = false;
    response->message = "Patrol node is not active.";
    return;
  }

  const double now_sec = std::max(0.0, this->now().seconds());
  if (pending_activate_) {
    pending_activate_ = false;
    response->success = true;
    response->message = "Paused before first goal dispatch.";
    return;
  }

  const PatrolDecision decision = core_->onUserPause(now_sec);
  executeDecision(decision, now_sec);
  publishStatus(now_sec, true);

  response->success = true;
  response->message = decision.event_message.empty()
    ? ("State is " + stateToString(core_->state()))
    : decision.event_message;
}

void PatrolSchedulerNode::resumeServiceCallback(
  const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
  std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  if (!is_active_ || !core_) {
    response->success = false;
    response->message = "Patrol node is not active; activate lifecycle first.";
    return;
  }

  const double now_sec = std::max(0.0, this->now().seconds());
  if (now_sec <= 0.0 || !nav_client_ || !nav_client_->action_server_is_ready()) {
    pending_activate_ = true;
    response->success = false;
    response->message = "Waiting for valid clock and Nav2 action server.";
    return;
  }

  const PatrolState prev_state = core_->state();
  bool accepted = false;
  std::string message;
  const PatrolDecision decision = core_->onUserResume(now_sec, accepted, message);
  if (accepted) {
    if (prev_state == PatrolState::FAULT_LOCKED) {
      publishVoiceSpeak("light_off");
    }
    executeDecision(decision, now_sec);
    publishStatus(now_sec, true);
  }

  response->success = accepted;
  response->message = message;
}

void PatrolSchedulerNode::executeDecision(
  const PatrolDecision & decision, double now_sec,
  bool defer_action_calls, double send_delay_sec)
{
  if (!decision.event_message.empty()) {
    switch (decision.alert_event) {
      case AlertEvent::STUCK_FAULT_LOCK:
      case AlertEvent::FREQUENT_ESTOP_LOCK:
        RCLCPP_ERROR(this->get_logger(), "%s", decision.event_message.c_str());
        break;
      case AlertEvent::WAYPOINT_BLOCKED_SKIP:
        RCLCPP_WARN(this->get_logger(), "%s", decision.event_message.c_str());
        break;
      case AlertEvent::WAYPOINT_REACHED:
      case AlertEvent::NONE:
        RCLCPP_INFO(this->get_logger(), "%s", decision.event_message.c_str());
        break;
    }
  }

  if (decision.cancel_goal) {
    deferred_send_goal_ = false;
    if (!decision.send_goal) {
      suppress_next_goal_speak_ = false;
    }
    if (defer_action_calls) {
      deferred_cancel_goal_ = true;
    } else {
      cancelActiveGoal();
    }
    if (decision.state == PatrolState::FAULT_LOCKED) {
      publishZeroVelocity();
    }
  }

  updateLed(decision.led_mode, now_sec, decision.alert_event != AlertEvent::NONE);

  if (decision.alert_event == AlertEvent::STUCK_FAULT_LOCK ||
    decision.alert_event == AlertEvent::FREQUENT_ESTOP_LOCK)
  {
    publishVoiceSpeak("alarm");
  }

  if (decision.state == PatrolState::COMPLETED && decision.previous_state != PatrolState::COMPLETED) {
    publishVoiceSpeak("completed");
  }

  if (decision.previous_state == PatrolState::DWELLING &&
    decision.state != PatrolState::DWELLING)
  {
    cancelColorDetectionTracking();
  }

  if (decision.state == PatrolState::DWELLING &&
    decision.previous_state != PatrolState::DWELLING &&
    decision.alert_event == AlertEvent::WAYPOINT_REACHED &&
    core_)
  {
    startColorDetectionForWaypoint(core_->currentIndex(), now_sec);
  }

  if (decision.send_goal) {
    if (defer_action_calls || send_delay_sec > 0.0) {
      deferred_send_goal_ = true;
      deferred_goal_index_ = decision.goal_index;
      deferred_send_ready_sec_ = now_sec + std::max(0.0, send_delay_sec);
    } else {
      sendWaypointGoal(decision.goal_index, now_sec);
    }
  }
}

void PatrolSchedulerNode::sendWaypointGoal(std::size_t waypoint_index, double now_sec)
{
  if (!core_ || waypoint_index >= core_->waypoints().size() || !nav_client_) {
    return;
  }

  const Waypoint & wp = core_->waypoints()[waypoint_index];
  NavigateToPose::Goal goal_msg;
  goal_msg.pose.header.frame_id = frame_id_;
  goal_msg.pose.header.stamp = this->now();
  goal_msg.pose.pose.position.x = wp.x;
  goal_msg.pose.pose.position.y = wp.y;
  goal_msg.pose.pose.position.z = 0.0;
  goal_msg.pose.pose.orientation = yawDegToQuaternion(wp.yaw_deg);

  const std::uint64_t seq = ++active_goal_seq_;
  active_goal_handle_.reset();
  last_feedback_log_sec_ = -1e9;

  const bool suppress_speak =
    (suppress_next_goal_speak_ && suppress_speak_goal_index_ == waypoint_index);
  suppress_next_goal_speak_ = false;
  if (!suppress_speak) {
    const std::string speak_key = waypointSpeakKey(waypoint_index, core_->waypoints());
    if (!speak_key.empty()) {
      publishVoiceSpeak(speak_key);
    }
  }

  RCLCPP_INFO(
    this->get_logger(),
    "Dispatching waypoint [%zu/%zu] '%s' -> (x=%.2f, y=%.2f, yaw=%.1f deg) in '%s'",
    waypoint_index + 1, core_->waypoints().size(),
    wp.name.c_str(), wp.x, wp.y, wp.yaw_deg, frame_id_.c_str());

  auto send_goal_options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();

  send_goal_options.goal_response_callback =
    [this, seq](const GoalHandleNav::SharedPtr & goal_handle)
    {
      if (!is_active_ || !core_ || seq != active_goal_seq_) {
        return;
      }
      if (!goal_handle) {
        const double t = std::max(0.0, this->now().seconds());
        RCLCPP_WARN(
          this->get_logger(),
          "NavigateToPose goal was rejected by server (will back off 2.0s before retry).");
        const PatrolDecision d = core_->onGoalRejected(t);
        // Defer async_send_goal out of goal_response_callback to prevent rclcpp_action mutex deadlock
        executeDecision(d, t, true, 2.0);
        publishStatus(t, true);
        return;
      }
      active_goal_handle_ = goal_handle;
    };

  send_goal_options.feedback_callback =
    [this, seq, waypoint_index](
      GoalHandleNav::SharedPtr goal_handle,
      const std::shared_ptr<const NavigateToPose::Feedback> feedback)
    {
      if (!is_active_ || !core_ || seq != active_goal_seq_ || !feedback || !goal_handle) {
        return;
      }
      if (active_goal_handle_ &&
        goal_handle->get_goal_id() != active_goal_handle_->get_goal_id())
      {
        return;
      }
      const double t = this->now().seconds();
      if (t <= 0.0) {
        return;
      }

      const double dist = static_cast<double>(feedback->distance_remaining);
      (void)core_->onGoalFeedback(dist, t);

      if ((t - last_feedback_log_sec_) >= core_->config().feedback_log_interval_sec) {
        last_feedback_log_sec_ = t;
        const Waypoint & cur_wp = core_->waypoints()[waypoint_index];
        RCLCPP_INFO(
          this->get_logger(),
          "waypoint [%zu/%zu] '%s' distance_remaining: %.2f m (elapsed: %.1f s)",
          waypoint_index + 1, core_->waypoints().size(),
          cur_wp.name.c_str(), dist, core_->goalElapsedSec(t));
      }
    };

  send_goal_options.result_callback =
    [this, seq](const GoalHandleNav::WrappedResult & result)
    {
      if (!is_active_ || !core_ || seq != active_goal_seq_) {
        return;
      }
      active_goal_handle_.reset();

      GoalResultStatus status = GoalResultStatus::UNKNOWN;
      switch (result.code) {
        case rclcpp_action::ResultCode::SUCCEEDED:
          status = GoalResultStatus::SUCCEEDED;
          break;
        case rclcpp_action::ResultCode::ABORTED:
          status = GoalResultStatus::ABORTED;
          break;
        case rclcpp_action::ResultCode::CANCELED:
          status = GoalResultStatus::CANCELED;
          break;
        default:
          status = GoalResultStatus::UNKNOWN;
          break;
      }

      const double t = std::max(0.0, this->now().seconds());
      const PatrolDecision d = core_->onGoalResult(status, t);
      // Defer action calls out of result_callback to avoid any rclcpp_action re-entrancy lock issue
      executeDecision(d, t, true, 0.0);
      publishStatus(t, true);
    };

  (void)now_sec;
  nav_client_->async_send_goal(goal_msg, send_goal_options);
}

void PatrolSchedulerNode::cancelActiveGoal()
{
  ++active_goal_seq_;
  if (nav_client_ && active_goal_handle_) {
    nav_client_->async_cancel_goal(active_goal_handle_);
    active_goal_handle_.reset();
  }
}

void PatrolSchedulerNode::publishZeroVelocity()
{
  if (!cmd_vel_pub_) {
    return;
  }
  geometry_msgs::msg::Twist zero;
  for (int i = 0; i < 3; ++i) {
    cmd_vel_pub_->publish(zero);
  }
}

void PatrolSchedulerNode::startColorDetectionForWaypoint(
  std::size_t waypoint_index, double now_sec)
{
  if (!enable_color_detect_ || !color_detect_client_ || !core_ ||
    waypoint_index >= core_->waypoints().size())
  {
    return;
  }

  const Waypoint & wp = core_->waypoints()[waypoint_index];
  if (!wp.detect_color) {
    return;
  }

  if (!color_detect_client_->service_is_ready()) {
    RCLCPP_WARN(
      this->get_logger(),
      "[颜色识别降级] 航点 '%s' 视觉服务 '%s' 离线，跳过本次识别并继续巡检。",
      wp.name.c_str(), color_detect_service_.c_str());
    return;
  }

  const std::uint64_t seq = ++color_detect_seq_;
  color_detect_in_flight_ = true;
  color_detect_deadline_sec_ = now_sec + color_detect_timeout_sec_;
  color_detect_wp_name_ = wp.name;

  auto req = std::make_shared<std_srvs::srv::Trigger::Request>();
  RCLCPP_INFO(
    this->get_logger(),
    "[颜色识别] 航点 '%s' 异步触发 '%s'（超时 %.1fs）...",
    wp.name.c_str(), color_detect_service_.c_str(), color_detect_timeout_sec_);

  color_detect_client_->async_send_request(
    req,
    [this, seq, wp_name = wp.name](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future)
    {
      if (!is_active_ || !color_detect_in_flight_ || seq != color_detect_seq_) {
        return;
      }
      color_detect_in_flight_ = false;
      try {
        const auto resp = future.get();
        if (!resp) {
          RCLCPP_WARN(
            this->get_logger(),
            "[颜色识别] 航点 '%s' 返回空响应，跳过播报。", wp_name.c_str());
          return;
        }
        if (resp->success) {
          const std::string speak_key = colorResultToVoiceSpeakKey(resp->message);
          RCLCPP_INFO(
            this->get_logger(),
            "[颜色识别成功] 航点 '%s' -> '%s' (voice_key='%s')",
            wp_name.c_str(), resp->message.c_str(), speak_key.c_str());
          if (!speak_key.empty()) {
            publishVoiceSpeak(speak_key);
          }
        } else {
          RCLCPP_INFO(
            this->get_logger(),
            "[颜色识别未命中] 航点 '%s' -> '%s'（success=false，不播报）",
            wp_name.c_str(), resp->message.c_str());
        }
      } catch (const std::exception & exc) {
        RCLCPP_WARN(
          this->get_logger(),
          "[颜色识别异常] 航点 '%s' 异步回调异常: %s，已降级跳过。",
          wp_name.c_str(), exc.what());
      }
    });
}

void PatrolSchedulerNode::checkColorDetectionTimeout(double now_sec)
{
  if (!color_detect_in_flight_) {
    return;
  }
  if (now_sec >= color_detect_deadline_sec_) {
    color_detect_in_flight_ = false;
    ++color_detect_seq_;
    RCLCPP_WARN(
      this->get_logger(),
      "[颜色识别超时] 航点 '%s' 超过 %.1fs 未返回，降级跳过并继续巡检。",
      color_detect_wp_name_.c_str(), color_detect_timeout_sec_);
  }
}

void PatrolSchedulerNode::cancelColorDetectionTracking()
{
  if (color_detect_in_flight_) {
    color_detect_in_flight_ = false;
    ++color_detect_seq_;
  }
}

void PatrolSchedulerNode::startupReadyTimerCallback()
{
  if (startup_phase_ == StartupCuePhase::DONE) {
    finishStartupCue();
    return;
  }

  const auto now_wall = std::chrono::steady_clock::now();

  if (startup_phase_ == StartupCuePhase::WAITING_FOR_NAV2) {
    pollNav2LifecycleActive();
    if (!isNav2ReadyForStartup()) {
      return;
    }
    startup_dds_wait_start_ = now_wall;
    startup_phase_ = StartupCuePhase::WAITING_FOR_DDS;
  }

  if (startup_phase_ == StartupCuePhase::WAITING_FOR_DDS) {
    const bool rgb_ready =
      (!startup_rgb_color_pub_ || startup_rgb_color_pub_->get_subscription_count() > 0);
    const bool voice_ready =
      (!voice_speak_pub_ || voice_speak_pub_->get_subscription_count() > 0);
    const double waited_sec =
      std::chrono::duration<double>(now_wall - startup_dds_wait_start_).count();

    if ((!rgb_ready || !voice_ready) && waited_sec < 1.5) {
      return;
    }
    if (waited_sec < 0.30) {
      return;
    }

    publishVoiceSpeak("startup_ready");
    startup_ready_wall_ = now_wall;
    startup_ready_recorded_ = true;

    const bool has_hw_cue =
      (startup_flash_count_ > 0 && startup_flash_on_sec_ > 0.0 && startup_rgb_color_pub_);

    if (has_hw_cue) {
      if (startup_rgb_pub_) {
        std_msgs::msg::Int32 clear_msg;
        clear_msg.data = 0;
        startup_rgb_pub_->publish(clear_msg);
      }
      if (is_active_) {
        RCLCPP_INFO(
          this->get_logger(),
          "[就绪] Nav2 导航栈与巡检节点已全部启动完成（纯绿灯双闪 %d 次）。",
          startup_flash_count_);
      } else {
        RCLCPP_INFO(
          this->get_logger(),
          "[就绪] Nav2 导航栈与巡检节点已全部启动完成（纯绿灯双闪 %d 次），当前处于待命状态，确认定位后可手动配置并激活发车。",
          startup_flash_count_);
      }
    } else if (is_active_) {
      RCLCPP_INFO(
        this->get_logger(),
        "[就绪] Nav2 导航栈与巡检节点已全部启动完成。");
    } else {
      RCLCPP_INFO(
        this->get_logger(),
        "[就绪] Nav2 导航栈与巡检节点已全部启动完成，当前处于待命状态，确认定位后可手动配置并激活发车。");
    }

    if (has_hw_cue) {
      startup_pulses_remaining_ = startup_flash_count_ - 1;
      setStartupCueHardware(true);
      startup_pulse_on_ = true;
      startup_next_toggle_wall_ = now_wall +
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
          std::chrono::duration<double>(startup_flash_on_sec_));
      startup_phase_ = StartupCuePhase::PULSING;
    } else {
      finishStartupCue();
    }
    return;
  }

  if (startup_phase_ == StartupCuePhase::PULSING) {
    if (now_wall < startup_next_toggle_wall_) {
      return;
    }

    if (startup_pulse_on_) {
      setStartupCueHardware(false);
      startup_pulse_on_ = false;
      if (startup_pulses_remaining_ > 0) {
        startup_next_toggle_wall_ = now_wall +
          std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(std::max(0.05, startup_flash_off_sec_)));
      } else {
        finishStartupCue();
      }
    } else if (startup_pulses_remaining_ > 0) {
      --startup_pulses_remaining_;
      setStartupCueHardware(true);
      startup_pulse_on_ = true;
      startup_next_toggle_wall_ = now_wall +
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
          std::chrono::duration<double>(startup_flash_on_sec_));
    } else {
      finishStartupCue();
    }
  }
}

void PatrolSchedulerNode::pollNav2LifecycleActive()
{
  if (!require_nav2_lifecycle_active_) {
    return;
  }

  const auto now_wall = std::chrono::steady_clock::now();
  auto poll_one =
    [this, now_wall](
      const rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr & client,
      const std::string & service_name,
      bool & active_flag,
      bool & in_flight_flag,
      std::chrono::steady_clock::time_point & last_poll_wall,
      std::chrono::steady_clock::time_point & req_sent_wall)
    {
      if (active_flag || !client) {
        return;
      }
      if (in_flight_flag) {
        const double req_age =
          std::chrono::duration<double>(now_wall - req_sent_wall).count();
        if (req_age < 3.0) {
          return;
        }
        in_flight_flag = false;
      }
      if (last_poll_wall.time_since_epoch().count() != 0) {
        const double since_last =
          std::chrono::duration<double>(now_wall - last_poll_wall).count();
        if (since_last < 0.5) {
          return;
        }
      }
      if (!client->service_is_ready()) {
        return;
      }

      last_poll_wall = now_wall;
      req_sent_wall = now_wall;
      in_flight_flag = true;

      auto req = std::make_shared<std_srvs::srv::Trigger::Request>();
      client->async_send_request(
        req,
        [this, service_name, &active_flag, &in_flight_flag](
          rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future)
        {
          in_flight_flag = false;
          try {
            const auto resp = future.get();
            if (resp && resp->success) {
              if (!active_flag) {
                active_flag = true;
                RCLCPP_INFO(
                  this->get_logger(),
                  "[就绪校验] %s 返回 ACTIVE。",
                  service_name.c_str());
              }
            }
          } catch (const std::exception &) {
            // Retry on next poll tick
          }
        });
    };

  poll_one(
    nav2_is_active_client_, nav2_lifecycle_service_,
    nav2_lifecycle_active_, nav2_is_active_req_in_flight_,
    last_nav2_active_poll_wall_, nav2_active_req_sent_wall_);

  poll_one(
    nav2_loc_is_active_client_, nav2_loc_lifecycle_service_,
    nav2_loc_lifecycle_active_, nav2_loc_is_active_req_in_flight_,
    last_nav2_loc_active_poll_wall_, nav2_loc_active_req_sent_wall_);
}

bool PatrolSchedulerNode::isNav2ReadyForStartup() const
{
  const bool action_ready =
    (startup_nav_client_ && startup_nav_client_->action_server_is_ready());
  const bool nav_ready =
    (!require_nav2_lifecycle_active_ || nav2_lifecycle_service_.empty() ||
    nav2_lifecycle_active_);
  const bool loc_ready =
    (!require_nav2_lifecycle_active_ || nav2_loc_lifecycle_service_.empty() ||
    nav2_loc_lifecycle_active_);
  return action_ready && nav_ready && loc_ready;
}

bool PatrolSchedulerNode::isNav2ReadyForDispatch() const
{
  const bool action_ready = (nav_client_ && nav_client_->action_server_is_ready());
  const bool nav_ready =
    (!require_nav2_lifecycle_active_ || nav2_lifecycle_service_.empty() ||
    nav2_lifecycle_active_);
  const bool loc_ready =
    (!require_nav2_lifecycle_active_ || nav2_loc_lifecycle_service_.empty() ||
    nav2_loc_lifecycle_active_);
  return action_ready && nav_ready && loc_ready;
}

void PatrolSchedulerNode::setStartupCueHardware(bool on)
{
  if (core_ && is_active_) {
    const double t = std::max(0.0, this->now().seconds());
    const LedMode cur_mode = core_->currentLedMode(t);
    if (cur_mode != LedMode::OFF) {
      updateLed(cur_mode, t, true);
      return;
    }
  }

  if (led_color_pub_ && led_color_pub_->is_activated()) {
    std_msgs::msg::String color_msg;
    color_msg.data = on ? "ready_green" : "off";
    led_color_pub_->publish(color_msg);
  }

  if (startup_rgb_color_pub_) {
    std_msgs::msg::ColorRGBA msg;
    msg.r = 0.0F;
    msg.g = on ? 1.0F : 0.0F;
    msg.b = 0.0F;
    msg.a = 1.0F;
    startup_rgb_color_pub_->publish(msg);
  }
}

void PatrolSchedulerNode::finishStartupCue()
{
  startup_phase_ = StartupCuePhase::DONE;
  startup_pulse_on_ = false;
  startup_pulses_remaining_ = 0;
  if (startup_ready_timer_) {
    startup_ready_timer_->cancel();
    startup_ready_timer_.reset();
  }
  startup_nav_client_.reset();
  startup_rgb_color_pub_.reset();
  startup_rgb_pub_.reset();
}

void PatrolSchedulerNode::stopStartupCueImmediately()
{
  if (startup_pulse_on_) {
    setStartupCueHardware(false);
    startup_pulse_on_ = false;
  }
  finishStartupCue();
}

bool PatrolSchedulerNode::isStartupCueAndDelayComplete() const
{
  if (startup_phase_ != StartupCuePhase::DONE) {
    return false;
  }
  if (!startup_ready_recorded_ || !enable_voice_announce_ || startup_dispatch_delay_sec_ <= 0.0) {
    return true;
  }
  const auto ready_wall = startup_ready_wall_ +
    std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(startup_dispatch_delay_sec_));
  return std::chrono::steady_clock::now() >= ready_wall;
}

void PatrolSchedulerNode::publishRgbColor(double r, double g, double b, bool force_clear_effect)
{
  if (!enable_rgb_light_) {
    return;
  }
  if (force_clear_effect && rgb_light_pub_) {
    std_msgs::msg::Int32 clear_msg;
    clear_msg.data = 0;
    rgb_light_pub_->publish(clear_msg);
  }
  if (rgb_color_pub_) {
    std_msgs::msg::ColorRGBA msg;
    msg.r = static_cast<float>(r);
    msg.g = static_cast<float>(g);
    msg.b = static_cast<float>(b);
    msg.a = 1.0F;
    rgb_color_pub_->publish(msg);
  }
  last_rgb_r_ = r;
  last_rgb_g_ = g;
  last_rgb_b_ = b;
}

void PatrolSchedulerNode::updateLed(LedMode mode, double now_sec, bool force)
{
  if (!force && startup_phase_ == StartupCuePhase::PULSING && mode == LedMode::OFF) {
    return;
  }

  if (mode != last_blink_mode_) {
    last_blink_mode_ = mode;
    blink_mode_start_sec_ = now_sec;
  }

  const bool semantic_changed = (!led_initialized_ || mode != last_published_led_);
  if (force || semantic_changed) {
    last_published_led_ = mode;
    if (led_color_pub_ && led_color_pub_->is_activated()) {
      std_msgs::msg::String color_msg;
      color_msg.data = ledModeToString(mode);
      led_color_pub_->publish(color_msg);
    }
  }

  const double elapsed = std::max(0.0, now_sec - blink_mode_start_sec_);
  double target_r = 0.0;
  double target_g = 0.0;
  double target_b = 0.0;

  switch (mode) {
    case LedMode::OFF:
      break;
    case LedMode::READY_GREEN:
      target_g = 1.0;
      break;
    case LedMode::SKIP_YELLOW_BLINK:
      // 0.25 s on / 0.25 s off (2 Hz fast blink for 3.0 s)
      if (std::fmod(elapsed, 0.5) < 0.25) {
        target_r = 1.0;
        target_g = 140.0 / 255.0;
      }
      break;
    case LedMode::VOICE_ACK_WHITE:
      target_r = 200.0 / 255.0;
      target_g = 200.0 / 255.0;
      target_b = 200.0 / 255.0;
      break;
    case LedMode::PAUSE_BLUE:
      target_b = 1.0;
      break;
    case LedMode::SAFETY_YELLOW:
      target_r = 1.0;
      target_g = 140.0 / 255.0;
      break;
    case LedMode::DRIFT_PURPLE:
      target_r = 160.0 / 255.0;
      target_b = 1.0;
      break;
    case LedMode::FAULT_STUCK_RED:
      target_r = 1.0;
      break;
    case LedMode::FAULT_ESTOP_RED_BLINK:
      // 0.5 s on / 0.5 s off (1 Hz slow blink)
      if (std::fmod(elapsed, 1.0) < 0.5) {
        target_r = 1.0;
      }
      break;
  }

  const bool rgb_changed =
    (!led_initialized_ ||
     target_r != last_rgb_r_ ||
     target_g != last_rgb_g_ ||
     target_b != last_rgb_b_);

  if (force || rgb_changed) {
    publishRgbColor(target_r, target_g, target_b, force);
  }
  led_initialized_ = true;
}

void PatrolSchedulerNode::publishVoiceSpeak(const std::string & key)
{
  if (!enable_voice_announce_ || !voice_speak_pub_ || key.empty()) {
    return;
  }
  std_msgs::msg::String msg;
  msg.data = key;
  voice_speak_pub_->publish(msg);
}

void PatrolSchedulerNode::publishStatus(double now_sec, bool force)
{
  if (!status_pub_ || !status_pub_->is_activated() || !core_) {
    return;
  }

  if (!force && (now_sec - last_status_pub_sec_) < 1.0) {
    return;
  }
  last_status_pub_sec_ = now_sec;

  const std::size_t idx = core_->currentIndex();
  const std::size_t total = core_->waypoints().size();
  const std::string wp_name = (idx < total) ? core_->waypoints()[idx].name : "none";
  const LedMode led = core_->currentLedMode(now_sec);

  std::ostringstream oss;
  oss << "state=" << stateToString(core_->state())
      << " wp=[" << (total > 0 ? idx + 1 : 0) << "/" << total << ":" << wp_name << "]"
      << std::fixed << std::setprecision(2)
      << " dist_m=" << core_->lastDistanceRemaining()
      << " retries=" << core_->retryCount() << "/" << core_->config().max_retries
      << " lap=" << core_->lapCount() << "/"
      << (core_->config().max_laps == 0 ? std::string("inf")
                                        : std::to_string(core_->config().max_laps))
      << " done=" << core_->completedCount()
      << " skipped=" << core_->skippedCount()
      << " estop=" << (core_->isEstopActive() ? "true" : "false")
      << " estop_trips=" << core_->recentEstopTrips()
      << " fault=" << faultReasonToString(core_->faultReason())
      << " led=" << ledModeToString(led);

  std_msgs::msg::String msg;
  msg.data = oss.str();
  status_pub_->publish(msg);
}

}  // namespace patrol_scheduler
