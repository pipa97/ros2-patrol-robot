#ifndef PATROL_SCHEDULER__PATROL_SCHEDULER_NODE_HPP_
#define PATROL_SCHEDULER__PATROL_SCHEDULER_NODE_HPP_

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "patrol_scheduler/patrol_core.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/color_rgba.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace patrol_scheduler
{

class PatrolSchedulerNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandleNav = rclcpp_action::ClientGoalHandle<NavigateToPose>;
  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  explicit PatrolSchedulerNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~PatrolSchedulerNode() override;

  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & previous_state) override;

private:
  void timerCallback();
  void estopCallback(const std_msgs::msg::Bool::SharedPtr msg);
  void safetyStateCallback(const std_msgs::msg::String::SharedPtr msg);
  void voiceEventCallback(const std_msgs::msg::String::SharedPtr msg);
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
  void odomRawCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
  void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg);
  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg);
  void pauseServiceCallback(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response);
  void resumeServiceCallback(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response);

  void executeDecision(
    const PatrolDecision & decision, double now_sec,
    bool defer_action_calls = false, double send_delay_sec = 0.0);
  void sendWaypointGoal(std::size_t waypoint_index, double now_sec);
  void cancelActiveGoal();
  void publishZeroVelocity();

  void startColorDetectionForWaypoint(std::size_t waypoint_index, double now_sec);
  void checkColorDetectionTimeout(double now_sec);
  void cancelColorDetectionTracking();

  void startupReadyTimerCallback();
  void pollNav2LifecycleActive();
  bool isNav2ReadyForStartup() const;
  bool isNav2ReadyForDispatch() const;
  void setStartupCueHardware(bool on);
  void finishStartupCue();
  void stopStartupCueImmediately();
  bool isStartupCueAndDelayComplete() const;

  void updateLed(LedMode mode, double now_sec, bool force);
  void publishRgbColor(double r, double g, double b, bool force_clear_effect = false);
  void publishVoiceSpeak(const std::string & key);
  void publishStatus(double now_sec, bool force);

  std::unique_ptr<PatrolCore> core_;

  // Parameters
  std::string frame_id_{"map"};
  std::string base_frame_id_{"base_footprint"};
  std::string nav_action_name_{"/navigate_to_pose"};
  bool require_nav2_lifecycle_active_{true};
  std::string nav2_lifecycle_service_{"/lifecycle_manager_navigation/is_active"};
  std::string nav2_loc_lifecycle_service_{"/lifecycle_manager_localization/is_active"};
  std::string estop_topic_{"/safety/estop"};
  std::string safety_state_topic_{"/safety/state"};
  std::string odom_topic_{"/odom"};
  std::string odom_raw_topic_{"/odom_raw"};
  std::string imu_topic_{"/imu/data"};
  std::string scan_topic_{"/scan"};
  std::string cmd_vel_topic_{"/cmd_vel"};
  std::string rgb_color_topic_{"/RGBColor"};
  std::string rgb_light_topic_{"/RGBLight"};
  std::string voice_speak_topic_{"/voice/speak"};
  std::string voice_event_topic_{"/voice/event"};
  bool enable_color_detect_{true};
  std::string color_detect_service_{"/vision/detect_color"};
  double color_detect_timeout_sec_{2.5};
  bool enable_rgb_light_{true};
  bool enable_voice_announce_{true};
  bool enable_voice_control_{true};
  bool exit_on_complete_{true};
  int startup_flash_count_{2};
  double startup_flash_on_sec_{0.25};
  double startup_flash_off_sec_{0.20};
  double startup_dispatch_delay_sec_{3.0};
  double control_rate_hz_{20.0};

  // ROS 2 interfaces
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr safety_state_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr voice_event_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_raw_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::String>::SharedPtr led_color_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<std_msgs::msg::ColorRGBA>::SharedPtr rgb_color_pub_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr rgb_light_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr voice_speak_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr pause_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr resume_srv_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr color_detect_client_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::TimerBase::SharedPtr timer_;

  // Runtime tracking
  bool is_active_{false};
  bool pending_activate_{false};
  bool exit_scheduled_{false};
  double exit_ready_sec_{0.0};
  bool latest_estop_{false};
  bool has_estop_msg_{false};
  std::string latest_safety_state_;
  bool has_safety_state_msg_{false};

  std::uint64_t active_goal_seq_{0};
  GoalHandleNav::SharedPtr active_goal_handle_;

  // Deferred action operations executed outside rclcpp_action callbacks to prevent mutex deadlock
  bool deferred_send_goal_{false};
  std::size_t deferred_goal_index_{0};
  double deferred_send_ready_sec_{0.0};
  bool deferred_cancel_goal_{false};
  bool suppress_next_goal_speak_{false};
  std::size_t suppress_speak_goal_index_{0};

  // Async non-blocking waypoint color detection tracking
  bool color_detect_in_flight_{false};
  std::uint64_t color_detect_seq_{0};
  double color_detect_deadline_sec_{0.0};
  std::string color_detect_wp_name_;

  // One-shot startup-ready visual cue (pure green double-flash, works in both autostart=true and false)
  enum class StartupCuePhase
  {
    WAITING_FOR_NAV2,
    WAITING_FOR_DDS,
    PULSING,
    DONE
  };
  StartupCuePhase startup_phase_{StartupCuePhase::DONE};
  rclcpp_action::Client<NavigateToPose>::SharedPtr startup_nav_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr nav2_is_active_client_;
  bool nav2_lifecycle_active_{false};
  bool nav2_is_active_req_in_flight_{false};
  std::chrono::steady_clock::time_point last_nav2_active_poll_wall_{};
  std::chrono::steady_clock::time_point nav2_active_req_sent_wall_{};
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr nav2_loc_is_active_client_;
  bool nav2_loc_lifecycle_active_{false};
  bool nav2_loc_is_active_req_in_flight_{false};
  std::chrono::steady_clock::time_point last_nav2_loc_active_poll_wall_{};
  std::chrono::steady_clock::time_point nav2_loc_active_req_sent_wall_{};
  rclcpp::Publisher<std_msgs::msg::ColorRGBA>::SharedPtr startup_rgb_color_pub_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr startup_rgb_pub_;
  rclcpp::TimerBase::SharedPtr startup_ready_timer_;
  std::chrono::steady_clock::time_point startup_dds_wait_start_;
  std::chrono::steady_clock::time_point startup_next_toggle_wall_;
  std::chrono::steady_clock::time_point startup_ready_wall_;
  bool startup_ready_recorded_{false};
  bool logged_startup_voice_wait_{false};
  bool startup_pulse_on_{false};
  int startup_pulses_remaining_{0};

  LedMode last_published_led_{LedMode::OFF};
  LedMode last_blink_mode_{LedMode::OFF};
  double blink_mode_start_sec_{0.0};
  double last_rgb_r_{-1.0};
  double last_rgb_g_{-1.0};
  double last_rgb_b_{-1.0};
  bool led_initialized_{false};

  double last_feedback_log_sec_{-1e9};
  double last_status_pub_sec_{-1e9};
  double last_nav_wait_log_sec_{-1e9};
  double last_scan_proc_sec_{-1e9};
};

}  // namespace patrol_scheduler

#endif  // PATROL_SCHEDULER__PATROL_SCHEDULER_NODE_HPP_
