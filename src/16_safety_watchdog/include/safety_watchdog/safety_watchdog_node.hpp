#ifndef SAFETY_WATCHDOG__SAFETY_WATCHDOG_NODE_HPP_
#define SAFETY_WATCHDOG__SAFETY_WATCHDOG_NODE_HPP_

#include <memory>
#include <string>

#include "action_msgs/srv/cancel_goal.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "safety_watchdog/watchdog_core.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace safety_watchdog
{

class SafetyWatchdogNode : public rclcpp::Node
{
public:
  explicit SafetyWatchdogNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~SafetyWatchdogNode() override;

private:
  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg);
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
  void controlLoopCallback();
  void resetServiceCallback(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response);

  void pollTfHealth(double now_sec);
  void publishZeroVelocity();
  void cancelNav2Goals();
  void triggerBuzzerPulse(double now_sec, double duration_sec);
  void updateBuzzer(double now_sec);
  void publishStatus(const WatchdogDecision & decision, double now_sec, bool force);

  std::unique_ptr<WatchdogCore> core_;

  // Parameters
  std::string scan_topic_;
  std::string odom_topic_;
  std::string cmd_vel_topic_;
  std::string buzzer_topic_;
  std::string odom_frame_;
  std::string base_frame_;
  std::string laser_frame_;
  bool check_laser_tf_{true};
  bool cancel_nav2_on_fault_{true};
  bool enable_buzzer_{true};
  double buzzer_fault_duration_sec_{0.35};
  double buzzer_recover_duration_sec_{0.12};
  double control_rate_hz_{20.0};

  // ROS interfaces
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr estop_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr buzzer_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;
  rclcpp::Client<action_msgs::srv::CancelGoal>::SharedPtr cancel_nav_pose_client_;
  rclcpp::Client<action_msgs::srv::CancelGoal>::SharedPtr cancel_waypoints_client_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  // Runtime helpers
  bool clock_initialized_{false};
  bool prev_estop_active_{false};
  bool has_published_state_{false};
  WatchdogState last_published_state_{WatchdogState::kWaitingStartup};
  bool buzzer_on_{false};
  double buzzer_off_deadline_sec_{0.0};
  double last_status_pub_sec_{0.0};
};

}  // namespace safety_watchdog

#endif  // SAFETY_WATCHDOG__SAFETY_WATCHDOG_NODE_HPP_
