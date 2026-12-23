#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "safety_watchdog/safety_watchdog_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<safety_watchdog::SafetyWatchdogNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
