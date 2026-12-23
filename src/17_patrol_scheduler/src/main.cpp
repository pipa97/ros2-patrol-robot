#include <memory>

#include "lifecycle_msgs/msg/state.hpp"
#include "patrol_scheduler/patrol_scheduler_node.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<patrol_scheduler::PatrolSchedulerNode>();

  const bool autostart = node->get_parameter("autostart").as_bool();
  if (autostart) {
    const auto configured_state = node->configure();
    if (configured_state.id() == lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE) {
      const auto active_state = node->activate();
      if (active_state.id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
        RCLCPP_ERROR(
          node->get_logger(),
          "Autostart failed during activate (state=%s).",
          active_state.label().c_str());
      }
    } else {
      RCLCPP_ERROR(
        node->get_logger(),
        "Autostart failed during configure (state=%s).",
        configured_state.label().c_str());
    }
  } else {
    RCLCPP_INFO(
      node->get_logger(),
      "[待命] 巡检节点已启动（未自动发车），请先确认地图与定位，等待手动配置并激活后开始巡检。");
  }

  rclcpp::spin(node->get_node_base_interface());
  rclcpp::shutdown();
  return 0;
}
