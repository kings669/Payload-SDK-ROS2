#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "dji_psdk_ros2/ros/psdk_bridge_node.hpp"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<dji_psdk_ros2::ros::PsdkBridgeNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
