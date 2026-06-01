#include "dji_psdk_ros2/conversion/hms_conversions.hpp"

namespace dji_psdk_ros2::conversion {

dji_psdk_ros2_interfaces::msg::HmsInfo toHmsInfoMsg(const HmsRawItem& raw) {
  dji_psdk_ros2_interfaces::msg::HmsInfo msg;
  msg.error_code = raw.error_code;
  msg.component_index = raw.component_index;
  msg.error_level = raw.error_level;
  return msg;
}

dji_psdk_ros2_interfaces::msg::HmsInfoArray toHmsInfoArrayMsg(
  const std::vector<HmsRawItem>& raw_items,
  const rclcpp::Time& stamp) {
  dji_psdk_ros2_interfaces::msg::HmsInfoArray msg;
  msg.stamp = stamp;
  msg.items.reserve(raw_items.size());
  for (const auto& raw : raw_items) {
    msg.items.push_back(toHmsInfoMsg(raw));
  }
  return msg;
}

}  // namespace dji_psdk_ros2::conversion
