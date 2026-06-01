#pragma once

#include <vector>

#include <rclcpp/time.hpp>

#include "dji_psdk_ros2/types.hpp"
#include "dji_psdk_ros2_interfaces/msg/hms_info.hpp"
#include "dji_psdk_ros2_interfaces/msg/hms_info_array.hpp"

namespace dji_psdk_ros2::conversion {

dji_psdk_ros2_interfaces::msg::HmsInfo toHmsInfoMsg(const HmsRawItem& raw);

dji_psdk_ros2_interfaces::msg::HmsInfoArray toHmsInfoArrayMsg(
  const std::vector<HmsRawItem>& raw_items,
  const rclcpp::Time& stamp);

}  // namespace dji_psdk_ros2::conversion
