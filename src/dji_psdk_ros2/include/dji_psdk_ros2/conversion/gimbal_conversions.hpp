#pragma once

#include <rclcpp/time.hpp>

#include "dji_psdk_ros2/types.hpp"
#include "dji_psdk_ros2_interfaces/msg/gimbal_status.hpp"

namespace dji_psdk_ros2::conversion {

dji_psdk_ros2_interfaces::msg::GimbalStatus toGimbalStatusMsg(
  const GimbalRawStatus& raw,
  const rclcpp::Time& stamp);

}  // namespace dji_psdk_ros2::conversion
