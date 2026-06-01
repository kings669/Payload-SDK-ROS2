#pragma once

#include <rclcpp/time.hpp>

#include "dji_psdk_ros2/types.hpp"
#include "dji_psdk_ros2_interfaces/msg/flight_status.hpp"
#include "dji_psdk_ros2_interfaces/msg/psdk_status.hpp"

namespace dji_psdk_ros2::conversion {

dji_psdk_ros2_interfaces::msg::PSDKStatus toPsdkStatusMsg(
  const AdapterStatus& status,
  const rclcpp::Time& stamp);

dji_psdk_ros2_interfaces::msg::FlightStatus toFlightStatusMsg(
  const FlightStatusRaw& raw,
  const rclcpp::Time& stamp);

}  // namespace dji_psdk_ros2::conversion
