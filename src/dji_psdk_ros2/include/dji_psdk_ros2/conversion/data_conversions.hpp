#pragma once

#include <rclcpp/time.hpp>

#include "dji_psdk_ros2/types.hpp"
#include "dji_psdk_ros2_interfaces/msg/liveview_packet.hpp"
#include "dji_psdk_ros2_interfaces/msg/low_speed_data.hpp"

namespace dji_psdk_ros2::conversion {

dji_psdk_ros2_interfaces::msg::LiveviewPacket toLiveviewPacketMsg(
  const LiveviewRawPacket& raw,
  const rclcpp::Time& stamp);

dji_psdk_ros2_interfaces::msg::LowSpeedData toLowSpeedDataMsg(
  const LowSpeedRawData& raw,
  const rclcpp::Time& stamp);

}  // namespace dji_psdk_ros2::conversion
