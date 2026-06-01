#include "dji_psdk_ros2/conversion/data_conversions.hpp"

namespace dji_psdk_ros2::conversion {

dji_psdk_ros2_interfaces::msg::LiveviewPacket toLiveviewPacketMsg(
  const LiveviewRawPacket& raw,
  const rclcpp::Time& stamp) {
  dji_psdk_ros2_interfaces::msg::LiveviewPacket msg;
  msg.stamp = stamp;
  msg.camera_position = raw.camera_position;
  msg.camera_source = raw.camera_source;
  msg.h264 = raw.h264;
  return msg;
}

dji_psdk_ros2_interfaces::msg::LowSpeedData toLowSpeedDataMsg(
  const LowSpeedRawData& raw,
  const rclcpp::Time& stamp) {
  dji_psdk_ros2_interfaces::msg::LowSpeedData msg;
  msg.stamp = stamp;
  msg.channel_address = raw.channel_address;
  msg.data = raw.data;
  return msg;
}

}  // namespace dji_psdk_ros2::conversion
