#include "dji_psdk_ros2/conversion/gimbal_conversions.hpp"

namespace dji_psdk_ros2::conversion {

dji_psdk_ros2_interfaces::msg::GimbalStatus toGimbalStatusMsg(
  const GimbalRawStatus& raw,
  const rclcpp::Time& stamp) {
  dji_psdk_ros2_interfaces::msg::GimbalStatus msg;
  msg.stamp = stamp;
  msg.mount_position = raw.mount_position;
  msg.pitch_deg = raw.pitch_deg;
  msg.roll_deg = raw.roll_deg;
  msg.yaw_deg = raw.yaw_deg;
  msg.raw_status = raw.raw_status;
  return msg;
}

}  // namespace dji_psdk_ros2::conversion
