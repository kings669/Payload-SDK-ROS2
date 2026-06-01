#include "dji_psdk_ros2/conversion/status_conversions.hpp"

namespace dji_psdk_ros2::conversion {

dji_psdk_ros2_interfaces::msg::PSDKStatus toPsdkStatusMsg(
  const AdapterStatus& status,
  const rclcpp::Time& stamp) {
  dji_psdk_ros2_interfaces::msg::PSDKStatus msg;
  msg.stamp = stamp;
  msg.core_initialized = status.core_initialized;
  msg.telemetry_initialized = status.telemetry_initialized;
  msg.flight_control_initialized = status.flight_control_initialized;
  msg.gimbal_initialized = status.gimbal_initialized;
  msg.liveview_initialized = status.liveview_initialized;
  msg.hms_initialized = status.hms_initialized;
  msg.low_speed_data_initialized = status.low_speed_data_initialized;
  msg.last_error = status.last_error;
  return msg;
}

dji_psdk_ros2_interfaces::msg::FlightStatus toFlightStatusMsg(
  const FlightStatusRaw& raw,
  const rclcpp::Time& stamp) {
  dji_psdk_ros2_interfaces::msg::FlightStatus msg;
  msg.stamp = stamp;
  msg.raw_status = raw.raw_status;
  msg.label = raw.label;
  return msg;
}

}  // namespace dji_psdk_ros2::conversion
