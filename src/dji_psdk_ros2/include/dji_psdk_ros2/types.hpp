#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace dji_psdk_ros2 {

struct AdapterStatus {
  bool core_initialized{};
  bool telemetry_initialized{};
  bool flight_control_initialized{};
  bool gimbal_initialized{};
  bool liveview_initialized{};
  bool hms_initialized{};
  bool low_speed_data_initialized{};
  std::string last_error;
};

struct AdapterCommandResult {
  bool success{};
  uint32_t dji_return_code{};
  std::string message;
};

struct HmsRawItem {
  uint32_t error_code{};
  uint8_t component_index{};
  uint8_t error_level{};
};

struct GimbalRawStatus {
  uint8_t mount_position{};
  float pitch_deg{};
  float roll_deg{};
  float yaw_deg{};
  uint8_t raw_status{};
};

struct FlightStatusRaw {
  uint8_t raw_status{};
  std::string label;
};

struct LiveviewRawPacket {
  uint8_t camera_position{};
  uint8_t camera_source{};
  std::vector<uint8_t> h264;
};

struct LowSpeedRawData {
  uint8_t channel_address{};
  std::vector<uint8_t> data;
};

}  // namespace dji_psdk_ros2
