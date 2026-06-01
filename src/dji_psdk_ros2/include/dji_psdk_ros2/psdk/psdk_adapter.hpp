#pragma once

#include <functional>
#include <vector>

#include "dji_psdk_ros2/types.hpp"

namespace dji_psdk_ros2::psdk {

class IPsdkAdapter {
 public:
  using HmsCallback = std::function<void(const std::vector<HmsRawItem>&)>;
  using LiveviewCallback =
    std::function<void(uint8_t camera_position, uint8_t camera_source, const std::vector<uint8_t>& h264)>;
  using LowSpeedDataCallback =
    std::function<void(uint8_t channel_address, const std::vector<uint8_t>& data)>;

  virtual ~IPsdkAdapter() = default;

  virtual AdapterCommandResult initialize() = 0;
  virtual AdapterCommandResult shutdown() = 0;
  virtual AdapterStatus status() const = 0;

  virtual FlightStatusRaw flightStatus() const = 0;
  virtual GimbalRawStatus gimbalStatus() const = 0;

  virtual AdapterCommandResult obtainJoystickAuthority() = 0;
  virtual AdapterCommandResult releaseJoystickAuthority() = 0;
  virtual AdapterCommandResult takeoff() = 0;
  virtual AdapterCommandResult land() = 0;
  virtual AdapterCommandResult goHome() = 0;

  virtual AdapterCommandResult rotateGimbal(
    uint8_t mount_position,
    uint8_t rotation_mode,
    float pitch_deg,
    float roll_deg,
    float yaw_deg,
    double duration_sec) = 0;
  virtual AdapterCommandResult setGimbalMode(uint8_t mount_position, uint8_t mode) = 0;

  virtual AdapterCommandResult startLiveview(
    uint8_t camera_position,
    uint8_t camera_source,
    LiveviewCallback callback) = 0;
  virtual AdapterCommandResult stopLiveview(uint8_t camera_position, uint8_t camera_source) = 0;

  virtual AdapterCommandResult sendLowSpeedData(
    uint8_t channel_address,
    const std::vector<uint8_t>& data) = 0;

  virtual void setHmsCallback(HmsCallback callback) = 0;
  virtual void setLowSpeedDataCallback(LowSpeedDataCallback callback) = 0;
};

}  // namespace dji_psdk_ros2::psdk
