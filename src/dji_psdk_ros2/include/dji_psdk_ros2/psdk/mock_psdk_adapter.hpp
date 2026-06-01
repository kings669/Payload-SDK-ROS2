#pragma once

#include <cstdint>
#include <vector>

#include "dji_psdk_ros2/psdk/psdk_adapter.hpp"

namespace dji_psdk_ros2::psdk {

struct MockAdapterConfig {
  bool enable_telemetry{true};
  bool enable_flight_control{false};
  bool enable_gimbal{true};
  bool enable_liveview{false};
  bool enable_hms{true};
  bool enable_low_speed_data{false};
};

class MockPsdkAdapter final : public IPsdkAdapter {
 public:
  explicit MockPsdkAdapter(MockAdapterConfig config = {});

  AdapterCommandResult initialize() override;
  AdapterCommandResult shutdown() override;
  AdapterStatus status() const override;

  FlightStatusRaw flightStatus() const override;
  GimbalRawStatus gimbalStatus() const override;

  AdapterCommandResult obtainJoystickAuthority() override;
  AdapterCommandResult releaseJoystickAuthority() override;
  AdapterCommandResult takeoff() override;
  AdapterCommandResult land() override;
  AdapterCommandResult goHome() override;

  AdapterCommandResult rotateGimbal(
    uint8_t mount_position,
    uint8_t rotation_mode,
    float pitch_deg,
    float roll_deg,
    float yaw_deg,
    double duration_sec) override;
  AdapterCommandResult setGimbalMode(uint8_t mount_position, uint8_t mode) override;

  AdapterCommandResult startLiveview(
    uint8_t camera_position,
    uint8_t camera_source,
    LiveviewCallback callback) override;
  AdapterCommandResult stopLiveview(uint8_t camera_position, uint8_t camera_source) override;

  AdapterCommandResult sendLowSpeedData(
    uint8_t channel_address,
    const std::vector<uint8_t>& data) override;

  void setHmsCallback(HmsCallback callback) override;
  void setLowSpeedDataCallback(LowSpeedDataCallback callback) override;

  void emitSampleHms();
  void emitSampleLowSpeedData();
  void emitSampleLiveviewPacket();

 private:
  static AdapterCommandResult successResult(const char* message);

  MockAdapterConfig config_;
  AdapterStatus status_;
  HmsCallback hms_callback_;
  LowSpeedDataCallback low_speed_data_callback_;
  LiveviewCallback liveview_callback_;
  uint8_t liveview_camera_position_{1};
  uint8_t liveview_camera_source_{0};
};

}  // namespace dji_psdk_ros2::psdk
