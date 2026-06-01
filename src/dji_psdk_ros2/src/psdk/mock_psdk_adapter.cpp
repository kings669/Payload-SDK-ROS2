#include "dji_psdk_ros2/psdk/mock_psdk_adapter.hpp"

#include <utility>

namespace dji_psdk_ros2::psdk {

MockPsdkAdapter::MockPsdkAdapter(MockAdapterConfig config) : config_(config) {}

AdapterCommandResult MockPsdkAdapter::initialize() {
  status_.core_initialized = true;
  status_.telemetry_initialized = config_.enable_telemetry;
  status_.flight_control_initialized = config_.enable_flight_control;
  status_.gimbal_initialized = config_.enable_gimbal;
  status_.liveview_initialized = config_.enable_liveview;
  status_.hms_initialized = config_.enable_hms;
  status_.low_speed_data_initialized = config_.enable_low_speed_data;
  status_.last_error.clear();
  return successResult("mock PSDK adapter initialized");
}

AdapterCommandResult MockPsdkAdapter::shutdown() {
  status_ = {};
  return successResult("mock PSDK adapter shut down");
}

AdapterStatus MockPsdkAdapter::status() const {
  return status_;
}

FlightStatusRaw MockPsdkAdapter::flightStatus() const {
  FlightStatusRaw status;
  status.raw_status = 3;
  status.label = "mock_in_air";
  return status;
}

GimbalRawStatus MockPsdkAdapter::gimbalStatus() const {
  GimbalRawStatus status;
  status.mount_position = 1;
  status.pitch_deg = -10.0F;
  status.roll_deg = 0.0F;
  status.yaw_deg = 45.0F;
  status.raw_status = 1;
  return status;
}

AdapterCommandResult MockPsdkAdapter::obtainJoystickAuthority() {
  return successResult("mock joystick authority obtained");
}

AdapterCommandResult MockPsdkAdapter::releaseJoystickAuthority() {
  return successResult("mock joystick authority released");
}

AdapterCommandResult MockPsdkAdapter::takeoff() {
  return successResult("mock takeoff accepted");
}

AdapterCommandResult MockPsdkAdapter::land() {
  return successResult("mock landing accepted");
}

AdapterCommandResult MockPsdkAdapter::goHome() {
  return successResult("mock go-home accepted");
}

AdapterCommandResult MockPsdkAdapter::rotateGimbal(
  uint8_t,
  uint8_t,
  float,
  float,
  float,
  double) {
  return successResult("mock gimbal rotate accepted");
}

AdapterCommandResult MockPsdkAdapter::setGimbalMode(uint8_t, uint8_t) {
  return successResult("mock gimbal mode accepted");
}

AdapterCommandResult MockPsdkAdapter::startLiveview(
  uint8_t camera_position,
  uint8_t camera_source,
  LiveviewCallback callback) {
  liveview_camera_position_ = camera_position;
  liveview_camera_source_ = camera_source;
  liveview_callback_ = std::move(callback);
  status_.liveview_initialized = true;
  emitSampleLiveviewPacket();
  return successResult("mock liveview started");
}

AdapterCommandResult MockPsdkAdapter::stopLiveview(uint8_t, uint8_t) {
  liveview_callback_ = nullptr;
  status_.liveview_initialized = false;
  return successResult("mock liveview stopped");
}

AdapterCommandResult MockPsdkAdapter::sendLowSpeedData(
  uint8_t channel_address,
  const std::vector<uint8_t>& data) {
  if (low_speed_data_callback_) {
    low_speed_data_callback_(channel_address, data);
  }
  return successResult("mock low-speed data sent");
}

void MockPsdkAdapter::setHmsCallback(HmsCallback callback) {
  hms_callback_ = std::move(callback);
}

void MockPsdkAdapter::setLowSpeedDataCallback(LowSpeedDataCallback callback) {
  low_speed_data_callback_ = std::move(callback);
}

void MockPsdkAdapter::emitSampleHms() {
  if (hms_callback_) {
    hms_callback_({HmsRawItem{1001, 1, 2}});
  }
}

void MockPsdkAdapter::emitSampleLowSpeedData() {
  if (low_speed_data_callback_) {
    low_speed_data_callback_(1, {0x10, 0x20, 0x30});
  }
}

void MockPsdkAdapter::emitSampleLiveviewPacket() {
  if (liveview_callback_) {
    liveview_callback_(liveview_camera_position_, liveview_camera_source_, {0x00, 0x00, 0x00, 0x01, 0x65, 0x88});
  }
}

AdapterCommandResult MockPsdkAdapter::successResult(const char* message) {
  AdapterCommandResult result;
  result.success = true;
  result.dji_return_code = 0;
  result.message = message;
  return result;
}

}  // namespace dji_psdk_ros2::psdk
