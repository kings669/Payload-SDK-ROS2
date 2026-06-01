#include "dji_psdk_ros2/ros/psdk_bridge_node.hpp"

#include <algorithm>
#include <chrono>
#include <stdexcept>
#include <utility>

#include "dji_psdk_ros2/conversion/data_conversions.hpp"
#include "dji_psdk_ros2/conversion/gimbal_conversions.hpp"
#include "dji_psdk_ros2/conversion/hms_conversions.hpp"
#include "dji_psdk_ros2/conversion/status_conversions.hpp"

namespace dji_psdk_ros2::ros {
namespace {

template <typename T>
T positiveOrDefault(T value, T fallback) {
  return value > T{} ? value : fallback;
}

}  // namespace

PsdkBridgeNode::PsdkBridgeNode(const rclcpp::NodeOptions& options)
: rclcpp::Node("dji_psdk_bridge", options), params_(declareAndReadParameters()) {
  createAdapter();
  createPublishers();
  createServices();
  registerAdapterCallbacks();

  const auto init_result = adapter_->initialize();
  if (!init_result.success) {
    throw std::runtime_error("failed to initialize PSDK adapter: " + init_result.message);
  }

  if (params_.enable_liveview) {
    adapter_->startLiveview(
      params_.liveview_camera_position,
      params_.liveview_camera_source,
      [this](uint8_t position, uint8_t source, const std::vector<uint8_t>& h264) {
        storeLiveview(position, source, h264);
      });
  }

  createTimers();
  RCLCPP_INFO(get_logger(), "DJI PSDK ROS2 bridge started in mock mode");
}

PsdkBridgeNode::~PsdkBridgeNode() {
  if (adapter_) {
    adapter_->shutdown();
  }
}

PsdkBridgeNode::Parameters PsdkBridgeNode::declareAndReadParameters() {
  Parameters params;
  params.use_mock_adapter = declare_parameter<bool>("use_mock_adapter", true);
  params.enable_telemetry = declare_parameter<bool>("enable_telemetry", true);
  params.enable_flight_control = declare_parameter<bool>("enable_flight_control", false);
  params.enable_gimbal = declare_parameter<bool>("enable_gimbal", true);
  params.enable_hms = declare_parameter<bool>("enable_hms", true);
  params.enable_liveview = declare_parameter<bool>("enable_liveview", false);
  params.enable_low_speed_data = declare_parameter<bool>("enable_low_speed_data", false);
  params.telemetry_rate_hz = positiveOrDefault(declare_parameter<double>("telemetry_rate_hz", 10.0), 10.0);
  params.status_rate_hz = positiveOrDefault(declare_parameter<double>("status_rate_hz", 1.0), 1.0);
  params.liveview_camera_position =
    static_cast<uint8_t>(std::clamp(declare_parameter<int>("liveview_camera_position", 1), 0, 255));
  params.liveview_camera_source =
    static_cast<uint8_t>(std::clamp(declare_parameter<int>("liveview_camera_source", 0), 0, 255));
  declare_parameter<std::string>("frame_id_body", "dji_native_body");
  declare_parameter<std::string>("frame_id_gimbal", "dji_native_gimbal");
  return params;
}

void PsdkBridgeNode::createAdapter() {
  if (!params_.use_mock_adapter) {
    throw std::runtime_error("real DJI PSDK adapter is not implemented in the Mock MVP");
  }

  psdk::MockAdapterConfig config;
  config.enable_telemetry = params_.enable_telemetry;
  config.enable_flight_control = params_.enable_flight_control;
  config.enable_gimbal = params_.enable_gimbal;
  config.enable_liveview = params_.enable_liveview;
  config.enable_hms = params_.enable_hms;
  config.enable_low_speed_data = params_.enable_low_speed_data;

  auto mock_adapter = std::make_unique<psdk::MockPsdkAdapter>(config);
  mock_adapter_ = mock_adapter.get();
  adapter_ = std::move(mock_adapter);
}

void PsdkBridgeNode::createPublishers() {
  status_pub_ = create_publisher<dji_psdk_ros2_interfaces::msg::PSDKStatus>("/dji_psdk/status", 10);
  flight_status_pub_ =
    create_publisher<dji_psdk_ros2_interfaces::msg::FlightStatus>("/dji_psdk/flight_status", 10);
  gimbal_status_pub_ =
    create_publisher<dji_psdk_ros2_interfaces::msg::GimbalStatus>("/dji_psdk/gimbal/status", 10);
  hms_pub_ = create_publisher<dji_psdk_ros2_interfaces::msg::HmsInfoArray>("/dji_psdk/hms", 10);
  liveview_pub_ =
    create_publisher<dji_psdk_ros2_interfaces::msg::LiveviewPacket>("/dji_psdk/liveview/h264", 10);
  low_speed_data_pub_ =
    create_publisher<dji_psdk_ros2_interfaces::msg::LowSpeedData>("/dji_psdk/low_speed_data/rx", 10);
}

void PsdkBridgeNode::createServices() {
  obtain_joystick_service_ = create_service<dji_psdk_ros2_interfaces::srv::JoystickAuthority>(
    "/dji_psdk/flight/obtain_joystick_authority",
    [this](
      const std::shared_ptr<dji_psdk_ros2_interfaces::srv::JoystickAuthority::Request> request,
      std::shared_ptr<dji_psdk_ros2_interfaces::srv::JoystickAuthority::Response> response) {
      (void)request;
      const auto result = adapter_->obtainJoystickAuthority();
      fillCommandResponse(result, response->success, response->dji_return_code, response->message);
    });

  release_joystick_service_ = create_service<dji_psdk_ros2_interfaces::srv::JoystickAuthority>(
    "/dji_psdk/flight/release_joystick_authority",
    [this](
      const std::shared_ptr<dji_psdk_ros2_interfaces::srv::JoystickAuthority::Request> request,
      std::shared_ptr<dji_psdk_ros2_interfaces::srv::JoystickAuthority::Response> response) {
      (void)request;
      const auto result = adapter_->releaseJoystickAuthority();
      fillCommandResponse(result, response->success, response->dji_return_code, response->message);
    });

  takeoff_service_ = create_service<std_srvs::srv::Trigger>(
    "/dji_psdk/flight/takeoff",
    [this](
      const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
      std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
      (void)request;
      fillTriggerResponse(adapter_->takeoff(), *response);
    });

  land_service_ = create_service<std_srvs::srv::Trigger>(
    "/dji_psdk/flight/land",
    [this](
      const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
      std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
      (void)request;
      fillTriggerResponse(adapter_->land(), *response);
    });

  go_home_service_ = create_service<std_srvs::srv::Trigger>(
    "/dji_psdk/flight/go_home",
    [this](
      const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
      std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
      (void)request;
      fillTriggerResponse(adapter_->goHome(), *response);
    });

  gimbal_rotate_service_ = create_service<dji_psdk_ros2_interfaces::srv::GimbalRotate>(
    "/dji_psdk/gimbal/rotate",
    [this](
      const std::shared_ptr<dji_psdk_ros2_interfaces::srv::GimbalRotate::Request> request,
      std::shared_ptr<dji_psdk_ros2_interfaces::srv::GimbalRotate::Response> response) {
      const auto result = adapter_->rotateGimbal(
        request->mount_position,
        request->rotation_mode,
        request->pitch_deg,
        request->roll_deg,
        request->yaw_deg,
        request->duration_sec);
      fillCommandResponse(result, response->success, response->dji_return_code, response->message);
    });

  gimbal_set_mode_service_ = create_service<dji_psdk_ros2_interfaces::srv::GimbalSetMode>(
    "/dji_psdk/gimbal/set_mode",
    [this](
      const std::shared_ptr<dji_psdk_ros2_interfaces::srv::GimbalSetMode::Request> request,
      std::shared_ptr<dji_psdk_ros2_interfaces::srv::GimbalSetMode::Response> response) {
      const auto result = adapter_->setGimbalMode(request->mount_position, request->mode);
      fillCommandResponse(result, response->success, response->dji_return_code, response->message);
    });

  start_liveview_service_ = create_service<dji_psdk_ros2_interfaces::srv::StartLiveview>(
    "/dji_psdk/liveview/start",
    [this](
      const std::shared_ptr<dji_psdk_ros2_interfaces::srv::StartLiveview::Request> request,
      std::shared_ptr<dji_psdk_ros2_interfaces::srv::StartLiveview::Response> response) {
      const auto result = adapter_->startLiveview(
        request->camera_position,
        request->camera_source,
        [this](uint8_t position, uint8_t source, const std::vector<uint8_t>& h264) {
          storeLiveview(position, source, h264);
        });
      fillCommandResponse(result, response->success, response->dji_return_code, response->message);
    });

  stop_liveview_service_ = create_service<dji_psdk_ros2_interfaces::srv::StopLiveview>(
    "/dji_psdk/liveview/stop",
    [this](
      const std::shared_ptr<dji_psdk_ros2_interfaces::srv::StopLiveview::Request> request,
      std::shared_ptr<dji_psdk_ros2_interfaces::srv::StopLiveview::Response> response) {
      const auto result = adapter_->stopLiveview(request->camera_position, request->camera_source);
      fillCommandResponse(result, response->success, response->dji_return_code, response->message);
    });

  send_low_speed_data_service_ = create_service<dji_psdk_ros2_interfaces::srv::SendLowSpeedData>(
    "/dji_psdk/low_speed_data/send",
    [this](
      const std::shared_ptr<dji_psdk_ros2_interfaces::srv::SendLowSpeedData::Request> request,
      std::shared_ptr<dji_psdk_ros2_interfaces::srv::SendLowSpeedData::Response> response) {
      const auto result = adapter_->sendLowSpeedData(request->channel_address, request->data);
      fillCommandResponse(result, response->success, response->dji_return_code, response->message);
    });
}

void PsdkBridgeNode::createTimers() {
  status_timer_ = create_wall_timer(
    std::chrono::duration<double>(1.0 / params_.status_rate_hz),
    [this]() { publishStatus(); });
  telemetry_timer_ = create_wall_timer(
    std::chrono::duration<double>(1.0 / params_.telemetry_rate_hz),
    [this]() { publishTelemetryAndQueuedData(); });
}

void PsdkBridgeNode::registerAdapterCallbacks() {
  adapter_->setHmsCallback([this](const std::vector<HmsRawItem>& items) { storeHms(items); });
  adapter_->setLowSpeedDataCallback(
    [this](uint8_t channel_address, const std::vector<uint8_t>& data) {
      storeLowSpeedData(channel_address, data);
    });
}

void PsdkBridgeNode::publishStatus() {
  status_pub_->publish(conversion::toPsdkStatusMsg(adapter_->status(), now()));
}

void PsdkBridgeNode::publishTelemetryAndQueuedData() {
  emitMockSamples();

  const auto stamp = now();
  if (params_.enable_telemetry) {
    flight_status_pub_->publish(conversion::toFlightStatusMsg(adapter_->flightStatus(), stamp));
  }
  if (params_.enable_gimbal) {
    gimbal_status_pub_->publish(conversion::toGimbalStatusMsg(adapter_->gimbalStatus(), stamp));
  }

  std::optional<std::vector<HmsRawItem>> hms;
  std::optional<LiveviewRawPacket> liveview;
  std::optional<LowSpeedRawData> low_speed_data;
  {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    hms.swap(latest_hms_);
    liveview.swap(latest_liveview_);
    low_speed_data.swap(latest_low_speed_data_);
  }

  if (hms) {
    hms_pub_->publish(conversion::toHmsInfoArrayMsg(*hms, stamp));
  }
  if (liveview) {
    liveview_pub_->publish(conversion::toLiveviewPacketMsg(*liveview, stamp));
  }
  if (low_speed_data) {
    low_speed_data_pub_->publish(conversion::toLowSpeedDataMsg(*low_speed_data, stamp));
  }
}

void PsdkBridgeNode::emitMockSamples() {
  if (!mock_adapter_) {
    return;
  }
  if (params_.enable_hms) {
    mock_adapter_->emitSampleHms();
  }
  if (params_.enable_low_speed_data) {
    mock_adapter_->emitSampleLowSpeedData();
  }
  if (params_.enable_liveview) {
    mock_adapter_->emitSampleLiveviewPacket();
  }
}

void PsdkBridgeNode::storeHms(const std::vector<HmsRawItem>& items) {
  std::lock_guard<std::mutex> lock(queue_mutex_);
  latest_hms_ = items;
}

void PsdkBridgeNode::storeLiveview(
  uint8_t camera_position,
  uint8_t camera_source,
  const std::vector<uint8_t>& h264) {
  std::lock_guard<std::mutex> lock(queue_mutex_);
  latest_liveview_ = LiveviewRawPacket{camera_position, camera_source, h264};
}

void PsdkBridgeNode::storeLowSpeedData(uint8_t channel_address, const std::vector<uint8_t>& data) {
  std::lock_guard<std::mutex> lock(queue_mutex_);
  latest_low_speed_data_ = LowSpeedRawData{channel_address, data};
}

void PsdkBridgeNode::fillCommandResponse(
  const AdapterCommandResult& result,
  bool& success,
  uint32_t& dji_return_code,
  std::string& message) const {
  success = result.success;
  dji_return_code = result.dji_return_code;
  message = result.message;
}

void PsdkBridgeNode::fillTriggerResponse(
  const AdapterCommandResult& result,
  std_srvs::srv::Trigger::Response& response) const {
  response.success = result.success;
  response.message = result.message;
}

}  // namespace dji_psdk_ros2::ros
