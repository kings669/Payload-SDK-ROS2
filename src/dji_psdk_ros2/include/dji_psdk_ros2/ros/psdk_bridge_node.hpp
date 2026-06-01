#pragma once

#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "dji_psdk_ros2/psdk/mock_psdk_adapter.hpp"
#include "dji_psdk_ros2/psdk/psdk_adapter.hpp"
#include "dji_psdk_ros2/types.hpp"
#include "dji_psdk_ros2_interfaces/msg/flight_status.hpp"
#include "dji_psdk_ros2_interfaces/msg/gimbal_status.hpp"
#include "dji_psdk_ros2_interfaces/msg/hms_info_array.hpp"
#include "dji_psdk_ros2_interfaces/msg/liveview_packet.hpp"
#include "dji_psdk_ros2_interfaces/msg/low_speed_data.hpp"
#include "dji_psdk_ros2_interfaces/msg/psdk_status.hpp"
#include "dji_psdk_ros2_interfaces/srv/gimbal_rotate.hpp"
#include "dji_psdk_ros2_interfaces/srv/gimbal_set_mode.hpp"
#include "dji_psdk_ros2_interfaces/srv/joystick_authority.hpp"
#include "dji_psdk_ros2_interfaces/srv/send_low_speed_data.hpp"
#include "dji_psdk_ros2_interfaces/srv/start_liveview.hpp"
#include "dji_psdk_ros2_interfaces/srv/stop_liveview.hpp"

namespace dji_psdk_ros2::ros {

class PsdkBridgeNode final : public rclcpp::Node {
 public:
  explicit PsdkBridgeNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
  ~PsdkBridgeNode() override;

 private:
  struct Parameters {
    bool use_mock_adapter{true};
    bool enable_telemetry{true};
    bool enable_flight_control{false};
    bool enable_gimbal{true};
    bool enable_hms{true};
    bool enable_liveview{false};
    bool enable_low_speed_data{false};
    double telemetry_rate_hz{10.0};
    double status_rate_hz{1.0};
    uint8_t liveview_camera_position{1};
    uint8_t liveview_camera_source{0};
  };

  Parameters declareAndReadParameters();
  void createAdapter();
  void createPublishers();
  void createServices();
  void createTimers();
  void registerAdapterCallbacks();
  void publishStatus();
  void publishTelemetryAndQueuedData();
  void emitMockSamples();

  void storeHms(const std::vector<HmsRawItem>& items);
  void storeLiveview(uint8_t camera_position, uint8_t camera_source, const std::vector<uint8_t>& h264);
  void storeLowSpeedData(uint8_t channel_address, const std::vector<uint8_t>& data);

  void fillCommandResponse(
    const AdapterCommandResult& result,
    bool& success,
    uint32_t& dji_return_code,
    std::string& message) const;
  void fillTriggerResponse(
    const AdapterCommandResult& result,
    std_srvs::srv::Trigger::Response& response) const;

  Parameters params_;
  std::unique_ptr<psdk::IPsdkAdapter> adapter_;
  psdk::MockPsdkAdapter* mock_adapter_{};

  rclcpp::Publisher<dji_psdk_ros2_interfaces::msg::PSDKStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<dji_psdk_ros2_interfaces::msg::FlightStatus>::SharedPtr flight_status_pub_;
  rclcpp::Publisher<dji_psdk_ros2_interfaces::msg::GimbalStatus>::SharedPtr gimbal_status_pub_;
  rclcpp::Publisher<dji_psdk_ros2_interfaces::msg::HmsInfoArray>::SharedPtr hms_pub_;
  rclcpp::Publisher<dji_psdk_ros2_interfaces::msg::LiveviewPacket>::SharedPtr liveview_pub_;
  rclcpp::Publisher<dji_psdk_ros2_interfaces::msg::LowSpeedData>::SharedPtr low_speed_data_pub_;

  rclcpp::Service<dji_psdk_ros2_interfaces::srv::JoystickAuthority>::SharedPtr obtain_joystick_service_;
  rclcpp::Service<dji_psdk_ros2_interfaces::srv::JoystickAuthority>::SharedPtr release_joystick_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr takeoff_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr land_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr go_home_service_;
  rclcpp::Service<dji_psdk_ros2_interfaces::srv::GimbalRotate>::SharedPtr gimbal_rotate_service_;
  rclcpp::Service<dji_psdk_ros2_interfaces::srv::GimbalSetMode>::SharedPtr gimbal_set_mode_service_;
  rclcpp::Service<dji_psdk_ros2_interfaces::srv::StartLiveview>::SharedPtr start_liveview_service_;
  rclcpp::Service<dji_psdk_ros2_interfaces::srv::StopLiveview>::SharedPtr stop_liveview_service_;
  rclcpp::Service<dji_psdk_ros2_interfaces::srv::SendLowSpeedData>::SharedPtr send_low_speed_data_service_;

  rclcpp::TimerBase::SharedPtr status_timer_;
  rclcpp::TimerBase::SharedPtr telemetry_timer_;

  std::mutex queue_mutex_;
  std::optional<std::vector<HmsRawItem>> latest_hms_;
  std::optional<LiveviewRawPacket> latest_liveview_;
  std::optional<LowSpeedRawData> latest_low_speed_data_;
};

}  // namespace dji_psdk_ros2::ros
