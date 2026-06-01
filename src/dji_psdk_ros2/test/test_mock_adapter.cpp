#include <gtest/gtest.h>

#include <vector>

#include "dji_psdk_ros2/psdk/mock_psdk_adapter.hpp"

TEST(MockPsdkAdapter, InitializeSetsConfiguredModuleStatus) {
  dji_psdk_ros2::psdk::MockAdapterConfig config;
  config.enable_telemetry = true;
  config.enable_flight_control = false;
  config.enable_gimbal = true;
  config.enable_liveview = false;
  config.enable_hms = true;
  config.enable_low_speed_data = true;
  dji_psdk_ros2::psdk::MockPsdkAdapter adapter(config);

  const auto result = adapter.initialize();
  const auto status = adapter.status();

  EXPECT_TRUE(result.success);
  EXPECT_EQ(result.dji_return_code, 0u);
  EXPECT_TRUE(status.core_initialized);
  EXPECT_TRUE(status.telemetry_initialized);
  EXPECT_FALSE(status.flight_control_initialized);
  EXPECT_TRUE(status.gimbal_initialized);
  EXPECT_FALSE(status.liveview_initialized);
  EXPECT_TRUE(status.hms_initialized);
  EXPECT_TRUE(status.low_speed_data_initialized);
  EXPECT_TRUE(status.last_error.empty());
}

TEST(MockPsdkAdapter, CommandMethodsReturnDeterministicSuccess) {
  dji_psdk_ros2::psdk::MockPsdkAdapter adapter;
  ASSERT_TRUE(adapter.initialize().success);

  const auto joystick = adapter.obtainJoystickAuthority();
  const auto gimbal = adapter.rotateGimbal(1, 0, -10.0F, 0.0F, 45.0F, 1.5);
  const auto liveview = adapter.startLiveview(1, 0, [](uint8_t, uint8_t, const std::vector<uint8_t>&) {});

  EXPECT_TRUE(joystick.success);
  EXPECT_EQ(joystick.dji_return_code, 0u);
  EXPECT_TRUE(gimbal.success);
  EXPECT_EQ(gimbal.dji_return_code, 0u);
  EXPECT_TRUE(liveview.success);
  EXPECT_EQ(liveview.dji_return_code, 0u);
}

TEST(MockPsdkAdapter, EmitsSampleCallbacksForTopicVerification) {
  dji_psdk_ros2::psdk::MockPsdkAdapter adapter;
  ASSERT_TRUE(adapter.initialize().success);

  std::vector<dji_psdk_ros2::HmsRawItem> hms_items;
  uint8_t low_speed_channel = 0;
  std::vector<uint8_t> low_speed_data;
  uint8_t liveview_position = 0;
  uint8_t liveview_source = 0;
  std::vector<uint8_t> liveview_data;

  adapter.setHmsCallback([&](const auto& items) { hms_items = items; });
  adapter.setLowSpeedDataCallback([&](uint8_t channel, const auto& data) {
    low_speed_channel = channel;
    low_speed_data = data;
  });
  ASSERT_TRUE(adapter.startLiveview(1, 0, [&](uint8_t position, uint8_t source, const auto& h264) {
    liveview_position = position;
    liveview_source = source;
    liveview_data = h264;
  }).success);

  adapter.emitSampleHms();
  adapter.emitSampleLowSpeedData();
  adapter.emitSampleLiveviewPacket();

  ASSERT_EQ(hms_items.size(), 1u);
  EXPECT_EQ(hms_items[0].error_code, 1001u);
  EXPECT_EQ(low_speed_channel, 1u);
  EXPECT_EQ(low_speed_data, (std::vector<uint8_t>{0x10, 0x20, 0x30}));
  EXPECT_EQ(liveview_position, 1u);
  EXPECT_EQ(liveview_source, 0u);
  EXPECT_EQ(liveview_data, (std::vector<uint8_t>{0x00, 0x00, 0x00, 0x01, 0x65, 0x88}));
}
