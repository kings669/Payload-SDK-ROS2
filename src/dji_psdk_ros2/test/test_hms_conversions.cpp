#include <gtest/gtest.h>

#include "dji_psdk_ros2/conversion/hms_conversions.hpp"
#include "dji_psdk_ros2/types.hpp"

TEST(HmsConversions, CopiesAllFieldsIntoMessage) {
  dji_psdk_ros2::HmsRawItem raw;
  raw.error_code = 1234;
  raw.component_index = 2;
  raw.error_level = 3;

  const auto msg = dji_psdk_ros2::conversion::toHmsInfoMsg(raw);

  EXPECT_EQ(msg.error_code, 1234u);
  EXPECT_EQ(msg.component_index, 2u);
  EXPECT_EQ(msg.error_level, 3u);
}

TEST(HmsConversions, BuildsArrayWithStampAndItems) {
  const rclcpp::Time stamp(10, 20, RCL_ROS_TIME);
  std::vector<dji_psdk_ros2::HmsRawItem> raw_items(2);
  raw_items[0].error_code = 42;
  raw_items[0].component_index = 1;
  raw_items[0].error_level = 2;
  raw_items[1].error_code = 99;
  raw_items[1].component_index = 3;
  raw_items[1].error_level = 4;

  const auto msg = dji_psdk_ros2::conversion::toHmsInfoArrayMsg(raw_items, stamp);

  EXPECT_EQ(msg.stamp.sec, 10);
  EXPECT_EQ(msg.stamp.nanosec, 20u);
  ASSERT_EQ(msg.items.size(), 2u);
  EXPECT_EQ(msg.items[0].error_code, 42u);
  EXPECT_EQ(msg.items[1].error_code, 99u);
}
