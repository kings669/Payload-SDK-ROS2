#include <gtest/gtest.h>

#include "dji_psdk_ros2/conversion/gimbal_conversions.hpp"
#include "dji_psdk_ros2/types.hpp"

TEST(GimbalConversions, CopiesMountPositionAnglesAndStatus) {
  const rclcpp::Time stamp(7, 8, RCL_ROS_TIME);
  dji_psdk_ros2::GimbalRawStatus raw;
  raw.mount_position = 1;
  raw.pitch_deg = -15.5F;
  raw.roll_deg = 1.25F;
  raw.yaw_deg = 92.0F;
  raw.raw_status = 6;

  const auto msg = dji_psdk_ros2::conversion::toGimbalStatusMsg(raw, stamp);

  EXPECT_EQ(msg.stamp.sec, 7);
  EXPECT_EQ(msg.stamp.nanosec, 8u);
  EXPECT_EQ(msg.mount_position, 1u);
  EXPECT_FLOAT_EQ(msg.pitch_deg, -15.5F);
  EXPECT_FLOAT_EQ(msg.roll_deg, 1.25F);
  EXPECT_FLOAT_EQ(msg.yaw_deg, 92.0F);
  EXPECT_EQ(msg.raw_status, 6u);
}
