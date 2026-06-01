cmake_minimum_required(VERSION 3.8)
project(dji_psdk_ros2_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/FlightStatus.msg"
  "msg/GimbalStatus.msg"
  "msg/HmsInfo.msg"
  "msg/HmsInfoArray.msg"
  "msg/LiveviewPacket.msg"
  "msg/LowSpeedData.msg"
  "msg/PSDKStatus.msg"
  "srv/GimbalRotate.srv"
  "srv/GimbalSetMode.srv"
  "srv/JoystickAuthority.srv"
  "srv/StartLiveview.srv"
  "srv/StopLiveview.srv"
  "srv/SendLowSpeedData.srv"
  DEPENDENCIES builtin_interfaces std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
