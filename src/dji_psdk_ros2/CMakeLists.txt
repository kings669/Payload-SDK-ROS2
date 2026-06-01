cmake_minimum_required(VERSION 3.8)
project(dji_psdk_ros2)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(dji_psdk_ros2_interfaces REQUIRED)

option(DJI_PSDK_ROS2_ENABLE_REAL_PSDK "Build real DJI PSDK adapter" OFF)
if(DJI_PSDK_ROS2_ENABLE_REAL_PSDK)
  message(FATAL_ERROR "The real DJI PSDK adapter is deferred; build the Mock MVP with DJI_PSDK_ROS2_ENABLE_REAL_PSDK=OFF.")
endif()

add_library(${PROJECT_NAME}_core
  src/conversion/data_conversions.cpp
  src/conversion/gimbal_conversions.cpp
  src/conversion/hms_conversions.cpp
  src/conversion/status_conversions.cpp
  src/psdk/mock_psdk_adapter.cpp
  src/ros/psdk_bridge_node.cpp
)

target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(${PROJECT_NAME}_core
  rclcpp
  std_msgs
  std_srvs
  sensor_msgs
  geometry_msgs
  dji_psdk_ros2_interfaces
)

add_executable(psdk_bridge_node src/psdk_bridge_main.cpp)
target_link_libraries(psdk_bridge_node ${PROJECT_NAME}_core)
ament_target_dependencies(psdk_bridge_node rclcpp)

install(TARGETS ${PROJECT_NAME}_core psdk_bridge_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME}_core)
ament_export_dependencies(
  rclcpp
  std_msgs
  std_srvs
  sensor_msgs
  geometry_msgs
  dji_psdk_ros2_interfaces
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_hms_conversions test/test_hms_conversions.cpp)
  target_link_libraries(test_hms_conversions ${PROJECT_NAME}_core)
  ament_target_dependencies(test_hms_conversions rclcpp dji_psdk_ros2_interfaces)

  ament_add_gtest(test_gimbal_conversions test/test_gimbal_conversions.cpp)
  target_link_libraries(test_gimbal_conversions ${PROJECT_NAME}_core)
  ament_target_dependencies(test_gimbal_conversions rclcpp dji_psdk_ros2_interfaces)

  ament_add_gtest(test_mock_adapter test/test_mock_adapter.cpp)
  target_link_libraries(test_mock_adapter ${PROJECT_NAME}_core)
  ament_target_dependencies(test_mock_adapter rclcpp dji_psdk_ros2_interfaces)
endif()

ament_package()
