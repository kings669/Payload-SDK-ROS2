# DJI Payload SDK ROS2 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use `superpowers:subagent-driven-development` (recommended) or `superpowers:executing-plans` to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build a ROS 2 bridge that converts DJI Payload SDK data, callbacks, and commands into ROS 2 topics, services, and actions through a clean middle layer.

**Architecture:** The implementation uses three layers: a PSDK adapter layer that owns DJI C API initialization and callbacks, a bridge/domain layer that converts DJI types into stable internal C++ models, and a ROS 2 node layer that exposes publishers, subscriptions, services, and parameters. The DJI official SDK remains a read-only submodule under `third_party/Payload-SDK`.

**Tech Stack:** ROS 2 `rclcpp`, `ament_cmake`, C++17, DJI Payload SDK C API, standard ROS messages (`sensor_msgs`, `geometry_msgs`, `nav_msgs`, `std_msgs`, `diagnostic_msgs`) plus project-specific interfaces in `dji_psdk_ros2_interfaces`.

---

## 1. Design Principles

- Keep `third_party/Payload-SDK` as upstream source. Do not edit it for normal ROS2 bridge work.
- Put ROS2 packages under `src/`.
- Keep DJI callback functions non-blocking. Callback code should copy data into a queue or cache and return quickly.
- Convert DJI frames and units explicitly before publishing ROS messages.
- Prefer standard ROS message types when they express the data accurately.
- Use custom interfaces only for DJI-specific state, command responses, and payload-specific data.
- Make hardware-dependent transport and platform setup configurable through ROS parameters.
- Make the bridge usable in two modes:
  - **Hardware mode:** links against `libpayloadsdk.a` and talks to the aircraft/payload.
  - **Mock mode:** uses fake PSDK adapters for CI and local development without DJI hardware.

## 2. Proposed Repository Layout

```text
Payload-SDK-ROS2/
├── plan.md
├── README.md
├── third_party/
│   └── Payload-SDK/
└── src/
    ├── dji_psdk_ros2_interfaces/
    │   ├── CMakeLists.txt
    │   ├── package.xml
    │   ├── msg/
    │   │   ├── FlightStatus.msg
    │   │   ├── GimbalStatus.msg
    │   │   ├── HmsInfo.msg
    │   │   ├── HmsInfoArray.msg
    │   │   ├── LiveviewPacket.msg
    │   │   ├── LowSpeedData.msg
    │   │   └── PSDKStatus.msg
    │   └── srv/
    │       ├── GimbalRotate.srv
    │       ├── GimbalSetMode.srv
    │       ├── JoystickAuthority.srv
    │       ├── StartLiveview.srv
    │       ├── StopLiveview.srv
    │       └── SendLowSpeedData.srv
    └── dji_psdk_ros2/
        ├── CMakeLists.txt
        ├── package.xml
        ├── config/
        │   └── psdk_bridge.yaml
        ├── include/dji_psdk_ros2/
        │   ├── conversion/
        │   │   ├── fc_subscription_conversions.hpp
        │   │   ├── gimbal_conversions.hpp
        │   │   └── hms_conversions.hpp
        │   ├── psdk/
        │   │   ├── psdk_adapter.hpp
        │   │   ├── real_psdk_adapter.hpp
        │   │   └── mock_psdk_adapter.hpp
        │   ├── ros/
        │   │   ├── psdk_bridge_node.hpp
        │   │   ├── telemetry_publishers.hpp
        │   │   ├── command_services.hpp
        │   │   └── liveview_publishers.hpp
        │   └── types.hpp
        ├── src/
        │   ├── conversion/
        │   │   ├── fc_subscription_conversions.cpp
        │   │   ├── gimbal_conversions.cpp
        │   │   └── hms_conversions.cpp
        │   ├── psdk/
        │   │   ├── real_psdk_adapter.cpp
        │   │   └── mock_psdk_adapter.cpp
        │   ├── ros/
        │   │   ├── psdk_bridge_node.cpp
        │   │   ├── telemetry_publishers.cpp
        │   │   ├── command_services.cpp
        │   │   └── liveview_publishers.cpp
        │   └── psdk_bridge_main.cpp
        ├── launch/
        │   └── psdk_bridge.launch.py
        └── test/
            ├── test_fc_subscription_conversions.cpp
            ├── test_hms_conversions.cpp
            ├── test_mock_adapter.cpp
            └── test_node_parameters.cpp
```

## 3. Middle Layer Design

### 3.1 PSDK Adapter Boundary

Create `dji_psdk_ros2::psdk::IPsdkAdapter` as the only interface that the ROS2 node layer uses.

Responsibilities:

- Initialize and deinitialize DJI core modules.
- Initialize optional DJI modules based on parameters:
  - `DjiFcSubscription_Init`
  - `DjiFlightController_Init`
  - `DjiGimbalManager_Init`
  - `DjiLiveview_Init`
  - `DjiHmsManager_Init`
  - `DjiLowSpeedDataChannel_Init`
- Subscribe and unsubscribe flight controller topics using `DjiFcSubscription_SubscribeTopic`.
- Read latest flight controller values using `DjiFcSubscription_GetLatestValueOfTopic`.
- Register callback-based modules such as HMS and low-speed data.
- Execute command APIs such as joystick authority, takeoff, landing, gimbal rotate, and low-speed data send.

The adapter returns internal C++ structs and typed status results instead of exposing DJI C structs directly to ROS node code.

### 3.2 Internal Domain Types

Create `types.hpp` with small internal structs:

```cpp
namespace dji_psdk_ros2 {

struct AdapterStatus {
  bool core_initialized;
  bool telemetry_initialized;
  bool flight_control_initialized;
  bool gimbal_initialized;
  bool liveview_initialized;
  bool hms_initialized;
  std::string last_error;
};

struct TelemetrySample {
  rclcpp::Time stamp;
  std::optional<geometry_msgs::msg::Quaternion> attitude;
  std::optional<geometry_msgs::msg::Vector3> velocity_neu_mps;
  std::optional<sensor_msgs::msg::NavSatFix> position;
  std::optional<dji_psdk_ros2_interfaces::msg::FlightStatus> flight_status;
  std::optional<dji_psdk_ros2_interfaces::msg::GimbalStatus> gimbal_status;
};

struct HmsSample {
  rclcpp::Time stamp;
  std::vector<dji_psdk_ros2_interfaces::msg::HmsInfo> items;
};

struct LiveviewPacket {
  rclcpp::Time stamp;
  uint8_t camera_position;
  uint8_t camera_source;
  std::vector<uint8_t> h264;
};

}
```

### 3.3 ROS2 Node Boundary

The node `dji_psdk_bridge` owns:

- Parameters.
- Publishers.
- Services.
- Timer-based telemetry polling.
- Callback queues for data pushed by DJI callbacks.
- Lifecycle-like state transitions, even if the first version uses a plain `rclcpp::Node`.

The node should not include DJI headers directly except where unavoidable in the real adapter implementation.

## 4. ROS2 API Mapping

### 4.1 Topics Published by the Bridge

| ROS2 topic | Type | Source PSDK module | Notes |
|---|---|---|---|
| `/dji_psdk/status` | `dji_psdk_ros2_interfaces/msg/PSDKStatus` | adapter state | Publish at 1 Hz. |
| `/dji_psdk/attitude` | `geometry_msgs/msg/QuaternionStamped` | `DJI_FC_SUBSCRIPTION_TOPIC_QUATERNION` | DJI uses Hamilton quaternion; document frame. |
| `/dji_psdk/velocity` | `geometry_msgs/msg/TwistStamped` | `DJI_FC_SUBSCRIPTION_TOPIC_VELOCITY` | DJI topic is NEU-like; conversion policy must be explicit. |
| `/dji_psdk/gps/fix` | `sensor_msgs/msg/NavSatFix` | `DJI_FC_SUBSCRIPTION_TOPIC_POSITION_FUSED` or GPS position | Use visible satellite count and signal level where available. |
| `/dji_psdk/flight_status` | `dji_psdk_ros2_interfaces/msg/FlightStatus` | `DJI_FC_SUBSCRIPTION_TOPIC_STATUS_FLIGHT` | Include raw enum and normalized labels. |
| `/dji_psdk/display_mode` | `std_msgs/msg/UInt8` | `DJI_FC_SUBSCRIPTION_TOPIC_STATUS_DISPLAYMODE` | Keep raw first; add custom enum later if needed. |
| `/dji_psdk/battery` | `sensor_msgs/msg/BatteryState` | whole/single battery topics | Start with whole battery. |
| `/dji_psdk/gimbal/status` | `dji_psdk_ros2_interfaces/msg/GimbalStatus` | gimbal angle/status subscription | Publish mount position and angles. |
| `/dji_psdk/hms` | `dji_psdk_ros2_interfaces/msg/HmsInfoArray` | `DjiHmsManager_RegHmsInfoCallback` | DJI pushes at 1 Hz. |
| `/dji_psdk/liveview/h264` | `dji_psdk_ros2_interfaces/msg/LiveviewPacket` | `DjiLiveview_StartH264Stream` callback | Raw H264 packets first. |
| `/dji_psdk/low_speed_data/rx` | `dji_psdk_ros2_interfaces/msg/LowSpeedData` | `DjiLowSpeedDataChannel_RegRecvDataCallback` | Include channel address and payload bytes. |

### 4.2 Topics Subscribed by the Bridge

| ROS2 topic | Type | Target PSDK API | Notes |
|---|---|---|---|
| `/dji_psdk/joystick` | `geometry_msgs/msg/TwistStamped` | `DjiFlightController_ExecuteJoystickAction` | Disabled by default; requires joystick authority. |
| `/dji_psdk/gimbal/rotate_cmd` | `geometry_msgs/msg/Vector3Stamped` | `DjiGimbalManager_Rotate` | Service is safer for first version; topic can be optional. |

### 4.3 Services Exposed by the Bridge

| ROS2 service | Type | Target PSDK API |
|---|---|---|
| `/dji_psdk/flight/obtain_joystick_authority` | `JoystickAuthority.srv` | `DjiFlightController_ObtainJoystickCtrlAuthority` |
| `/dji_psdk/flight/release_joystick_authority` | `JoystickAuthority.srv` | `DjiFlightController_ReleaseJoystickCtrlAuthority` |
| `/dji_psdk/flight/takeoff` | `std_srvs/srv/Trigger` | `DjiFlightController_StartTakeoff` |
| `/dji_psdk/flight/land` | `std_srvs/srv/Trigger` | `DjiFlightController_StartLanding` |
| `/dji_psdk/flight/go_home` | `std_srvs/srv/Trigger` | `DjiFlightController_StartGoHome` |
| `/dji_psdk/gimbal/rotate` | `GimbalRotate.srv` | `DjiGimbalManager_Rotate` |
| `/dji_psdk/gimbal/set_mode` | `GimbalSetMode.srv` | `DjiGimbalManager_SetMode` |
| `/dji_psdk/liveview/start` | `StartLiveview.srv` | `DjiLiveview_StartH264Stream` |
| `/dji_psdk/liveview/stop` | `StopLiveview.srv` | `DjiLiveview_StopH264Stream` |
| `/dji_psdk/low_speed_data/send` | `SendLowSpeedData.srv` | `DjiLowSpeedDataChannel_SendData` |

## 5. Parameters

Create `src/dji_psdk_ros2/config/psdk_bridge.yaml`:

```yaml
dji_psdk_bridge:
  ros__parameters:
    use_mock_adapter: false
    aircraft_mount_position: 1
    app_name: "dji_psdk_ros2"
    app_id: 0
    app_key: ""
    app_license: ""
    developer_account: ""
    baudrate: 921600
    uart_device: "/dev/ttyUSB0"
    enable_telemetry: true
    enable_flight_control: false
    enable_gimbal: true
    enable_liveview: false
    enable_hms: true
    enable_low_speed_data: false
    telemetry_rate_hz: 50.0
    status_rate_hz: 1.0
    frame_id_base: "dji_base"
    frame_id_body: "dji_body"
    frame_id_gimbal: "dji_gimbal"
    liveview_camera_position: 1
    liveview_camera_source: 0
```

Security note: real app credentials should usually be loaded from an untracked local YAML file or environment-specific launch override, not committed.

## 6. Implementation Tasks

### Task 1: Create ROS2 workspace package skeletons

**Files:**

- Create: `src/dji_psdk_ros2_interfaces/package.xml`
- Create: `src/dji_psdk_ros2_interfaces/CMakeLists.txt`
- Create: `src/dji_psdk_ros2/package.xml`
- Create: `src/dji_psdk_ros2/CMakeLists.txt`
- Create: `src/dji_psdk_ros2/config/psdk_bridge.yaml`
- Create: `src/dji_psdk_ros2/launch/psdk_bridge.launch.py`

- [ ] **Step 1: Create `dji_psdk_ros2_interfaces/package.xml`**

```xml
<?xml version="1.0"?>
<package format="3">
  <name>dji_psdk_ros2_interfaces</name>
  <version>0.1.0</version>
  <description>Custom ROS 2 interfaces for the DJI Payload SDK bridge.</description>
  <maintainer email="dev@example.com">Payload SDK ROS2 Maintainers</maintainer>
  <license>Apache-2.0</license>
  <buildtool_depend>ament_cmake</buildtool_depend>
  <buildtool_depend>rosidl_default_generators</buildtool_depend>
  <depend>builtin_interfaces</depend>
  <depend>std_msgs</depend>
  <exec_depend>rosidl_default_runtime</exec_depend>
  <member_of_group>rosidl_interface_packages</member_of_group>
  <export>
    <build_type>ament_cmake</build_type>
  </export>
</package>
```

- [ ] **Step 2: Create `dji_psdk_ros2/package.xml`**

```xml
<?xml version="1.0"?>
<package format="3">
  <name>dji_psdk_ros2</name>
  <version>0.1.0</version>
  <description>ROS 2 bridge for DJI Payload SDK telemetry, commands, liveview, and payload data.</description>
  <maintainer email="dev@example.com">Payload SDK ROS2 Maintainers</maintainer>
  <license>Apache-2.0</license>
  <buildtool_depend>ament_cmake</buildtool_depend>
  <depend>rclcpp</depend>
  <depend>std_msgs</depend>
  <depend>std_srvs</depend>
  <depend>sensor_msgs</depend>
  <depend>geometry_msgs</depend>
  <depend>diagnostic_msgs</depend>
  <depend>dji_psdk_ros2_interfaces</depend>
  <test_depend>ament_cmake_gtest</test_depend>
  <export>
    <build_type>ament_cmake</build_type>
  </export>
</package>
```

- [ ] **Step 3: Add initial build files**

`src/dji_psdk_ros2_interfaces/CMakeLists.txt`:

```cmake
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
```

`src/dji_psdk_ros2/CMakeLists.txt`:

```cmake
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
find_package(diagnostic_msgs REQUIRED)
find_package(dji_psdk_ros2_interfaces REQUIRED)

option(DJI_PSDK_ROS2_ENABLE_REAL_PSDK "Build real DJI PSDK adapter" ON)

add_library(${PROJECT_NAME}_core
  src/conversion/fc_subscription_conversions.cpp
  src/conversion/gimbal_conversions.cpp
  src/conversion/hms_conversions.cpp
  src/psdk/mock_psdk_adapter.cpp
  src/ros/telemetry_publishers.cpp
  src/ros/command_services.cpp
  src/ros/liveview_publishers.cpp
  src/ros/psdk_bridge_node.cpp
)

target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(${PROJECT_NAME}_core
  rclcpp std_msgs std_srvs sensor_msgs geometry_msgs diagnostic_msgs dji_psdk_ros2_interfaces
)

if(DJI_PSDK_ROS2_ENABLE_REAL_PSDK)
  target_sources(${PROJECT_NAME}_core PRIVATE src/psdk/real_psdk_adapter.cpp)
  target_include_directories(${PROJECT_NAME}_core PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../../third_party/Payload-SDK/psdk_lib/include
  )
endif()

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

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_fc_subscription_conversions test/test_fc_subscription_conversions.cpp)
  target_link_libraries(test_fc_subscription_conversions ${PROJECT_NAME}_core)
endif()

ament_package()
```

- [ ] **Step 4: Build to verify package discovery**

Run:

```bash
colcon build --packages-select dji_psdk_ros2_interfaces dji_psdk_ros2 --cmake-args -DDJI_PSDK_ROS2_ENABLE_REAL_PSDK=OFF
```

Expected: both packages configure and compile in mock mode.

- [ ] **Step 5: Commit**

```bash
git add src/dji_psdk_ros2_interfaces src/dji_psdk_ros2
git commit -m "feat: scaffold DJI PSDK ROS2 bridge packages"
```

### Task 2: Define custom ROS2 interfaces

**Files:**

- Create all files under `src/dji_psdk_ros2_interfaces/msg/`
- Create all files under `src/dji_psdk_ros2_interfaces/srv/`

- [ ] **Step 1: Create message definitions**

`FlightStatus.msg`:

```text
builtin_interfaces/Time stamp
uint8 raw_status
string label
```

`GimbalStatus.msg`:

```text
builtin_interfaces/Time stamp
uint8 mount_position
float32 pitch_deg
float32 roll_deg
float32 yaw_deg
uint8 raw_status
```

`HmsInfo.msg`:

```text
uint32 error_code
uint8 component_index
uint8 error_level
```

`HmsInfoArray.msg`:

```text
builtin_interfaces/Time stamp
HmsInfo[] items
```

`LiveviewPacket.msg`:

```text
builtin_interfaces/Time stamp
uint8 camera_position
uint8 camera_source
uint8[] h264
```

`LowSpeedData.msg`:

```text
builtin_interfaces/Time stamp
uint8 channel_address
uint8[] data
```

`PSDKStatus.msg`:

```text
builtin_interfaces/Time stamp
bool core_initialized
bool telemetry_initialized
bool flight_control_initialized
bool gimbal_initialized
bool liveview_initialized
bool hms_initialized
string last_error
```

- [ ] **Step 2: Create service definitions**

`GimbalRotate.srv`:

```text
uint8 mount_position
uint8 rotation_mode
float32 pitch_deg
float32 roll_deg
float32 yaw_deg
float64 duration_sec
---
bool success
uint32 dji_return_code
string message
```

`GimbalSetMode.srv`:

```text
uint8 mount_position
uint8 mode
---
bool success
uint32 dji_return_code
string message
```

`JoystickAuthority.srv`:

```text
bool enable
---
bool success
uint32 dji_return_code
string message
```

`StartLiveview.srv`:

```text
uint8 camera_position
uint8 camera_source
---
bool success
uint32 dji_return_code
string message
```

`StopLiveview.srv`:

```text
uint8 camera_position
uint8 camera_source
---
bool success
uint32 dji_return_code
string message
```

`SendLowSpeedData.srv`:

```text
uint8 channel_address
uint8[] data
---
bool success
uint32 dji_return_code
string message
```

- [ ] **Step 3: Build interfaces**

Run:

```bash
colcon build --packages-select dji_psdk_ros2_interfaces
```

Expected: interface generation succeeds.

- [ ] **Step 4: Commit**

```bash
git add src/dji_psdk_ros2_interfaces
git commit -m "feat: define DJI PSDK ROS2 interfaces"
```

### Task 3: Implement conversion layer with tests

**Files:**

- Create: `src/dji_psdk_ros2/include/dji_psdk_ros2/types.hpp`
- Create: `src/dji_psdk_ros2/include/dji_psdk_ros2/conversion/fc_subscription_conversions.hpp`
- Create: `src/dji_psdk_ros2/src/conversion/fc_subscription_conversions.cpp`
- Create: `src/dji_psdk_ros2/include/dji_psdk_ros2/conversion/gimbal_conversions.hpp`
- Create: `src/dji_psdk_ros2/src/conversion/gimbal_conversions.cpp`
- Create: `src/dji_psdk_ros2/include/dji_psdk_ros2/conversion/hms_conversions.hpp`
- Create: `src/dji_psdk_ros2/src/conversion/hms_conversions.cpp`
- Create: `src/dji_psdk_ros2/test/test_fc_subscription_conversions.cpp`
- Create: `src/dji_psdk_ros2/test/test_hms_conversions.cpp`

- [ ] **Step 1: Define conversion behavior**

Use these policies:

- Quaternion: publish values as received from DJI Hamilton order `w, x, y, z`.
- Velocity: first version publishes DJI NEU values without ENU conversion and names the frame `dji_neu`; add a warning in README. A later task can add ENU conversion after flight validation.
- GPS: convert latitude/longitude from radians or degrees according to DJI struct documentation before publishing. Add unit tests for the chosen conversion after confirming the struct fields in `dji_fc_subscription.h`.
- HMS: copy `errorCode`, `componentIndex`, and `errorLevel` into custom messages.

- [ ] **Step 2: Write failing tests**

Example for HMS:

```cpp
#include <gtest/gtest.h>
#include "dji_psdk_ros2/conversion/hms_conversions.hpp"

TEST(HmsConversions, CopiesAllFields) {
  dji_psdk_ros2::HmsRawItem raw;
  raw.error_code = 1234;
  raw.component_index = 2;
  raw.error_level = 3;

  const auto msg = dji_psdk_ros2::conversion::toHmsInfoMsg(raw);

  EXPECT_EQ(msg.error_code, 1234u);
  EXPECT_EQ(msg.component_index, 2u);
  EXPECT_EQ(msg.error_level, 3u);
}
```

- [ ] **Step 3: Implement minimal conversion code**

`types.hpp` should define raw wrapper structs independent from DJI headers:

```cpp
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace dji_psdk_ros2 {

struct HmsRawItem {
  uint32_t error_code{};
  uint8_t component_index{};
  uint8_t error_level{};
};

struct GimbalRawStatus {
  uint8_t mount_position{};
  float pitch_deg{};
  float roll_deg{};
  float yaw_deg{};
  uint8_t raw_status{};
};

struct AdapterCommandResult {
  bool success{};
  uint32_t dji_return_code{};
  std::string message;
};

}
```

- [ ] **Step 4: Run conversion tests**

Run:

```bash
colcon test --packages-select dji_psdk_ros2 --ctest-args -R "test_.*conversions" --output-on-failure
```

Expected: conversion tests pass in mock mode.

- [ ] **Step 5: Commit**

```bash
git add src/dji_psdk_ros2/include src/dji_psdk_ros2/src/conversion src/dji_psdk_ros2/test
git commit -m "feat: add DJI to ROS2 conversion layer"
```

### Task 4: Implement PSDK adapter interface and mock adapter

**Files:**

- Create: `src/dji_psdk_ros2/include/dji_psdk_ros2/psdk/psdk_adapter.hpp`
- Create: `src/dji_psdk_ros2/include/dji_psdk_ros2/psdk/mock_psdk_adapter.hpp`
- Create: `src/dji_psdk_ros2/src/psdk/mock_psdk_adapter.cpp`
- Create: `src/dji_psdk_ros2/test/test_mock_adapter.cpp`

- [ ] **Step 1: Define `IPsdkAdapter`**

```cpp
#pragma once

#include <functional>
#include <vector>
#include "dji_psdk_ros2/types.hpp"

namespace dji_psdk_ros2::psdk {

class IPsdkAdapter {
 public:
  using HmsCallback = std::function<void(const std::vector<HmsRawItem>&)>;
  using LiveviewCallback = std::function<void(uint8_t camera_position, uint8_t camera_source, const std::vector<uint8_t>& h264)>;
  using LowSpeedDataCallback = std::function<void(uint8_t channel_address, const std::vector<uint8_t>& data)>;

  virtual ~IPsdkAdapter() = default;
  virtual AdapterCommandResult initialize() = 0;
  virtual AdapterCommandResult shutdown() = 0;
  virtual AdapterStatus status() const = 0;
  virtual AdapterCommandResult obtainJoystickAuthority() = 0;
  virtual AdapterCommandResult releaseJoystickAuthority() = 0;
  virtual AdapterCommandResult takeoff() = 0;
  virtual AdapterCommandResult land() = 0;
  virtual AdapterCommandResult goHome() = 0;
  virtual AdapterCommandResult rotateGimbal(uint8_t mount_position, uint8_t mode, float pitch_deg, float roll_deg, float yaw_deg, double duration_sec) = 0;
  virtual AdapterCommandResult setGimbalMode(uint8_t mount_position, uint8_t mode) = 0;
  virtual AdapterCommandResult startLiveview(uint8_t camera_position, uint8_t camera_source, LiveviewCallback callback) = 0;
  virtual AdapterCommandResult stopLiveview(uint8_t camera_position, uint8_t camera_source) = 0;
  virtual AdapterCommandResult sendLowSpeedData(uint8_t channel_address, const std::vector<uint8_t>& data) = 0;
  virtual void setHmsCallback(HmsCallback callback) = 0;
  virtual void setLowSpeedDataCallback(LowSpeedDataCallback callback) = 0;
};

}
```

- [ ] **Step 2: Implement mock adapter**

The mock adapter should:

- Return success for all commands.
- Store status flags.
- Allow tests to inject fake HMS, liveview, and low-speed data callbacks.
- Never include DJI headers.

- [ ] **Step 3: Test mock command results**

Run:

```bash
colcon test --packages-select dji_psdk_ros2 --ctest-args -R test_mock_adapter --output-on-failure
```

Expected: mock adapter tests pass.

- [ ] **Step 4: Commit**

```bash
git add src/dji_psdk_ros2/include/dji_psdk_ros2/psdk src/dji_psdk_ros2/src/psdk src/dji_psdk_ros2/test/test_mock_adapter.cpp
git commit -m "feat: add PSDK adapter boundary and mock"
```

### Task 5: Implement ROS2 node publishers and services on mock adapter

**Files:**

- Create: `src/dji_psdk_ros2/include/dji_psdk_ros2/ros/psdk_bridge_node.hpp`
- Create: `src/dji_psdk_ros2/src/ros/psdk_bridge_node.cpp`
- Create: `src/dji_psdk_ros2/include/dji_psdk_ros2/ros/telemetry_publishers.hpp`
- Create: `src/dji_psdk_ros2/src/ros/telemetry_publishers.cpp`
- Create: `src/dji_psdk_ros2/include/dji_psdk_ros2/ros/command_services.hpp`
- Create: `src/dji_psdk_ros2/src/ros/command_services.cpp`
- Create: `src/dji_psdk_ros2/include/dji_psdk_ros2/ros/liveview_publishers.hpp`
- Create: `src/dji_psdk_ros2/src/ros/liveview_publishers.cpp`
- Create: `src/dji_psdk_ros2/src/psdk_bridge_main.cpp`

- [ ] **Step 1: Implement node construction**

The node must:

- Declare all parameters from `psdk_bridge.yaml`.
- Choose mock adapter when `use_mock_adapter=true`.
- Publish `/dji_psdk/status` at `status_rate_hz`.
- Register services listed in section 4.3.
- Register callback queues for HMS, liveview, and low-speed data.

- [ ] **Step 2: Implement service result mapping**

Every service response should follow this rule:

```cpp
response->success = result.success;
response->dji_return_code = result.dji_return_code;
response->message = result.message;
```

For `std_srvs/srv/Trigger`, map:

```cpp
response->success = result.success;
response->message = result.message;
```

- [ ] **Step 3: Run node in mock mode**

Run:

```bash
ros2 run dji_psdk_ros2 psdk_bridge_node --ros-args -p use_mock_adapter:=true
```

Expected:

- Node starts without DJI hardware.
- `/dji_psdk/status` appears in `ros2 topic list`.
- Service names appear in `ros2 service list`.

- [ ] **Step 4: Commit**

```bash
git add src/dji_psdk_ros2
git commit -m "feat: expose PSDK bridge ROS2 node API"
```

### Task 6: Implement real DJI PSDK adapter

**Files:**

- Create: `src/dji_psdk_ros2/include/dji_psdk_ros2/psdk/real_psdk_adapter.hpp`
- Create: `src/dji_psdk_ros2/src/psdk/real_psdk_adapter.cpp`
- Modify: `src/dji_psdk_ros2/CMakeLists.txt`

- [ ] **Step 1: Link PSDK includes and library by architecture**

Use:

```cmake
set(DJI_PSDK_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../../third_party/Payload-SDK)
target_include_directories(${PROJECT_NAME}_core PRIVATE ${DJI_PSDK_ROOT}/psdk_lib/include)

if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
  set(DJI_PSDK_LIB ${DJI_PSDK_ROOT}/psdk_lib/lib/aarch64-linux-gnu-gcc/libpayloadsdk.a)
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|amd64")
  set(DJI_PSDK_LIB ${DJI_PSDK_ROOT}/psdk_lib/lib/x86_64-linux-gnu-gcc/libpayloadsdk.a)
else()
  message(FATAL_ERROR "Unsupported architecture for DJI Payload SDK: ${CMAKE_SYSTEM_PROCESSOR}")
endif()

target_link_libraries(${PROJECT_NAME}_core ${DJI_PSDK_LIB} pthread)
```

- [ ] **Step 2: Implement real initialization order**

The first real adapter version should initialize in this order:

1. Platform/HAL setup copied from the closest Linux sample for the target platform.
2. `DjiCore_Init`.
3. `DjiFcSubscription_Init` when telemetry is enabled.
4. `DjiFlightController_Init` when flight control is enabled.
5. `DjiGimbalManager_Init` when gimbal is enabled.
6. `DjiHmsManager_Init` and `DjiHmsManager_RegHmsInfoCallback` when HMS is enabled.
7. `DjiLiveview_Init` when liveview is enabled.
8. `DjiLowSpeedDataChannel_Init` and receive callback registration when low-speed data is enabled.
9. `DjiCore_ApplicationStart`.

- [ ] **Step 3: Implement telemetry polling**

Subscribe at startup to the initial topic set:

- `DJI_FC_SUBSCRIPTION_TOPIC_QUATERNION`
- `DJI_FC_SUBSCRIPTION_TOPIC_VELOCITY`
- `DJI_FC_SUBSCRIPTION_TOPIC_POSITION_FUSED`
- `DJI_FC_SUBSCRIPTION_TOPIC_STATUS_FLIGHT`
- `DJI_FC_SUBSCRIPTION_TOPIC_STATUS_DISPLAYMODE`
- `DJI_FC_SUBSCRIPTION_TOPIC_BATTERY_INFO`
- `DJI_FC_SUBSCRIPTION_TOPIC_GIMBAL_ANGLES`

Use `DjiFcSubscription_GetLatestValueOfTopic` from the adapter polling method. Keep PSDK return codes in logs and status.

- [ ] **Step 4: Implement command APIs**

Map adapter methods to:

- `DjiFlightController_ObtainJoystickCtrlAuthority`
- `DjiFlightController_ReleaseJoystickCtrlAuthority`
- `DjiFlightController_StartTakeoff`
- `DjiFlightController_StartLanding`
- `DjiFlightController_StartGoHome`
- `DjiGimbalManager_Rotate`
- `DjiGimbalManager_SetMode`
- `DjiLiveview_StartH264Stream`
- `DjiLiveview_StopH264Stream`
- `DjiLowSpeedDataChannel_SendData`

- [ ] **Step 5: Hardware smoke test**

Run on target payload computer:

```bash
colcon build --packages-select dji_psdk_ros2_interfaces dji_psdk_ros2
source install/setup.bash
ros2 launch dji_psdk_ros2 psdk_bridge.launch.py use_mock_adapter:=false
```

Expected:

- DJI core initializes successfully.
- `/dji_psdk/status` reports initialized modules.
- Telemetry topics publish at configured rates.
- Disabled modules remain disabled without errors.

- [ ] **Step 6: Commit**

```bash
git add src/dji_psdk_ros2
git commit -m "feat: implement real DJI PSDK adapter"
```

### Task 7: Document usage and safety

**Files:**

- Modify: `README.md`
- Create: `docs/topics.md`
- Create: `docs/hardware_setup.md`
- Create: `docs/safety.md`

- [ ] **Step 1: Document build**

Include:

```bash
git submodule update --init --depth 1 third_party/Payload-SDK
colcon build --packages-select dji_psdk_ros2_interfaces dji_psdk_ros2
source install/setup.bash
```

- [ ] **Step 2: Document mock launch**

```bash
ros2 launch dji_psdk_ros2 psdk_bridge.launch.py use_mock_adapter:=true
```

- [ ] **Step 3: Document hardware launch**

```bash
ros2 launch dji_psdk_ros2 psdk_bridge.launch.py use_mock_adapter:=false params_file:=/path/to/local_psdk_bridge.yaml
```

- [ ] **Step 4: Document safety gates**

State clearly:

- Flight control is disabled by default.
- Joystick commands require explicit authority.
- Emergency motor stop is not exposed in the first version.
- Liveview raw H264 may be high bandwidth.
- Frame conventions must be validated before autonomous control.

- [ ] **Step 5: Commit**

```bash
git add README.md docs
git commit -m "docs: add DJI PSDK ROS2 bridge usage guide"
```

## 7. Verification Strategy

Run these checks before calling each milestone complete:

```bash
colcon build --packages-select dji_psdk_ros2_interfaces dji_psdk_ros2 --cmake-args -DDJI_PSDK_ROS2_ENABLE_REAL_PSDK=OFF
colcon test --packages-select dji_psdk_ros2 --event-handlers console_direct+
colcon test-result --verbose
```

Hardware milestone checks:

```bash
ros2 topic list | grep /dji_psdk
ros2 topic echo /dji_psdk/status --once
ros2 service list | grep /dji_psdk
```

Do not report hardware readiness until the bridge has been run on the actual target payload computer with DJI aircraft connected.

## 8. Initial Milestones

1. **M1 Mock bridge compiles:** package skeleton, interfaces, mock adapter, status publisher.
2. **M2 Telemetry publishes:** quaternion, velocity, GPS, flight status, battery, gimbal status.
3. **M3 Command services work in mock mode:** service responses and safety gates verified.
4. **M4 Real adapter links:** target platform can build against `libpayloadsdk.a`.
5. **M5 Hardware telemetry smoke test:** read-only telemetry works on aircraft.
6. **M6 Controlled command smoke test:** gimbal command first, then flight control only after safety review.

## 9. Open Engineering Decisions

- Confirm target platform first: Manifold 3, Jetson, Raspberry Pi, or x86 development host.
- Confirm target ROS2 distribution: Humble, Iron, Jazzy, or later.
- Confirm aircraft and payload camera model because liveview sources differ by model.
- Confirm whether velocity and position should be converted into ROS ENU immediately or published in DJI native frame first.
- Confirm whether camera image decoding should stay outside this package. Recommended first version publishes raw H264 and leaves decoding to a separate node.

