# Payload-SDK-ROS2

[English](README.md) | [简体中文](README.zh-CN.md)

DJI Payload SDK ROS2 Implementation

## Current Scope

This repository currently implements the Mock MVP slice of the DJI Payload SDK
ROS 2 bridge. It provides ROS 2 interfaces, a mock PSDK adapter, and a runnable
bridge node for topic/service integration testing without DJI hardware.

Real DJI hardware support is intentionally deferred. The mock bridge does not
connect to an aircraft, does not configure PSDK HAL transport, does not convert
DJI native frames to ROS ENU, and does not decode H264 video.

## Repository Layout

```text
third_party/Payload-SDK/         DJI official Payload SDK submodule
src/dji_psdk_ros2_interfaces/    Custom msg/srv definitions
src/dji_psdk_ros2/               Mock bridge node and adapter
plan.md                          Long-term implementation plan
```

## Build in a ROS 2 Humble Environment

This Mac workspace does not include `ros2` or `colcon`; use an Ubuntu 22.04
ROS 2 Humble environment for build and runtime validation.

```bash
git submodule update --init --depth 1 third_party/Payload-SDK
colcon build --packages-select dji_psdk_ros2_interfaces dji_psdk_ros2 \
  --cmake-args -DDJI_PSDK_ROS2_ENABLE_REAL_PSDK=OFF
source install/setup.bash
```

## Run the Mock Bridge

```bash
ros2 launch dji_psdk_ros2 psdk_bridge.launch.py use_mock_adapter:=true
```

The node publishes mock data on:

```text
/dji_psdk/status
/dji_psdk/flight_status
/dji_psdk/gimbal/status
/dji_psdk/hms
/dji_psdk/liveview/h264
/dji_psdk/low_speed_data/rx
```

It exposes mock services under:

```text
/dji_psdk/flight/obtain_joystick_authority
/dji_psdk/flight/release_joystick_authority
/dji_psdk/flight/takeoff
/dji_psdk/flight/land
/dji_psdk/flight/go_home
/dji_psdk/gimbal/rotate
/dji_psdk/gimbal/set_mode
/dji_psdk/liveview/start
/dji_psdk/liveview/stop
/dji_psdk/low_speed_data/send
```

## Safety Notes

- Flight-control services are mock-only in this version and do not control hardware.
- `DJI_PSDK_ROS2_ENABLE_REAL_PSDK=ON` intentionally fails at configure time.
- Published telemetry uses DJI native frame conventions for now.
- Liveview publishes deterministic raw H264-like byte packets in mock mode.
