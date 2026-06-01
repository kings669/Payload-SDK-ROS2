# Payload-SDK-ROS2

[English](README.md) | [简体中文](README.zh-CN.md)

DJI Payload SDK ROS2 实现

## 当前范围

本仓库用于实现 DJI Payload SDK 的 ROS 2 中间层。目前实现的是 Mock MVP
版本：提供 ROS 2 接口定义、模拟 PSDK 适配器，以及可运行的桥接节点，用于在
没有 DJI 硬件的情况下验证 topic/service 集成。

真实 DJI 硬件支持暂未启用。当前 mock bridge 不会连接无人机，不会配置 PSDK
HAL 通信链路，不会把 DJI 原生坐标系转换为 ROS ENU 坐标系，也不会解码 H264
视频流。

## 当前目录结构

```text
third_party/Payload-SDK/         DJI 官方 Payload SDK 子模块
src/dji_psdk_ros2_interfaces/    自定义 msg/srv 接口定义
src/dji_psdk_ros2/               Mock bridge 节点和适配器
plan.md                          长期实现计划
```

## 在 ROS 2 Humble 环境中构建

当前 Mac 工作区没有安装 `ros2` 和 `colcon`；请在 Ubuntu 22.04 + ROS 2
Humble 环境中进行构建和运行验证。

```bash
git submodule update --init --depth 1 third_party/Payload-SDK
colcon build --packages-select dji_psdk_ros2_interfaces dji_psdk_ros2 \
  --cmake-args -DDJI_PSDK_ROS2_ENABLE_REAL_PSDK=OFF
source install/setup.bash
```

## 运行 Mock Bridge

```bash
ros2 launch dji_psdk_ros2 psdk_bridge.launch.py use_mock_adapter:=true
```

节点会发布以下 mock 数据 topic：

```text
/dji_psdk/status
/dji_psdk/flight_status
/dji_psdk/gimbal/status
/dji_psdk/hms
/dji_psdk/liveview/h264
/dji_psdk/low_speed_data/rx
```

节点会提供以下 mock service：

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

## 安全说明

- 当前版本中的飞控 service 仅为 mock，不会控制真实硬件。
- `DJI_PSDK_ROS2_ENABLE_REAL_PSDK=ON` 会在 CMake 配置阶段主动失败。
- 当前发布的遥测数据保留 DJI 原生坐标系约定。
- Liveview 在 mock 模式下发布确定性的、类似 raw H264 的字节数据。
