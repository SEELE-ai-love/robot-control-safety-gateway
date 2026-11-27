# 第三方软件、依赖与参考来源声明

本仓库自研代码（`gateway/`、`perception/`、`mission_follow/`、`scripts/`、`tools/`、`docs/`）采用 MIT 许可证。项目开发、仿真与硬件在环测试依赖以下第三方开源组件，许可证均以本地仓库或系统包中的实际 `LICENSE` / `copyright` 文件核对为准：

| 组件名称 | 用途 | 核对版本 / 来源 | 实际核对许可证 |
| :--- | :--- | :--- | :--- |
| **PX4-Autopilot** | 飞控固件（SITL 仿真与 Pixhawk 6C SIH 固件） | Tag `v1.15.4` (`~/PX4-Autopilot/LICENSE`) | **BSD-3-Clause** |
| **px4_msgs** | ROS 2 与 PX4 uXRCE-DDS 消息定义 | `2.0.1` (`ws_offboard_control/src/px4_msgs/LICENSE`) | **BSD-3-Clause** |
| **px4_ros_com** | PX4 ROS 2 官方接口示例参考 | `0.1.0` (`ws_offboard_control/src/px4_ros_com/LICENSE`) | **BSD-3-Clause** |
| **Micro-XRCE-DDS-Agent** | Linux 侧 uXRCE-DDS 串口/UDP 通信代理 | `ws_offboard_control/src/Micro-XRCE-DDS-Agent/LICENSE` | **Apache-2.0** |
| **ROS 2 Humble (`rclcpp`/`rclpy`)** | 机器人通信中间件与节点运行时 | Ubuntu 22.04 apt `ros-humble-*` | **Apache-2.0** |
| **OpenCV 4** | ArUco 检测、相机标定与 `solvePnP` | Ubuntu 22.04 `4.5.4` (`/usr/share/doc/libopencv-core-dev/copyright`) | **Apache-2.0 AND BSD-3-Clause** |
| **GoogleTest** | `gateway/` 离线 C++ 单元测试框架 | Ubuntu 22.04 (`/usr/share/doc/googletest/copyright`) | **BSD-3-Clause** |
| **Fast-Drone-250 (`px4ctrl`)** | 仅借鉴其外部控制状态机分段与人工接管思想，**未复制任何源码** | https://github.com/ZJU-FAST-Lab/Fast-Drone-250 | 以其上游仓库 LICENSE 为准（未在本地克隆） |
