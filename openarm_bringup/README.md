# OpenArm Bringup

标准化 OpenArm ROS 2 启动与 MoveIt/Pilz 配置包。

本包负责：

- 单臂和双臂标准启动；
- `damiao` / `hexmovr` 硬件启动参数传递；
- 标准控制器配置和硬件 profile；
- MoveIt、Pilz 序列规划和标准规划场景支持；
- 基础姿态/增量命令工具。

录制、轨迹预处理/播放、双臂镜像属于 `openarm_motion_tools`；V2 HexMovr
抓夹力馈、CANable 固化和重力补偿镜像开发属于 `openarm_hexmovr_dev`，不再安装到本包。

## 标准启动

```bash
source /opt/ros/humble/setup.bash
source ~/openarm_ros2/install/local_setup.bash

ros2 launch openarm_bringup openarm.launch.py \
  use_fake_hardware:=false \
  motor_protocol:=hexmovr \
  hand:=false \
  can_fd:=false \
  return_to_zero_on_activate:=false \
  enable_motor_output:=false
```

双臂和 MoveIt 标准入口仍由 `openarm_bimanual_moveit_config` 提供；HexMovr
专用标准启动可使用该包中的 `hexmovr_demo.launch.py`。

## 构建

```bash
cd ~/openarm_ros2
colcon build --symlink-install
source ~/openarm_ros2/install/local_setup.bash
```
