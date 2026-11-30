# OpenArm ROS 2 — HexMovr

OpenArm ROS 2 的 HexMovr 适配版本，提供 ros2_control 硬件接口、MoveIt 双臂配置和 SocketCAN 控制支持。

## 环境要求

- Ubuntu 22.04；
- ROS 2 Humble；
- 已配置的 SocketCAN 接口，例如 `can0`、`can1`；
- HexMovr 电机使用经典 CAN，启动时设置 `can_fd:=false`；
- 已安装项目所需的机器人描述和 ROS 2 依赖。

确认 CAN 接口：

```bash
ip -details link show can0
ip -details link show can1
```

左右机械臂与 CAN 接口的对应关系必须根据实际接线确认，不能依赖 CANable 的插入顺序。

## 获取 HexMovr CAN 库

本项目通过 `openarm.repos` 固定获取适配后的 `openarm_can`：

```bash
sudo apt install python3-vcstool
vcs import . < openarm.repos
```

## 构建

```bash
source /opt/ros/humble/setup.bash

rosdep update
rosdep install --from-paths . --ignore-src -r -y

colcon build --symlink-install \
  --cmake-args \
  -DCMAKE_BUILD_TYPE=Release \
  -DOPENARM_CAN_BUILD_CLI=OFF

source install/local_setup.bash
```

`OPENARM_CAN_BUILD_CLI=OFF` 用于跳过不必要的 CLI 工具构建，不影响 ROS 2 硬件接口和 MIT 控制。

## 双臂 HexMovr 启动

建议先关闭电机输出，确认 CAN 映射和反馈正常：

```bash
ros2 launch openarm_bimanual_moveit_config \
  hexmovr_demo.launch.py \
  use_fake_hardware:=false \
  right_can_interface:=can0 \
  left_can_interface:=can1 \
  motor_protocol:=hexmovr \
  hand:=true \
  can_fd:=false \
  return_to_zero_on_activate:=false \
  enable_motor_output:=false
```

确认反馈和 CAN 映射无误后，再开启电机输出：

```bash
ros2 launch openarm_bimanual_moveit_config \
  hexmovr_demo.launch.py \
  use_fake_hardware:=false \
  right_can_interface:=can0 \
  left_can_interface:=can1 \
  motor_protocol:=hexmovr \
  hand:=true \
  can_fd:=false \
  return_to_zero_on_activate:=false \
  enable_motor_output:=true \
  left_enable_motor_output:=true \
  right_enable_motor_output:=true
```

`can0` 和 `can1` 只是示例，请按现场实际映射替换。开启输出前确认机械臂处于安全姿态，并准备急停或断电措施。

## 基本检查

```bash
ros2 control list_controllers
ros2 topic hz /joint_states
ros2 topic echo /joint_states --once
```

启动日志中应确认：

```text
protocol=hexmovr
enable_motor_output=true/false
HexMovr feedback ...
```

输出关闭时仍可读取反馈，但不会发送 MIT 控制命令，也不会执行自动回零。

## 许可证

本项目沿用 OpenArm 的 Apache License 2.0，详见 [LICENSE](LICENSE)。

## 相关链接

- OpenArm：<https://github.com/enactic>
- ROS 2 Humble：<https://docs.ros.org/en/humble/>
