# openarm_hexmovr_gravity

V2 双臂 HexMovr 的独立重力补偿 MoveIt 启动包。

该包：

- 固定使用 `openarm_v2.0` 模型和 HexMovr 协议；
- 通过 `left_can_interface`/`right_can_interface` 显式选择 SocketCAN 接口；
- 默认对左右臂开启重力补偿，但默认不打开电机输出；
- 保留 MoveIt、轨迹控制器和 RViz；
- 不修改标准 `openarm_bimanual_moveit_config/launch/hexmovr_demo.launch.py`；
- 不修改 `openarm_can` 协议层。

启动（先进行无输出验证）：

```bash
source /opt/ros/humble/setup.bash
source ~/openarm_ros2/install/local_setup.bash
ros2 launch openarm_hexmovr_gravity \
  openarm_v20_bimanual_hexmovr_gravity.launch.py
```

确认模型和控制器正常后，再打开双臂输出：

```bash
ros2 launch openarm_hexmovr_gravity \
  openarm_v20_bimanual_hexmovr_gravity.launch.py \
  enable_motor_output:=true
```

当前调试默认值：左臂重力比例 `0.40`、右臂 `0.45`，关节比例
`1.5,1.5,1.1,1.3,1.3,0.75,0.8`，单关节重力补偿限幅 `1.0 Nm`。
这些是 V2 调试值，不会改变标准启动入口的默认行为。

## 两种录制模式

### MoveIt 规划录制（标准角度轨迹）

默认 `free_mode:=false`。MoveIt、轨迹控制器和重力补偿全部运行，使用 RViz 或 MoveIt
程序规划并执行动作，同时用录制工具记录实际 `/joint_states`。这种方式适合获得标准、
可重复的关节角轨迹：

```bash
ros2 launch openarm_hexmovr_gravity \
  openarm_v20_bimanual_hexmovr_gravity.launch.py \
  enable_motor_output:=true \
  free_mode:=false
```

另一个终端录制：

```bash
ros2 run openarm_motion_tools openarm_teach_record.py \
  --arm both --include-gripper --rate 100 --no-fixed-dt \
  --outfile ~/openarm_ros2/bimanual_moveit_gravity_teach.yaml
```

### 重力补偿自由拖动录制

需要手动拖动示教时使用：

```bash
ros2 launch openarm_hexmovr_gravity \
  openarm_v20_bimanual_hexmovr_gravity.launch.py \
  enable_motor_output:=true \
  free_mode:=true
```

此模式关闭 MoveIt 和轨迹控制器，只保留双臂硬件、重力补偿和 `/joint_states`，因此可以
直接手动拖动。录制完成后若要回放，必须先停止自由态，再重新以 `free_mode:=false` 启动
MoveIt 模式。

## 双臂动作录制与回放

动作工具已经独立放在 `openarm_motion_tools`，并兼容本包启动的双臂控制器。
启动本包并确认左右控制器、`/joint_states` 正常后，录制双臂和双抓夹：

```bash
ros2 run openarm_motion_tools openarm_teach_record.py \
  --arm both \
  --include-gripper \
  --rate 100 \
  --no-fixed-dt \
  --outfile ~/openarm_ros2/bimanual_gravity_teach.yaml
```

录制过程中按 `SPACE` 开始/暂停，按 `w` 保存并退出。回放：

```bash
ros2 run openarm_motion_tools openarm_play_bimanual_motion.py \
  ~/openarm_ros2/bimanual_gravity_teach.yaml \
  --rate-scale 1.0 \
  --include-gripper \
  --check-current-start \
  --move-to-start \
  --move-to-start-duration 8.0
```

`--rate-scale` 大于 `1.0` 加快，小于 `1.0` 放慢。回放前必须保证本包的
`hand:=true` 和左右轨迹/抓夹控制器处于 active；不要同时启动直接占用抓夹 CAN ID
`0x08` 的开发节点。
