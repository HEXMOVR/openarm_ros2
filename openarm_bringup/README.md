# OpenArm Bringup

Launch files for single-arm and bimanual OpenArm ROS2 bringup.

## Launch Files

- `openarm.launch.py`: single arm
- `openarm.bimanual.launch.py`: dual arm

## Important Parameters

- `arm_type`: robot description variant, e.g. `openarm_v2.0`
- `can_interface`: CAN interface, default `can0`
- `motor_protocol`: `damiao` or `hexmovr`
- `hand`: enable gripper path; keep `false` for current HexMovr bringup
- `can_fd`: HexMovr uses standard CAN, so keep `false`
- `return_to_zero_on_activate`: whether hardware activates by moving to zero
- `enable_motor_output`: if `false`, ROS2 stays in observation-only mode

HexMovr-specific optional overrides:

- `joint1_send_can_id .. joint7_send_can_id`
- `joint1_recv_can_id .. joint7_recv_can_id`
- `joint1_enable_output .. joint7_enable_output`
- `kp1 .. kp7`
- `kd1 .. kd7`

## Build

```bash
source /opt/ros/humble/setup.bash
cd ~/openarm_ros2
colcon build --symlink-install
source ~/openarm_ros2/install/setup.bash
```

## HexMovr Current Status

The current HexMovr ROS2 path supports:

- state feedback through `openarm_hardware`
- single-arm bringup
- left/right model selection
- configurable CAN IDs
- safe observation mode

For the currently tested **left-arm HexMovr** path, the single-arm launch now defaults to this empirically validated gain set when `motor_protocol:=hexmovr`, `robot_preset:=left_arm`, and `arm_prefix:=left_`:

- `joint1: kp=12, kd=0.5`
- `joint2: kp=10, kd=0.4`
- `joint3: kp=8,  kd=0.3`
- `joint4: kp=5,  kd=0.2`
- `joint5: kp=5,  kd=0.2`
- `joint6: kp=5,  kd=0.2`
- `joint7: kp=5,  kd=0.2`

Any explicit `kp1..kp7` / `kd1..kd7` launch arguments still override these defaults.

The current HexMovr ROS2 path does **not** yet guarantee stable whole-arm position holding at every pose. In testing, MIT hold behavior is strongly pose-dependent. Treat the current integration as:

- stable state feedback
- cautious control testing
- not yet production-ready full-pose holding

## Recommended Bringup For This Arm

This physical arm is currently treated as a **left arm**.

Start in safe observation mode first:

```bash
ros2 launch openarm_bringup openarm.launch.py \
  use_fake_hardware:=false \
  arm_type:=openarm_v2.0 \
  robot_preset:=left_arm \
  controllers_file:=openarm_left_arm_hexmovr_controllers.yaml \
  can_interface:=can0 \
  motor_protocol:=hexmovr \
  hand:=false \
  can_fd:=false \
  arm_prefix:=left_ \
  return_to_zero_on_activate:=false \
  enable_motor_output:=false \
  launch_rviz:=false \
  joint1_send_can_id:=0x01 joint1_recv_can_id:=0x01 \
  joint2_send_can_id:=0x02 joint2_recv_can_id:=0x02 \
  joint3_send_can_id:=0x03 joint3_recv_can_id:=0x03 \
  joint4_send_can_id:=0x04 joint4_recv_can_id:=0x04 \
  joint5_send_can_id:=0x05 joint5_recv_can_id:=0x05 \
  joint6_send_can_id:=0x06 joint6_recv_can_id:=0x06 \
  joint7_send_can_id:=0x07 joint7_recv_can_id:=0x07
```

There is also a convenience launch for this exact configuration:

```bash
ros2 launch openarm_bringup openarm.hexmovr.left.launch.py
```

That shortcut defaults to:

- `left_arm`
- `hexmovr`
- `enable_motor_output=false`
- `can0`
- joint CAN IDs `0x01 .. 0x07`
- RViz disabled

In this mode:

- `/joint_states` updates normally
- the hardware interface does not continuously send MIT hold commands
- you can validate model side, joint directions, and static pose safely

## Enabling Motor Output

After validating state feedback and model alignment, you can test motor output:

```bash
ros2 launch openarm_bringup openarm.launch.py \
  use_fake_hardware:=false \
  arm_type:=openarm_v2.0 \
  robot_preset:=left_arm \
  controllers_file:=openarm_left_arm_hexmovr_controllers.yaml \
  can_interface:=can0 \
  motor_protocol:=hexmovr \
  hand:=false \
  can_fd:=false \
  arm_prefix:=left_ \
  return_to_zero_on_activate:=false \
  enable_motor_output:=true \
  launch_rviz:=false \
  joint1_send_can_id:=0x01 joint1_recv_can_id:=0x01 \
  joint2_send_can_id:=0x02 joint2_recv_can_id:=0x02 \
  joint3_send_can_id:=0x03 joint3_recv_can_id:=0x03 \
  joint4_send_can_id:=0x04 joint4_recv_can_id:=0x04 \
  joint5_send_can_id:=0x05 joint5_recv_can_id:=0x05 \
  joint6_send_can_id:=0x06 joint6_recv_can_id:=0x06 \
  joint7_send_can_id:=0x07 joint7_recv_can_id:=0x07
```

Current known limitation:

- position holding can vibrate at some poses
- stability is strongly pose-dependent
- this appears to be a control/plant issue, not a CAN decoding issue

For the current real left-arm HexMovr setup with RViz alignment, there is also a shortcut launch:

```bash
ros2 launch openarm_bringup openarm.hexmovr.left.visualized.launch.py
```

This includes:

- `left_arm`
- `hexmovr`
- `enable_motor_output:=false`
- `launch_rviz:=true`
- CAN IDs `0x01 .. 0x07`
- the current validated joint offsets
- the current validated `base_z` display alignment

## Safe Small Joint Moves

Do not hand-write absolute trajectory arrays unless you intend to move every joint to those exact positions.

Use the helper below instead. It reads current `/joint_states`, keeps every joint at its current position, and only adds a small increment to the joint you choose:

```bash
ros2 run openarm_bringup openarm_send_joint_increment.py --arm left --joint 1 --delta 0.05 --duration 3.0
```

Example for a small negative move on joint 6:

```bash
ros2 run openarm_bringup openarm_send_joint_increment.py --arm left --joint 6 --delta -0.03 --duration 3.0
```

The helper also supports multi-joint increments in one command:

```bash
ros2 run openarm_bringup openarm_send_joint_increment.py \
  --arm left \
  --move 1:0.05 \
  --move 2:-0.03 \
  --duration 3.0
```

To preview the resolved absolute targets without sending a trajectory, add `--dry-run`:

```bash
ros2 run openarm_bringup openarm_send_joint_increment.py \
  --arm left \
  --move 1:0.05 \
  --move 2:-0.03 \
  --duration 3.0 \
  --dry-run
```

The increment helper also enforces built-in per-joint safety limits by default:

- `joint1 .. joint3`: `0.05 rad`
- `joint4 .. joint7`: `0.10 rad`

To intentionally bypass those limits, add `--force`.

## Safe Increment Guidelines

For the current HexMovr left arm, treat incremental motion as the primary safe control path.

Recommended starting ranges:

- `joint1 .. joint3`: start with `0.03 ~ 0.05 rad` per command
- `joint4 .. joint7`: start with `0.05 ~ 0.10 rad` per command

Recommended trajectory duration:

- start with `2.0 ~ 3.0 s`
- only reduce below `2.0 s` after confirming the same motion is stable

Recommended progression:

1. First validate in `enable_motor_output:=false` observation mode.
2. Then enable motor output and test one joint at a time.
3. Then test two-joint combinations with small increments.
4. Only after that, attempt larger compound motions.

Current practical guidance:

- prefer one or two `--move` entries at a time
- keep compound moves small on `joint1 .. joint3`
- confirm the arm has settled before sending the next increment

Avoid these patterns:

- sending hand-written absolute arrays unless you explicitly want every joint to move to those exact absolute positions
- large first-step commands on `joint1 .. joint3`
- very short durations with multiple joint moves before stability is confirmed
- bypassing the built-in increment limits unless you have already validated that motion

## Capture And Replay Poses

Capture the current arm pose as JSON:

```bash
ros2 run openarm_bringup openarm_capture_pose.py --arm left --pretty
```

If the finger joint is present, the captured JSON also includes `gripper_joint_name` and `gripper_position`. Old 7-axis pose files remain valid.

You can save that output to a file and replay it later:

```bash
ros2 run openarm_bringup openarm_send_pose.py --file ~/openarm_ros2/openarm_bringup/poses/left_arm/home.json --duration 3.0
```

When a pose file contains gripper metadata, `openarm_send_pose.py` sends both the arm trajectory and the gripper target.

Preview a saved pose without sending it:

```bash
ros2 run openarm_bringup openarm_send_pose.py --file ~/openarm_ros2/openarm_bringup/poses/left_arm/home.json --dry-run
```

## Controller Config

For HexMovr use:

- `openarm_left_arm_hexmovr_controllers.yaml`
- `openarm_right_arm_hexmovr_controllers.yaml`

These reduce `controller_manager.update_rate` to `100 Hz`, which is more realistic for standard-CAN request/response polling than the default `750 Hz`.

## CAN IDs

If the real arm does not use `0x01 .. 0x07`, override the joint map explicitly. Example:

```bash
joint1_send_can_id:=0x01 joint1_recv_can_id:=0x01
joint2_send_can_id:=0x08 joint2_recv_can_id:=0x08
```

## Direction And Zero

The standard bringup assumes motor encoder direction and zero have already been
calibrated to match the URDF/model coordinates. Keep direction and zero
corrections in the motor-side tooling instead of adding ROS2-side sign or offset
overrides.

## Per-Joint Output Isolation

For ROS2-side control debugging you can disable motor output on selected joints while keeping the rest active.

Example: only enable joint 6 output, keep the others torque-free:

```bash
joint1_enable_output:=false \
joint2_enable_output:=false \
joint3_enable_output:=false \
joint4_enable_output:=false \
joint5_enable_output:=false \
joint6_enable_output:=true \
joint7_enable_output:=false
```

This is useful when a single pose-sensitive joint needs testing without exciting the full arm.

There is also a shortcut launch for this:

```bash
ros2 launch openarm_bringup openarm.hexmovr.left.single_joint.launch.py active_joint:=6
```

You can still override gains on top, for example:

```bash
ros2 launch openarm_bringup openarm.hexmovr.left.single_joint.launch.py \
  active_joint:=3 \
  kp3:=8 \
  kd3:=0.3
```

## What Was Fixed In This Bringup

For HexMovr, the ROS2 hardware path now uses:

- multi-turn position from `0xA3` for ROS2 `position`
- fast-state `0xA4` for velocity/current feedback

This avoids the single-turn wraparound problem that caused `position` jumps near `0` / `-2π`.
