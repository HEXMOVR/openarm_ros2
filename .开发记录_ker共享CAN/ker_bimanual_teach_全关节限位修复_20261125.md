# `ker_bimanual_teach.yaml` 全关节限位修复（2026-11-25）

## 操作

- 原始文件：`../.开发实验_ker共享CAN/ker_bimanual_teach.yaml`
- 覆盖前备份：
  `../.开发实验_ker共享CAN/ker_bimanual_teach_before_full_clamp_20261125_142910.yaml`
- 修复方式：对所有关节和夹爪位置限幅到当前播放器限位内 `0.001 rad` 的安全边界；
  没有使用 `--allow-limit-violations`。
- 原始时间戳、点数和关节顺序保持不变。

## 修改统计

- 总点数：4356
- 被调整的采样点：3768
- 受影响关节：
  - `openarm_right_joint3`
  - `openarm_right_joint6`
  - `openarm_right_finger_joint1`
  - `openarm_left_joint2`
  - `openarm_left_joint4`
  - `openarm_left_joint6`
  - `openarm_left_finger_joint1`

## 验证

修复后的原始路径已通过：

```text
openarm_play_bimanual_motion.py --dry-run --rate-scale 0.5 --include-gripper
```

限位检查通过，未执行真实电机播放。
