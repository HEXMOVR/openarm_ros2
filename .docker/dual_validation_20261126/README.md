# OpenArm + HexMovr 双路径 Docker 验证

本目录用于验证客户文档中的两种部署需求，不修改 `openarm_ros2` 源码和功能包：

1. ROS 2/colcon 路径：从客户源码构建 `openarm_can`、`openarm_hardware` 和 HexMovr ROS 2 包；
2. 独立 C++ 路径：用同一份客户源码独立构建 `openarm_can`，再由一个外部 C++ 工程通过 `find_package(OpenArmCAN)` 链接它。

## 创建镜像

宿主机需要 Docker 守护进程可用。默认读取：

```text
/home/hexmovr02/openarm_docker_test/customer_src/openarm_ros2
```

执行：

```bash
cd ~/openarm_ros2
chmod +x .docker/dual_validation_20261126/*.sh
.docker/dual_validation_20261126/build_validation_image.sh
```

如果客户源码在其他位置：

```bash
OPENARM_CUSTOMER_SOURCE=/path/to/customer/openarm_ros2 \
.docker/dual_validation_20261126/build_validation_image.sh
```

## 验证 ROS 2 路径

```bash
docker run --rm -it \
  openarm-hexmovr-validation:humble ros2
```

容器内会执行 `colcon build`，并检查 `openarm_can`、`openarm_hardware`、`openarm_hexmovr_dev`、`openarm_hexmovr_gravity` 和 `openarm_motion_tools`。

## 验证独立 C++ 路径

```bash
docker run --rm -it \
  openarm-hexmovr-validation:humble cpp
```

容器内会：

1. 从本地客户源码构建 `openarm_can`；
2. 安装到容器内的 `/opt/openarm-can`；
3. 编译一个独立 C++ 消费者；
4. 通过 `OpenArmCAN::openarm_can` 完成链接检查。

该 C++ 测试不会打开 CAN，也不会发送电机命令。

## 一次执行两条路径

```bash
docker run --rm -it \
  openarm-hexmovr-validation:humble all
```

## 说明

- 这是软件构建验证容器，不连接宿主机 CANable，不执行真实电机运动。
- ROS 2 构建和独立 C++ 构建使用同一份客户源码，但在容器内分别验证。
- `openarm_ker` 不在这两个验证范围内；它还需要单独构建 Python wheel 并安装到自己的虚拟环境。
