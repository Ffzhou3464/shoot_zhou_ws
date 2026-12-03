# ROS 2 Jazzy 实车镜像

目标架构为 `linux/amd64`，基础镜像使用 `ros:jazzy-ros-base`。注意：当前 ROS apt 仓库的 `ros-jazzy-nav2-bringup` 硬依赖 `ros-jazzy-ros-gz-sim` 与 Gazebo Sim vendor 包，因此当前依赖清单无法保证镜像完全不含 Gazebo 组件。Docker 可用的 amd64 构建机上，在仓库根目录执行：

```bash
docker build --platform=linux/amd64 -f docker/Dockerfile.real -t shoot_zhou_real:jazzy .
docker save shoot_zhou_real:jazzy | gzip > shoot_zhou_real_jazzy.tar.gz
```

将 `shoot_zhou_real_jazzy.tar.gz` 复制到实车主机后导入：

```bash
docker load -i shoot_zhou_real_jazzy.tar.gz
mkdir -p real_maps
```

启动前在容器 shell 内确认相机支持并选择 `640x480 MJPEG`，再锁定手动曝光：

```bash
./docker/run_real_car.sh shell
v4l2-ctl -d /dev/video0 --list-formats-ext
v4l2-ctl -d /dev/video0 --list-ctrls
v4l2-ctl -d /dev/video0 --set-fmt-video=width=640,height=480,pixelformat=MJPG
v4l2-ctl -d /dev/video0 --set-ctrl=exposure_auto=1,exposure_absolute=100
exit
```

`exposure_absolute` 应按现场光照调整并固定；若摄像头控制名称不同，以 `--list-ctrls` 输出为准。将实车地图 YAML 与对应图像放入 `real_maps/`，地图文件名用 `map.yaml`，并确认雷达软链接 `/dev/rplidar`、底盘 `/dev/abot` 和射击器 `/dev/shoot` 存在且容器映射可见。

分别在终端中运行：

```bash
./docker/run_real_car.sh nav
./docker/run_real_car.sh lidar
./docker/run_real_car.sh control
```

`nav` 启动真实底盘、IMU、EKF、Nav2 与视觉；`lidar` 启动 A1 驱动；`control` 启动比赛控制节点。调试 shell 可用 `./docker/run_real_car.sh shell`。脚本以 host 网络/IPC、设备映射和 `--privileged` 运行；额外 launch 参数可直接追加到子命令后。
