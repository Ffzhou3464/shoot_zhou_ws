# ROS 2 Jazzy 实车镜像

目标架构为 `linux/amd64`，基础镜像使用 `ros:jazzy-ros-base`。注意：当前 ROS apt 仓库的 `ros-jazzy-nav2-bringup` 硬依赖 `ros-jazzy-ros-gz-sim` 与 Gazebo Sim vendor 包，因此当前依赖清单无法保证镜像完全不含 Gazebo 组件。Docker 可用的 amd64 构建机上，在仓库根目录执行：

仓库快速上手见 [根 README](../README.md)，完整目录导航见 [项目结构文档](../docs/PROJECT_STRUCTURE.md)。Docker 相关文件包括 `docker/Dockerfile.real`、`docker/run_real_car.sh`、`docker/entrypoint.sh`、`docker/99-shoot-car.rules` 与本说明。

```bash
docker build --platform=linux/amd64 -f docker/Dockerfile.real -t shoot_zhou_real:jazzy .
docker save shoot_zhou_real:jazzy | gzip > shoot_zhou_real_jazzy.tar.gz
```

将 `shoot_zhou_real_jazzy.tar.gz` 复制到实车主机后导入：

```bash
docker load -i shoot_zhou_real_jazzy.tar.gz
mkdir -p real_maps
```

IMU 首次启动会在底盘静止、水平放置时自动进行 60 秒校准并持久化到 `./real_maps/imu_calibration.yaml`；后续启动读取该文件。需要重新校准时运行 `./docker/run_real_car.sh imu-cal`。各模块日志分别写到 `./real_logs/{hardware,nav,vision,control,bridge}.log`。

默认相机为 Orbbec `640x480 @ 60fps`（`CAMERA_BACKEND=orbbec`、`ORBBEC_LAUNCH_FILE=gemini2.launch.py`），视觉处理率为 60 Hz。目标检测与线索识别节点订阅 CameraInfo，对非零畸变图像实时去畸变；仿真模式保持原始图像路径。当前实车未插入奥比中光，实际帧率与 CameraInfo 待现场确认。V4L2 可通过 `CAMERA_BACKEND=v4l2` 选择；该镜像对 MJPG 的既有兼容限制仍适用。需要检查或调整 V4L2 USB 相机时：

```bash
./docker/run_real_car.sh shell
v4l2-ctl -d /dev/video0 --list-formats-ext
v4l2-ctl -d /dev/video0 --list-ctrls
v4l2-ctl -d /dev/video0 --set-fmt-video=width=640,height=480,pixelformat=YUYV
exit
```

上述 `v4l2-ctl` 格式与曝光设置仅在 `CAMERA_BACKEND=v4l2` 且 `CAMERA_APPLY_V4L2=1` 时由启动脚本应用；`docker/run_real_car.sh` 会先读取 `--list-ctrls`，兼容 `auto_exposure` / `exposure_auto`、`exposure_time_absolute` / `exposure_absolute` 两组名称。默认相机后端为 Orbbec（`CAMERA_BACKEND=orbbec`、`ORBBEC_LAUNCH_FILE=gemini2.launch.py`、`CAMERA_FPS=60`）；V4L2 作为备选可设置 `CAMERA_BACKEND=v4l2`、`CAMERA_PIXEL_FORMAT=YUYV`。控件不支持或设置失败时启动脚本会记录 `WARNING` 并继续启动视觉节点。实车地图默认保存并读取 `./real_maps/field_map.yaml`（配套 `field_map.pgm`），并确认雷达软链接 `/dev/rplidar`、底盘 `/dev/abot` 和射击器 `/dev/shoot` 存在且容器映射可见。

完整实车入口会在同一容器中启动底盘/IMU/EKF、A1 雷达、相机（默认 Orbbec 640×480@60fps；V4L2 可选）、Nav2、默认 60Hz 的视觉目标检测以及 `8766` 遥测桥；等待 `/bt_navigator` 进入 active 后，前台启动比赛控制并停在“输入 1 起跑”。在仓库根目录运行：

```bash
./docker/run_real_car.sh start
```

## 实车命令行运行与 RViz2

实车仅通过命令行脚本启动各模式：

```bash
./docker/run_real_car.sh slam      # 在线建图；交互终端中自动启用键盘遥控
./docker/run_real_car.sh start     # 完整实车流程
./docker/run_real_car.sh shoot     # 射击驱动测试
./docker/run_real_car.sh imu-cal   # IMU 静止校准
```

无需重建镜像即可覆盖实车仓库中的 YAML、Launch 和指定 Python 核心文件：脚本默认只读挂载这些源文件到镜像安装路径，源文件缺失时跳过；设置 `SHOOT_MOUNT_SRC=0` 可关闭覆盖。可选的 `real_maps/car_env.sh` 会在脚本启动时自动 source，可用 `export NAME=value` 固定 `SHOOT_PULSE_MS`、`TAG_SIZE`、`SHOOT_CONTROL_ARGS` 等现场参数；修改后重新运行对应子命令即可生效。

运行 `./docker/run_real_car.sh slam` 即可启动建图流程；等待 `/slam_toolbox` active 后，有 `DISPLAY` 时自动启动容器内 RViz2，交互终端中以前台启动 `teleop_twist_keyboard`。退出键盘遥控或按 Ctrl+C 后会进入 cleanup，保存 `field_map.yaml` 与 `field_map.pgm` 并停止后台进程。宿主机同时存在 `DISPLAY` 和 `/tmp/.X11-unix` 时，脚本会尝试 `xhost +local:docker` 并向容器透传显示变量和 socket。主容器运行后，也可在另一终端检查并运行 RViz2：

```bash
docker exec -it shoot_zhou_real_active bash -lc 'command -v rviz2 || echo NO_RVIZ2'
docker exec -it shoot_zhou_real_active bash -lc 'rviz2'
```

若检查为 `NO_RVIZ2`，当前镜像没有 RViz2 可执行文件；本说明不要求在实车宿主机安装桌面依赖。地图和 IMU 标定保存在 `real_maps/`，日志保存在 `real_logs/`。

FastDDS 配置 `ros2_ws/src/shoot_bringup/config/fastdds_local_shm.xml` 将 UDP 接口白名单限制到 `127.0.0.1`，节点间通信使用本机共享内存；此配置不用于跨主机 ROS 2 DDS 通信。`slam` 模式直接启动 `slam_toolbox/launch/online_async_launch.py`，不启动 Nav2 规划与控制器。

`docker/99-shoot-car.rules` 是设备 udev 规则文件，安装或修改规则需要管理员权限。

开始在线建图并在按 Ctrl+C 时保存或覆盖为 `real_maps/field_map.yaml` 与 `real_maps/field_map.pgm`：

```bash
./docker/run_real_car.sh slam
```

停止建图时地图保存到 `./real_maps/field_map.yaml` 与 `field_map.pgm`。

`start` 和单独导航 `nav` 会自动加载 `./real_maps/field_map.yaml`；地图尚未生成时会提示并使用包内默认地图。单独测试射击器时不启动底盘、雷达或 Nav2，但会自动拉起相机、视觉目标检测和 `8766` 遥测桥（便于同步核对准星和 ArUco 测距）；发射器默认串口为 `/dev/shoot`、波特率为 `9600`，可按位置参数覆盖：

```bash
./docker/run_real_car.sh shoot
./docker/run_real_car.sh shoot /dev/ttyUSB1 9600
```

驱动就绪后按回车或输入 `1` 发射一发，输入 `q` 退出并清理驱动。

仿真一键入口也在仓库根目录：`./run_sim.sh` 无头运行，`./run_sim.sh gui` 显示 Gazebo；Nav2 就绪后均以前台控制节点等待输入 `1`，Ctrl+C 会结束整套启动进程。

单独调试仍可使用 `./docker/run_real_car.sh nav`、`lidar`、`control` 或 `shell`。Docker 容器使用 host 网络/IPC、设备映射和 `--privileged`；`start`、`slam`、`nav` 的额外 launch 参数可追加在子命令后。
