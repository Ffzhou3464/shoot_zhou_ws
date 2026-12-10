# 项目结构与部署说明

本仓库维护 ROS 2 Jazzy 实车比赛软件与 Docker 部署文件。本文档树不展开 `build/`、`install/`、`log/`、`.git/` 缓存；音频、模型与网格资源按目录归组。

## 目录树

```text
shoot_zhou_ws/
├── README.md
├── AGENTS.md
├── REAL_CAR_DEPLOY.md
├── .gitignore
├── .dockerignore
├── docs/
│   ├── PROJECT_STRUCTURE.md
├── docker/
│   ├── Dockerfile.real
│   ├── entrypoint.sh
│   ├── aim_shoot_tune.sh
│   ├── waypoint_tune.sh
│   ├── install_desktop_shortcuts.sh
│   ├── run_real_car.sh
│   ├── shoot_config.yaml
│   └── README_DOCKER.md
├── real_maps/
│   └── .gitkeep
└── ros2_ws/
    └── src/  # ROS 2 Jazzy packages; existing source layout is unchanged
```

`real_maps/.gitkeep` 让空目录随仓库克隆。现场生成的地图与标定文件由 `.gitignore` 排除；离线镜像包也不纳入 Git。

## ROS 2 包职责

| 包 | 职责 |
|---|---|
| `abot_driver_ros2` | 阿博特底盘、IMU、发射器串口驱动；串口帧解析、驱动参数、硬件 EKF 与 RPLIDAR launch。 |
| `abot_model` | 实车描述使用的车体 URDF 与 STL 网格。 |
| `shoot_bringup` | 实车硬件、定位导航与视觉启动；包含地图自动点位生成、场地叠加和雷达扫描过滤。 |
| `shoot_control_ros2` | 比赛状态机、导航/底盘控制、瞄准发射与语音播报；launch 暴露控制参数。 |
| `shoot_vision_ros2` | UVC 相机采集与 Soft AE、ArUco/环形靶检测、RapidOCR 线索识别、本地 ONNX 分类模型。 |

## 启动与配置职责

- `abot_driver_ros2/launch/hardware.launch.py`：真实底盘串口、IMU 和硬件 EKF；支持 60 秒静止校准、校准文件复用，以及单独关闭射击器/EKF；`rplidar_ros2_template.launch.py`：RPLIDAR 串口驱动模板。
- `shoot_bringup/launch/real_car.launch.py`：实车硬件、RPLIDAR S2、UVC 相机、Nav2/SLAM 与视觉组合入口。实车导航默认使用 Nav2+MPPI；`use_slam:=true` 时启动 `slam_toolbox/launch/online_async_launch.py`，不启动 Nav2 规划/控制器或 AMCL。
- `shoot_control_ros2/launch/shoot_control.launch.py`：实车比赛控制节点及开始和控制参数。
- `shoot_vision_ros2/launch/vision.launch.py`：相机、线索识别和目标检测节点。
- `abot_driver_ros2/config/driver.yaml`：底盘/IMU驱动参数；`hardware_ekf.yaml`：实车里程计融合。
- `shoot_bringup/config/nav2_params_real.yaml`：实车导航参数；`slam_toolbox.yaml`：实车在线建图参数。
- `fastdds_local_shm.xml`：本机 DDS 共享内存配置，UDP 接口白名单限于 `127.0.0.1`，不用于跨主机 ROS 2 DDS 通信。
- `shoot_vision_ros2/config/camera_calibration.yaml`：相机内参；`models/fruit_cls.onnx`、`templates/52.png` 为离线推理/模板资源。

## Docker 文件职责与实车导入

- `docker/Dockerfile.real`：目标平台 `linux/amd64`；安装 ROS Jazzy 导航、相机和视觉依赖；从仓库内 vendored 的 `ros2_ws/src/rplidar_ros` 构建 S2 驱动；复制 `ros2_ws/src` 并执行全量 `colcon build`，验证并预热 RapidOCR 模型。
- `docker/entrypoint.sh`：source ROS Jazzy 与 overlay，并设置 `FASTRTPS_DEFAULT_PROFILES_FILE`。
- `docker/shoot_config.yaml`：实车运行功能开关模板，可控制 RViz2、轻量摄像头预览、Soft AE、图像旋转和豆包思考模式。
- `docker/run_real_car.sh`：host 网络/IPC、设备访问、地图和日志挂载；支持 `shell`、`slam`、`start`、`shoot`、`imu-cal` 等子命令。选定源码、launch 与 YAML 以只读热挂载覆盖，无需重建镜像；UVC 默认 640×480 MJPG/60 Hz、旋转 180°，锐度/对比度为 3/32，Soft AE 目标亮度 110、曝光上限 140；实车码边长 0.05 m、字典 `alvar_5x5`、固定相机靶距 1.35 m、检测处理率参数 120 Hz。实车完整导航流程默认 Nav2+MPPI，`fast_omni_executor:=false`；日志按模块存于 `real_logs/`。
- 运行开关优先级：命令行显式环境变量 > `SHOOT_CONFIG_YAML` 指定文件 > 桌面 `shoot_config.yaml` > 仓内 `docker/shoot_config.yaml` > `real_maps/car_env.sh`。
- `docker/aim_shoot_tune.sh`：以热挂载启动实车相机、目标检测和调参节点，再打开宿主机 GTK 3 瞄准调参窗口；快捷方式为 `~/Desktop/Abot瞄准调参.desktop`。
- `shoot_control_ros2/scripts/aim_shoot_tuner.py`：`--mode node` 负责容器内 ROS 2 参数、遥测和预览传输，`--mode host-ui` 负责宿主机 GTK 3 控制台及准星/射击参数调整。
- `docker/waypoint_tune.sh`：以热挂载启动点位标定用 ROS 2 节点和宿主机地图界面；`shoot_control_ros2/scripts/waypoint_tuner.py` 提供 `--mode node` 与 `--mode host-ui`，通过本机回环接口传输位姿、遥控和点位保存请求。
- `docker/install_desktop_shortcuts.sh`：在 `~/Desktop` 或 `~/桌面` 安装 `Abot点位标定.desktop`，双击后在终端运行点位标定入口；不覆盖瞄准快捷方式或桌面 `shoot_config.yaml`。
- `docker/README_DOCKER.md`：当前实车架构、热挂载文件清单和 Docker 运行入口。

离线镜像包导入与运行（假设仓库和镜像包已复制到实车主机）：

```bash
cd ~/shoot_zhou_ws
sudo docker load -i shoot_zhou_real_jazzy.tar.gz
docker image inspect shoot_zhou_real:jazzy
mkdir -p real_maps
# 建图后自动生成 real_maps/field_map.yaml 与 field_map.pgm
ls -l /dev/abot /dev/shoot /dev/rplidar /dev/video0
v4l2-ctl -d /dev/video0 --list-formats-ext
v4l2-ctl -d /dev/video0 --set-fmt-video=width=640,height=480,pixelformat=MJPG
v4l2-ctl -d /dev/video0 --list-ctrls
```

查看相机实际曝光控件名；启动脚本会兼容新旧控件别名；命令行设置时应使用 `--list-ctrls` 输出的控件名。导航启动要求 `real_maps/field_map.yaml` 已存在，缺少地图时脚本报错并提示先建图：

```bash
./docker/run_real_car.sh start
```

在线建图并在 Ctrl+C 时保存或覆盖到 `real_maps/field_map.yaml` 和 `real_maps/field_map.pgm`：

```bash
./docker/run_real_car.sh slam
```

单独测试射击器（默认 `/dev/shoot`、`9600`；可选指定串口和波特率）：

```bash
./docker/run_real_car.sh shoot
./docker/run_real_car.sh shoot /dev/ttyUSB1 9600
```

IMU 首次自动静止校准 60 秒并保存到 `real_maps/imu_calibration.yaml`；强制重新校准使用 `./docker/run_real_car.sh imu-cal`。实车模式通过 `./docker/run_real_car.sh slam|start|shoot|imu-cal` 命令行运行。容器启动时自动透传可用的 X11 显示；在主容器内可检查并运行 `rviz2`。

驱动就绪后按回车或输入 `1` 发射，输入 `q` 退出。

## 已知边界与当前验证状态

- 实车运行仍需现场地图、设备节点、相机标定和射击参数，并应完成现场标定。
- Docker Hub 当前不存在 `osrf/ros:jazzy-ros-base` 标签；Dockerfile 使用可拉取的 amd64 `ros:jazzy-ros-base`。
- Docker 离线镜像面向 `linux/amd64`；PyPI 清华/阿里云源失败时安装脚本会继续回退到官方 PyPI。
