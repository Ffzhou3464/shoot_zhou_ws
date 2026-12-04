# 项目结构与部署说明

本仓库同时维护 ROS 2 Jazzy 仿真/实车软件、ROS 2 Docker 部署文件和比赛记录。本文档树不展开 `build/`、`install/`、`log/`、`.git/` 缓存；视觉训练集、音频及网格资源按目录归组，文件本身仍保留在仓库。

## 目录树

```text
shoot_zhou_ws/
├── README.md
├── AGENTS.md
├── REAL_CAR_DEPLOY.md
├── .gitignore
├── .dockerignore
├── run_sim.sh
├── real_car_desktop_ui.py
├── remote_car_control.py
├── install_desktop_shortcut.sh
├── install_windows_shortcuts.ps1
├── 启动实车控制台.sh
├── icons/
│   ├── shootcar-console.svg
│   └── shootcar-console.ico
├── docs/
│   ├── PROJECT_STRUCTURE.md
│   ├── SIMULATION_JAZZY.md
│   └── reports/
│       ├── OVERNIGHT_REPORT.md
│       ├── overnight_comparison.png
│       └── overnight_stability.png
├── docker/
│   ├── 99-shoot-car.rules
│   ├── Dockerfile.real
│   ├── entrypoint.sh
│   ├── run_real_car.sh
│   └── README_DOCKER.md
├── real_maps/
│   └── .gitkeep
└── ros2_ws/
    └── src/  # ROS 2 Jazzy packages; existing source layout is unchanged
```

`real_maps/.gitkeep` 让空目录随仓库克隆。现场生成的地图、标定文件与 `vision_settings.json` 均由 `.gitignore` 排除；离线镜像包也不纳入 Git。

## ROS 2 包职责

| 包 | 职责 |
|---|---|
| `abot_driver_ros2` | 阿博特底盘、IMU、发射器串口驱动；串口帧解析、驱动参数、硬件 EKF 与 RPLIDAR launch。 |
| `abot_model` | 车体 URDF、STL 网格及仿真使用的 SDF 生成脚本。 |
| `shoot_bringup` | 仿真世界/场地、传感器与真值节点、Nav2/SLAM 启动、地图和仿真配置；`real_car.launch.py` 组织实车硬件、定位导航和视觉。 |
| `shoot_control_ros2` | 比赛状态机、导航/底盘控制、瞄准发射与语音播报；launch 暴露控制参数。 |
| `shoot_vision_ros2` | 线索 OCR/服务、视觉目标检测、相机标定与分类模型资源。 |

## 启动与配置职责

- `abot_driver_ros2/launch/hardware.launch.py`：真实底盘串口、IMU 和硬件 EKF；支持 60 秒静止校准、校准文件复用，以及单独关闭射击器/EKF；`rplidar_ros2_template.launch.py`：RPLIDAR 串口驱动模板。
- `shoot_bringup/launch/sim.launch.py`：Gazebo 仿真世界与车体；`nav.launch.py`：仿真导航；`slam.launch.py`：仿真建图；`real_car.launch.py`：实车硬件、A1 雷达、USB 相机、Nav2/SLAM 与视觉组合入口（雷达/相机可关，`use_slam:=true` 时直接启动 `slam_toolbox/launch/online_async_launch.py`，不启动 Nav2 规划/控制器或 AMCL）。
- `shoot_control_ros2/launch/shoot_control.launch.py`：比赛控制节点及自动开始、实/仿真时间和控制参数。
- `shoot_vision_ros2/launch/vision.launch.py`：相机、线索识别和目标检测节点。
- `abot_driver_ros2/config/driver.yaml`：底盘/IMU驱动参数；`hardware_ekf.yaml`：实车里程计融合。
- `shoot_bringup/config/ekf.yaml`：仿真状态估计；`nav2_params.yaml`：仿真导航；`nav2_params_realistic.yaml`：含传感噪声仿真的导航参数；`nav2_params_real.yaml`：实车导航参数。
- `slam_toolbox.yaml` 与 `slam_toolbox_localization.yaml`：建图与已建图定位；`fastdds_local_shm.xml`：本机 DDS 共享内存配置，UDP 接口白名单限于 `127.0.0.1`，不用于跨主机 ROS 2 DDS 通信。
- `shoot_vision_ros2/config/camera_calibration.yaml`：相机内参；`models/fruit_cls.onnx`、`templates/52.png` 为离线推理/模板资源。

## Docker 文件职责与实车导入

- `docker/Dockerfile.real`：目标平台 `linux/amd64`；安装 ROS Jazzy 导航、驱动、视觉依赖，优先安装 apt 的 `ros-jazzy-rplidar-ros`（ROS 包名 `rplidar_ros`），若不可用则构建 Slamtec 官方 `sllidar_ros2`；复制 `ros2_ws/src` 并执行非软链全量 `colcon build`，预缓存 RapidOCR 模型。
- `docker/entrypoint.sh`：source ROS Jazzy 与 overlay，并设置 `FASTRTPS_DEFAULT_PROFILES_FILE`。
- `docker/run_real_car.sh`：host 网络/IPC、设备访问、地图和日志挂载；`start` 启动实车导航/视觉并等待比赛输入，目标视觉默认 `15Hz`；`slam` 在线建图并在 Ctrl+C 保存地图，`imu-cal` 执行强制校准，`shoot` 独立测试射击串口；日志按模块存于 `real_logs/`。启动曝光前读取 V4L2 controls，兼容 `auto_exposure` / `exposure_auto` 与 `exposure_time_absolute` / `exposure_absolute`，不支持或设置失败时记录告警并继续启动。
- `shoot_bringup/scripts/web_telemetry_bridge.py`：8766 端口提供地图、扫描、路径、TF 位姿 JSON 和优先目标检测图像的 MJPEG 流。`real_car_desktop_ui.py` 是 PyQt5 原生桌面控制台，使用 `--mode race|slam|shoot|imu` 展示比赛、建图、射击或 IMU 校准界面；`shoot` 模式提供相机设备、TAG_SIZE、TARGET_RATE、V4L2 曝光和准星设置，保存到 `real_maps/vision_settings.json`，供 race/slam 模式复用。
- `run_sim.sh`：本地一键仿真，默认无头，传入 `gui` 显示 Gazebo；等待 Nav2 active 后前台等待比赛输入，Ctrl+C 清理启动进程。
- `启动实车控制台.sh`：使用系统 `/usr/bin/python3` 启动默认 race 原生 Qt 界面，也可追加 `slam`、`shoot` 或 `imu`。首次运行 `./install_desktop_shortcut.sh` 会在 Linux 桌面和应用菜单创建四种模式快捷方式；本机 Linux 模式依赖 apt 包 `python3-pyqt5`，各模式按钮通过 PTY 调用现有 `docker/run_real_car.sh`。
- `remote_car_control.py`：Windows/跨平台 OpenSSH 参数、远端 Bash 路径引用、状态与日志流、隧道和视觉设置读写线程；远端命令只依赖 Bash、GNU coreutils 与 Docker。`install_windows_shortcuts.ps1` 为 Windows Python 3.9+ 创建桌面虚拟环境、`remote_car.json` 和四个 `.lnk`；实车主机无需 Python 3、PyQt5 或 `v4l-utils`。`icons/shootcar-console.ico` 为 Windows 快捷方式图标。
- `docker/README_DOCKER.md`：镜像构建、相机固定曝光、Docker 子命令及原生桌面控制台安装/运行说明。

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

查看相机实际曝光控件名；启动脚本和射击 UI 会自动兼容新旧别名。UI“实时应用曝光”或命令行设置时应使用 `--list-ctrls` 输出的控件名。若 `real_maps/field_map.yaml` 存在则自动加载，否则提示并回退包内默认地图：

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

IMU 首次自动静止校准 60 秒并保存到 `real_maps/imu_calibration.yaml`；强制重新校准使用 `./docker/run_real_car.sh imu-cal`。实车原生桌面控制台安装系统 `python3-pyqt5` 后运行 `./install_desktop_shortcut.sh`，可从桌面选择比赛、建图、射击或 IMU 校准专用入口；遥测/视频接口使用 `8766` 端口。

驱动就绪后按回车或输入 `1` 发射，输入 `q` 退出。

仿真一键入口为 `./run_sim.sh`（无头）或 `./run_sim.sh gui`。需要分开调试时仍可单独使用 `nav`、`lidar`、`control`、`shoot`、`shell` 子命令；串口名、地图路径等参数可追加到对应子命令。

## 已知边界与当前验证状态

- 仿真侧使用 Gazebo 真值/仿真传感器，不能替代真实轮胎、串口时序、相机曝光、枪口外参和实弹命中标定；`REAL_CAR_DEPLOY.md` 列出实车首跑检查。
- 实车导航与感知入口不启动仿真专用业务节点；需由用户提供真实地图、设备节点和相机标定，并进行现场标定。
- Docker Hub 当前不存在 `osrf/ros:jazzy-ros-base` 标签；Dockerfile 使用可拉取的 amd64 `ros:jazzy-ros-base`。
- 当前 ROS apt 仓库中的 `ros-jazzy-nav2-bringup` 硬依赖 `ros-jazzy-ros-gz-sim` 及 Gazebo Sim vendor 包，与“镜像不含任何 Gazebo 组件”要求存在依赖冲突；Dockerfile 暂未绕过该硬依赖。
- Docker 离线镜像面向 `linux/amd64`；PyPI 清华/阿里云源失败时安装脚本会继续回退到官方 PyPI。
