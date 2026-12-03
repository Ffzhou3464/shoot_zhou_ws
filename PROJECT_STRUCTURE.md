# 项目结构与部署说明

本仓库同时维护 ROS 2 Jazzy 仿真/实车软件、ROS 2 Docker 部署文件和比赛记录。本文档树不展开 `build/`、`install/`、`log/`、`.git/` 缓存；视觉训练集、音频及网格资源按目录归组，文件本身仍保留在仓库。

## 目录树

```text
shoot_zhou_ws/
├── .dockerignore
├── .gitignore
├── AGENTS.md
├── README_JAZZY.md
├── REAL_CAR_DEPLOY.md
├── OVERNIGHT_REPORT.md
├── PROJECT_STRUCTURE.md
├── run_sim.sh                              # 本地仿真一键入口
├── real_car_desktop_ui.py                  # PyQt5 原生实车控制台（race/slam/shoot/imu）
├── install_desktop_shortcut.sh             # 创建四种桌面与应用菜单快捷方式
├── 启动实车控制台.sh                        # 默认启动 race 模式的桌面入口
├── icons/shootcar-console.svg               # 桌面图标
├── overnight_comparison.png
├── overnight_stability.png
├── shoot_zhou_real_jazzy.tar.gz           # 构建成功后生成的本地离线包，不纳入 Git
├── docker/
│   ├── Dockerfile.real
│   ├── entrypoint.sh
│   ├── run_real_car.sh
│   └── README_DOCKER.md
└── ros2_ws/
    └── src/
        ├── abot_driver_ros2/
        │   ├── CMakeLists.txt
        │   ├── package.xml
        │   ├── config/{driver.yaml,hardware_ekf.yaml}
        │   ├── include/abot_driver_ros2/{serial_frame.hpp,simple_dataframe.hpp}
        │   ├── launch/{hardware.launch.py,rplidar_ros2_template.launch.py}
        │   └── src/{base_driver.cpp,imu_filter.cpp,serial_frame.cpp,shoot_driver.cpp,simple_dataframe.cpp}
        ├── abot_model/
        │   ├── CMakeLists.txt
        │   ├── package.xml
        │   ├── model.config
        │   ├── urdf/abot_model.urdf
        │   ├── meshes/{base_link,camera_link,link_left_s,link_left_w,link_right_s,link_right_w}.STL
        │   └── scripts/urdf_to_gz_sdf.py
        ├── shoot_bringup/
        │   ├── CMakeLists.txt
        │   ├── package.xml
        │   ├── config/{ekf.yaml,fastdds_local_shm.xml,nav2_params.yaml,nav2_params_real.yaml,nav2_params_realistic.yaml,slam_toolbox.yaml,slam_toolbox_localization.yaml}
        │   ├── launch/{nav.launch.py,real_car.launch.py,sim.launch.py,slam.launch.py}
        │   ├── maps/{shoot.yaml,shoot.pgm}
        │   ├── models/{shoot_clue_board,shoot_moving_target,shoot_ring_target,shoot_rotating_target,shoot_tag_textures}/
        │   └── scripts/{add_official_arena.py,generate_official_assets.py,generate_sim_map.py,map_io.py,map_scan.py,map_to_gz_world.py,shoot_sim.py,sim_disturbance.py,target_motion.py,truth_odom.py,web_telemetry_bridge.py}
        ├── shoot_control_ros2/
        │   ├── package.xml
        │   ├── setup.py
        │   ├── setup.cfg
        │   ├── launch/shoot_control.launch.py
        │   ├── mp3/                                # 播报音频、move/ 与 spin/ 子目录
        │   └── shoot_control_ros2/{__init__.py,competition_node.py}
        └── shoot_vision_ros2/
            ├── CMakeLists.txt
            ├── package.xml
            ├── requirements.txt
            ├── config/camera_calibration.yaml
            ├── launch/vision.launch.py
            ├── models/fruit_cls.onnx
            ├── templates/52.png
            ├── scripts/{camera_info_calibrator.py,clue_detection_node.py,illumination.py,target_detector_node.py}
            └── training/{README.md,illumination_stress_test.py,object_dataset/,samples/}
```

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
- `shoot_bringup/launch/sim.launch.py`：Gazebo 仿真世界与车体；`nav.launch.py`：仿真导航；`slam.launch.py`：仿真建图；`real_car.launch.py`：实车硬件、A1 雷达、USB 相机、Nav2/SLAM 与视觉组合入口（雷达/相机可关，`use_slam:=true` 时 Nav2 不启动 AMCL）。
- `shoot_control_ros2/launch/shoot_control.launch.py`：比赛控制节点及自动开始、实/仿真时间和控制参数。
- `shoot_vision_ros2/launch/vision.launch.py`：相机、线索识别和目标检测节点。
- `abot_driver_ros2/config/driver.yaml`：底盘/IMU驱动参数；`hardware_ekf.yaml`：实车里程计融合。
- `shoot_bringup/config/ekf.yaml`：仿真状态估计；`nav2_params.yaml`：仿真导航；`nav2_params_realistic.yaml`：含传感噪声仿真的导航参数；`nav2_params_real.yaml`：实车导航参数。
- `slam_toolbox.yaml` 与 `slam_toolbox_localization.yaml`：建图与已建图定位；`fastdds_local_shm.xml`：本机 DDS 共享内存配置。
- `shoot_vision_ros2/config/camera_calibration.yaml`：相机内参；`models/fruit_cls.onnx`、`templates/52.png` 为离线推理/模板资源。

## Docker 文件职责与实车导入

- `docker/Dockerfile.real`：目标平台 `linux/amd64`；安装 ROS Jazzy 导航、驱动、视觉依赖，优先安装 apt 的 `ros-jazzy-rplidar-ros`（ROS 包名 `rplidar_ros`），若不可用则构建 Slamtec 官方 `sllidar_ros2`；复制 `ros2_ws/src` 并执行非软链全量 `colcon build`，预缓存 RapidOCR 模型。
- `docker/entrypoint.sh`：source ROS Jazzy 与 overlay，并设置 `FASTRTPS_DEFAULT_PROFILES_FILE`。
- `docker/run_real_car.sh`：host 网络/IPC、设备访问、地图和日志挂载；`start` 启动实车导航/视觉并等待比赛输入，`slam` 在线建图并在 Ctrl+C 保存地图，`imu-cal` 执行强制校准，`shoot` 独立测试射击串口；日志按模块存于 `real_logs/`。
- `shoot_bringup/scripts/web_telemetry_bridge.py`：8766 端口提供地图、扫描、路径、TF 位姿 JSON 和优先目标检测图像的 MJPEG 流。`real_car_desktop_ui.py` 是 PyQt5 原生桌面控制台，使用 `--mode race|slam|shoot|imu` 展示比赛、建图、射击或 IMU 校准界面；比赛/建图模式绘制地图、扫描、路径并显示相机流，日志按模块分窗。
- `run_sim.sh`：本地一键仿真，默认无头，传入 `gui` 显示 Gazebo；等待 Nav2 active 后前台等待比赛输入，Ctrl+C 清理启动进程。
- `启动实车控制台.sh`：使用系统 `/usr/bin/python3` 启动默认 race 原生 Qt 界面，也可追加 `slam`、`shoot` 或 `imu`。首次运行 `./install_desktop_shortcut.sh` 会在桌面和应用菜单创建四种模式快捷方式；宿主机依赖为 apt 包 `python3-pyqt5`。各模式按钮通过 PTY 调用现有 `docker/run_real_car.sh`。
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
v4l2-ctl -d /dev/video0 --set-ctrl=exposure_auto=1,exposure_absolute=100
```

确认相机曝光控制按现场设备读回固定后，一键启动实车完整链路。若 `real_maps/field_map.yaml` 存在则自动加载，否则提示并回退包内默认地图：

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
