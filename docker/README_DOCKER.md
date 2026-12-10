# ROS 2 Jazzy Docker 实车运行

本仓库使用离线镜像 `shoot_zhou_real:jazzy`。首次准备镜像的构建说明见 `docker/Dockerfile.real`；正常源码迭代优先使用下述只读热挂载，无需重建镜像。实车环境变量和现场流程见 [`REAL_CAR_DEPLOY.md`](../REAL_CAR_DEPLOY.md)。

## 运行入口

```bash
./docker/run_real_car.sh shell   # 进入镜像 shell
./docker/run_real_car.sh slam    # 在线建图
./docker/run_real_car.sh start   # 完整实车流程：硬件、感知、Nav2+MPPI 与比赛控制
./docker/run_real_car.sh nav     # 单独运行实车导航栈
./docker/run_real_car.sh control # 单独运行比赛控制节点
./docker/run_real_car.sh auto-waypoints # 根据已保存地图生成实车点位
./docker/run_real_car.sh shoot   # 单独测试射击驱动
./docker/run_real_car.sh imu-cal # IMU 静止校准
./docker/run_real_car.sh imu-monitor # 只运行 IMU 状态监视
./docker/aim_shoot_tune.sh       # 专用相机、目标检测与原生 GTK 3 调参窗口
./docker/waypoint_tune.sh        # 地图点位标定与键盘遥控窗口
./docker/install_desktop_shortcuts.sh # 安装车端点位标定桌面快捷方式
```

完整实车导航默认 `fast_omni_executor:=false`，由 Nav2+MPPI 控制。`slam` 启动在线 `slam_toolbox` 建图，不启动 Nav2 规划/控制。瞄准调参快捷方式为 `~/Desktop/Abot瞄准调参.desktop`；`aim_shoot_tuner.py` 的容器节点与宿主机 GTK 窗口分属 `--mode node` 和 `--mode host-ui`。点位标定入口 `waypoint_tune.sh` 启动容器内 ROS 2 节点，`waypoint_tuner.py --mode host-ui` 在车端宿主机绘制地图并提供键盘点位编辑；`install_desktop_shortcuts.sh` 自动选择 `~/Desktop` 或 `~/桌面` 安装 `Abot点位标定.desktop`，不会改动瞄准快捷方式或 `shoot_config.yaml`。

`docker/shoot_config.yaml` 是实车运行功能开关模板，也可复制到车端桌面 `~/Desktop/shoot_config.yaml`。正式比赛默认 `enable_rviz: 0`、`enable_rviz_camera: 0`，节省双核 CPU；开关优先级为命令行显式环境变量 > `SHOOT_CONFIG_YAML` > 桌面配置 > 仓内模板 > `real_maps/car_env.sh`。

## 当前实车基线

| 子系统 | 当前默认行为 |
|---|---|
| 雷达 | RPLIDAR S2；脚本优先使用 `/dev/rplidar`，否则按 `/dev/serial/by-id/` 自动解析设备；DenseBoost、10 Hz。车端记录的安装偏航校准参考为 `laser_yaw=+176.64°`；`scan_box_filter` 在 `/scan_raw` 到 `/scan` 之间裁剪车体区域。 |
| 相机 | Orbbec 第一代 Gemini 以 UVC 接入，`opencv_uvc`、640×480 MJPG、60 Hz；默认旋转 180° 并同步翻转 CameraInfo 光心；硬件 sharpness=3、contrast=32（设备支持控件时设置）。Soft AE 目标亮度 110，优先曝光至 70 后调增益，曝光硬上限 140、增益上限 75。 |
| AR 目标 | tag 边长 0.05 m，`alvar_5x5`；2× 放大解码，局部模板块可接力最多 8 帧（`ARUCO_LK_MAX_MISS`），HUD 使用固定 ID 槽位。 |
| 环形靶 | 实车使用从 `templates/52.png` 截取的 80×80 纯圆盘；模板中心由同心椭圆层精修，模板未命中时以整帧同心椭圆检测回退。`target_id == 0` 时跳过 60 Hz ArUco 放大检测。 |
| 线索识别 | 双线程执行器和图像/服务独立回调组；服务请求后最多等待 `0.25 s` 获取车辆停稳后的新鲜帧。水果 ONNX 线程为 `intra=2, inter=1`；RapidOCR 提取数学题后优先请求豆包，默认超时 `4.0 s`、重试 `1` 次，服务总 deadline `8.5 s`，控制端最多重试 `2` 次、单次等待 `10.0 s`。模型名为 `Doubao-Seed-2.1-lite`。 |
| 音频 | 容器经临时请求/应答 FIFO 将相对 MP3 路径交给宿主机；宿主机校验路径后由 ffmpeg 播放，多个文件单进程 concat。检测到 paplay 时通过 WAV 管道并等待播放完成，否则走 ffmpeg PulseAudio 输出；退出时清理临时 FIFO 与桥接进程。 |

更多实车默认参数（`FIXED_TARGET_DISTANCE=1.35`、`TARGET_RATE=120.0`、准星、脉冲等）以 `REAL_CAR_DEPLOY.md` 表格为准。真实 API 凭据只配置在车端 `real_maps/car_env.sh`；不要写入仓库。示例只使用占位符：

```bash
export DOUBAO_API_KEY='<在车端本地填写>'
export DOUBAO_MODEL='Doubao-Seed-2.1-lite'
```

雷达角度值是现场参考而非当前仓库 launch 参数：URDF `laser_joint` yaw 仍为 0°，`real_car.launch.py` 没有 `laser_yaw` 参数。需现场核实该角度是否已通过实际 TF/设备配置施加，避免只更新文档值。

## `run_real_car.sh` 热挂载

默认 `SHOOT_MOUNT_SRC=1` 时，脚本将下列仓库源文件以 `:ro` 覆盖镜像安装位置；文件不存在时跳过：

- `shoot_bringup/config/`：`nav2_params_real.yaml`、`real_waypoints.yaml`、`slam_toolbox.yaml`、`real_car.rviz`、`fastdds_local_shm.xml`
- `shoot_bringup/launch/real_car.launch.py`、`shoot_bringup/scripts/scan_box_filter.py`、`field_overlay_publisher.py`
- `abot_model/urdf/abot_model.urdf`
- `abot_driver_ros2/config/driver.yaml`、`hardware_ekf.yaml`
- `abot_driver_ros2/launch/hardware.launch.py`、`rplidar_ros2_template.launch.py`
- `shoot_control_ros2/shoot_control_ros2/competition_node.py`、`shoot_control_ros2/scripts/aim_shoot_tuner.py`（挂载至 `/tmp`，仅供调参入口使用）、`shoot_control_ros2/launch/shoot_control.launch.py`
- `shoot_vision_ros2/launch/vision.launch.py`
- `shoot_vision_ros2/scripts/opencv_uvc_camera_node.py`、`target_detector_node.py`、`clue_detection_node.py`、`illumination.py`
- `shoot_vision_ros2/config/camera_calibration.yaml`

以上为 `run_real_car.sh` 的 22 条只读热挂载映射。`illumination.py` 属于普通视觉热挂载，不是调参入口专属文件；`aim_shoot_tuner.py` 挂载至 `/tmp/aim_shoot_tuner.py`，仅由调参入口使用。设置 `SHOOT_MOUNT_SRC=0` 可关闭这些源码覆盖。C++ 源文件、构建清单和未挂载资源不会因上述 Python/launch/YAML 热挂载而更新。

## 部署与诊断

```bash
docker image inspect shoot_zhou_real:jazzy
./docker/run_real_car.sh shell
v4l2-ctl -d /dev/video0 --list-formats-ext
v4l2-ctl -d /dev/video0 --list-ctrls
```

相机实际可用格式/控件依设备而定；启动时读取控件并仅在存在时应用可选硬件参数。当前默认摄像头为 UVC MJPG；除非用户明确要求，不安装宿主机驱动或修改 udev/系统配置。

在线建图在 Ctrl+C 时保存 `real_maps/field_map.yaml` 与配套图像；IMU 校准写入 `real_maps/imu_calibration.yaml`。这些是现场数据文件，运行前确认其用途；常规代码同步不覆盖它们。容器网络/设备/显示透传细节以及实车检查项见 `REAL_CAR_DEPLOY.md`。
