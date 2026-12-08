# ROS 2 Jazzy Docker 实车运行

本仓库使用离线镜像 `shoot_zhou_real:jazzy`。首次准备镜像的构建说明见 `docker/Dockerfile.real`；正常源码迭代优先使用下述只读热挂载，无需重建镜像。实车环境变量和现场流程见 [`REAL_CAR_DEPLOY.md`](../REAL_CAR_DEPLOY.md)，已测数据与验证边界见 [`docs/REAL_CAR_AUDIT_AND_FIXES.md`](../docs/REAL_CAR_AUDIT_AND_FIXES.md)。

## 运行入口

```bash
./docker/run_real_car.sh shell   # 进入镜像 shell
./docker/run_real_car.sh slam    # 在线建图
./docker/run_real_car.sh start   # 完整实车流程：硬件、感知、Nav2+MPPI 与比赛控制
./docker/run_real_car.sh shoot   # 射击器测试入口，同时提供相机/视觉与遥测
./docker/run_real_car.sh imu-cal # IMU 静止校准
./docker/aim_shoot_tune.sh       # 专用相机、目标检测与原生 GTK 3 调参窗口
```

完整实车导航默认 `fast_omni_executor:=false`，由 Nav2+MPPI 控制。`slam` 启动在线 `slam_toolbox` 建图，不启动 Nav2 规划/控制。调参快捷方式为 `~/Desktop/Abot瞄准调参.desktop`；`aim_shoot_tuner.py` 的容器节点与宿主机 GTK 窗口分属 `--mode node` 和 `--mode host-ui`。

## 当前实车基线

| 子系统 | 当前默认行为 |
|---|---|
| 雷达 | RPLIDAR S2；脚本优先使用 `/dev/rplidar`，否则按 `/dev/serial/by-id/` 自动解析设备；DenseBoost、10 Hz。车端记录的安装偏航校准参考为 `laser_yaw=+176.64°`；`scan_box_filter` 在 `/scan_raw` 到 `/scan` 之间裁剪车体区域。 |
| 相机 | Orbbec 第一代 Gemini 以 UVC 接入，`opencv_uvc`、640×480 MJPG、60 Hz；默认旋转 180° 并同步翻转 CameraInfo 光心；硬件 sharpness=3、contrast=32（设备支持控件时设置）。Soft AE 目标亮度 110，优先曝光至 70 后调增益，曝光硬上限 140、增益上限 75。 |
| AR 目标 | 实车 tag 边长 0.05 m，`alvar_5x5`；2× 放大解码，局部模板块可接力最多 8 帧（`ARUCO_LK_MAX_MISS`），HUD 使用固定 ID 槽位。仿真仍使用原 `aruco_4x4` 路径。 |
| 环形靶 | 实车使用从 `templates/52.png` 截取的 80×80 纯圆盘；模板中心由同心椭圆层精修，模板未命中时以整帧同心椭圆检测回退。 |
| 线索识别 | 本地 ONNX 识别水果；RapidOCR 提取数学题文字后优先请求豆包文本 API，未配置或请求失败时使用本地算术解析。模型名为 `Doubao-Seed-2.1-lite`。 |
| 音频 | 容器经临时请求/应答 FIFO 将相对 MP3 路径交给宿主机；宿主机校验路径后由 ffmpeg 播放，多个文件单进程 concat。检测到 paplay 时通过 WAV 管道并等待播放完成，否则走 ffmpeg PulseAudio 输出；退出时清理临时 FIFO 与桥接进程。 |

更多实车默认参数（`FIXED_TARGET_DISTANCE=1.35`、`TARGET_RATE=120.0`、准星、脉冲等）以 `REAL_CAR_DEPLOY.md` 表格为准。真实 API 凭据只配置在车端 `real_maps/car_env.sh`；不要写入仓库。示例只使用占位符：

```bash
export DOUBAO_API_KEY='<在车端本地填写>'
export DOUBAO_MODEL='Doubao-Seed-2.1-lite'
```

雷达角度值是现场参考而非当前仓库 launch 参数：URDF `laser_joint` yaw 仍为 0°，`real_car.launch.py` 没有 `laser_yaw` 参数。需现场核实该角度是否已通过实际 TF/设备配置施加，避免只更新文档值。

## `run_real_car.sh` 热挂载

默认 `SHOOT_MOUNT_SRC=1` 时，脚本将下列仓库源文件以 `:ro` 覆盖镜像安装位置；文件不存在时跳过：

- `shoot_bringup/config/`：`nav2_params_real.yaml`、`real_waypoints.yaml`、`slam_toolbox.yaml`、`real_car.rviz`
- `shoot_bringup/launch/real_car.launch.py`、`shoot_bringup/scripts/scan_box_filter.py`
- `abot_model/urdf/abot_model.urdf`
- `abot_driver_ros2/config/driver.yaml`、`hardware_ekf.yaml`
- `abot_driver_ros2/launch/hardware.launch.py`、`rplidar_ros2_template.launch.py`
- `shoot_control_ros2/shoot_control_ros2/competition_node.py`、`shoot_control_ros2/scripts/aim_shoot_tuner.py`（挂载至 `/tmp`，仅供调参入口使用）、`shoot_control_ros2/launch/shoot_control.launch.py`
- `shoot_vision_ros2/scripts/opencv_uvc_camera_node.py`、`target_detector_node.py`、`clue_detection_node.py`
- `shoot_vision_ros2/config/camera_calibration.yaml`

设置 `SHOOT_MOUNT_SRC=0` 可关闭以上覆盖。调参入口还只读挂载 `shoot_vision_ros2/scripts/illumination.py`，并使用 `real_maps/car_env.sh` 作为本地运行配置。普通运行流程不调用 `/tmp/aim_shoot_tuner.py`。C++ 源文件、构建清单和未挂载资源不会因上述 Python/launch/YAML 热挂载而更新。

## 部署与诊断

```bash
docker image inspect shoot_zhou_real:jazzy
./docker/run_real_car.sh shell
v4l2-ctl -d /dev/video0 --list-formats-ext
v4l2-ctl -d /dev/video0 --list-ctrls
```

相机实际可用格式/控件依设备而定；启动时读取控件并仅在存在时应用可选硬件参数。当前默认摄像头为 UVC MJPG；除非用户明确要求，不安装宿主机驱动或修改 udev/系统配置。

在线建图在 Ctrl+C 时保存 `real_maps/field_map.yaml` 与配套图像；IMU 校准写入 `real_maps/imu_calibration.yaml`。这些是现场数据文件，运行前确认其用途；常规代码同步不覆盖它们。容器网络/设备/显示透传细节以及实车检查项见 `REAL_CAR_DEPLOY.md`。
