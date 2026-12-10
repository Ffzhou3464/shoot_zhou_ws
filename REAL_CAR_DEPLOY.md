# 实车部署与调参

实车使用 `docker/run_real_car.sh` 在 `shoot_zhou_real:jazzy` 中运行 ROS 2。选定的 Python、launch 和 YAML 文件以只读热挂载覆盖；源码更新后重启对应入口即可加载，不需重建镜像。仓库根目录的 `real_maps/car_env.sh` 在启动时加载，用于保存本机环境参数；现场地图和 IMU 标定文件保留在 `real_maps/`。

## 实车默认参数

| 参数 | 默认值 | 说明 |
|---|---:|---|
| `TAG_SIZE` | `0.05` m | 实车 ArUco 黑色标记边长 |
| `ARUCO_DICT_MODE` | `alvar_5x5` | 实车码字典 |
| `ARUCO_POSE_MODE` | `fixed_distance` | 固定距离估算 |
| `FIXED_TARGET_DISTANCE` | `1.35` m | 相机到目标距离；按车体中心到相机约 0.15 m 偏置设置 |
| `ARUCO_MIN_SIDE_PX` | `9.0` px | 最小码边像素阈值 |
| `ARUCO_LK_MAX_MISS` | `8` 帧 | 实车局部模板块接力的最大连续漏检数 |
| `TARGET_RATE` | `120.0` Hz | 检测处理频率参数；实际话题频率以测量为准 |
| `CAMERA_BACKEND` / `CAMERA_FPS` | `opencv_uvc` / `60` | UVC 相机后端和采集帧率 |
| `CAMERA_ROTATE_180` | `1` | 图像旋转 180°，CameraInfo 光心同步翻转 |
| 相机锐度 / 对比度 | `3` / `32` | 仅在 V4L2 控件存在时应用 |
| Soft AE | 开启 | 目标亮度 `110`，曝光硬上限 `140`；优先曝光至 `70` 后调增益 |
| `CAMERA_UNDISTORT` | `0` | 默认不去畸变 |
| `AIM_PIXEL_X/Y` | 空 | 留空时采用相机光心 |
| `SHOOT_PULSE_MS` | `180` ms | 发射器脉冲时长 |
| `fast_omni_executor` | `false` | 实车使用 Nav2+MPPI 控制路径 |
| `shoot_config.yaml` | `docker/shoot_config.yaml` | 六项实车开关模板，可复制到 `~/Desktop/shoot_config.yaml` |
| `enable_rviz` / `enable_rviz_camera` | `0` / `0` | 默认关闭 RViz2 与摄像头预览 |
| `camera_debug_fps` | `10` Hz | 摄像头调试预览帧率，仅在预览开启时生效 |
| `camera_soft_ae` / `camera_rotate_180` | `1` / `1` | 开启 Soft AE 与 180° 旋正 |
| `doubao_disable_thinking` | `1` | 默认关闭豆包深度思考 |
| `navigation_timeout_sec` / `vision_timeout_sec` | `45.0` / `12.0` s | `shoot_control.launch.py` 默认值，可由启动参数覆盖 |

开关配置优先级为命令行显式环境变量 > `SHOOT_CONFIG_YAML` 指定文件 > `~/Desktop/shoot_config.yaml`（或 `~/桌面/shoot_config.yaml`）> 仓内 `docker/shoot_config.yaml` > `real_maps/car_env.sh`。六项开关为 `enable_rviz`、`enable_rviz_camera`、`camera_debug_fps`、`camera_soft_ae`、`camera_rotate_180`、`doubao_disable_thinking`。`real_maps/car_env.sh` 还可保存其他本机环境变量，例如：

```bash
export FIXED_TARGET_DISTANCE=1.35
export CAMERA_ROTATE_180=1
export CAMERA_SOFT_AE=1
export CAMERA_UNDISTORT=0
export AIM_PIXEL_X=
export AIM_PIXEL_Y=
export SHOOT_PULSE_MS=180
```

## 视觉链路

- UVC 输出 640×480、MJPG、60 Hz。默认旋正 180° 并翻转 CameraInfo 光心；硬件锐度/对比度默认 3/32。Soft AE 以亮度 110 为目标，曝光上限 140，增益上限 75。
- Soft AE 启动时读取 V4L2 控件并自动选择可用别名，兼容旧版 `exposure_auto` / `exposure_absolute` 和 Ubuntu 24.04 常见的 `auto_exposure` / `exposure_time_absolute`。
- 实车 Alvar 5×5 检测先做 2× 放大解码；真实检出角点会生成局部灰度模板块，短暂漏检时在小范围内匹配接力。`ARUCO_LK_MAX_MISS=8` 在 60 Hz 下约覆盖 133 ms；匹配分数阈值为 0.72。环靶站（`target_id == 0`）跳过 60 Hz ArUco 放大检测以降低 CPU 占用；画面 HUD 使用 ID 固定槽位显示检出与缺失状态。
- 环形靶实车模板为 80×80 纯圆盘；模板命中后用同心椭圆层精修圆心，模板未命中时使用全帧同心椭圆检测回退。
- 线索识别采用双线程执行器和图像/服务独立回调组；取帧前最多等待 `0.25 s` 获取请求后的新鲜帧，超时后警告并使用最新缓存帧。水果 ONNX 线程限制为 `intra=2, inter=1`；数学题由 RapidOCR 识字后优先请求豆包文本 API，未配置或请求失败时使用本地算术解析。豆包默认超时 `4.0 s`、重试 `1` 次，识别服务总 deadline `8.5 s`；控制端最多请求 `2` 次，每次响应等待 `10.0 s`。模型名统一为 `Doubao-Seed-2.1-lite`。车端按需配置 `DOUBAO_API_KEY='<本地填写>'` 与 `DOUBAO_MODEL='Doubao-Seed-2.1-lite'`（也可按接口配置 `DOUBAO_ENDPOINT_ID`）；真实凭据不写入仓库。

## 原生桌面瞄准调参

车端桌面快捷方式 `~/Desktop/Abot瞄准调参.desktop` 运行 `docker/aim_shoot_tune.sh`。该脚本使用热挂载启动专用相机、检测和调参容器，并弹出 GTK 3 原生窗口；`aim_shoot_tuner.py --mode node` 在容器中接 ROS 2 话题与参数服务，`--mode host-ui` 在宿主机显示预览和控制项。预览使用 JPEG 92，最多发送 30 Hz 并丢弃缓冲中的旧帧；相机与目标检测话题保持自身发布频率。界面支持准星、距离、提前量、脉冲等参数调整，并可保存到 `car_env.sh`。

## 雷达与音频

- RPLIDAR S2 优先使用 `/dev/rplidar`；未提供时按 `/dev/serial/by-id/` 选择设备。车端记录的安装偏航校准参考为 `laser_yaw=+176.64°`（约 `3.08295` rad）；Nav2 前由 `scan_box_filter` 过滤指定扫描区域。当前 URDF `laser_joint` yaw 为 0°，launch 未声明 `laser_yaw` 参数；实际 TF 是否应用了该校准值需现场核对。
- `run_real_car.sh` 在宿主机建立临时 `/tmp/shoot_audio_*` 请求/应答 FIFO，并挂载到容器。容器将音频文件相对路径写入请求 FIFO；宿主机校验路径后由 ffmpeg 播放，多个文件以单进程 concat 连播。宿主机有 `paplay` 时通过 WAV 管道播放并等待完整 drain；否则使用 ffmpeg PulseAudio 输出。脚本退出时清理 FIFO 和桥接进程。

## 部署与现场流程

```bash
./docker/run_real_car.sh shell   # 容器 shell
./docker/run_real_car.sh slam    # 在线建图
./docker/run_real_car.sh start   # 完整实车导航与视觉
./docker/run_real_car.sh shoot   # 射击器驱动入口
./docker/run_real_car.sh imu-cal # IMU 静止校准
./docker/aim_shoot_tune.sh       # 桌面瞄准调参入口
```

视觉标定时，以车体中心距靶面 1.50 m 为例，扣除约 0.15 m 的相机前置量后，将相机到靶面的固定距离设为 1.35 m；按画面准星与实测落点调整 `AIM_PIXEL_X/Y` 等参数。建图时确认雷达路径和角度，结束后核对 `real_maps/field_map.yaml` 与图像文件。

实车比赛采用逐靶降级策略：线索站位置误差或对齐失败只告警并继续识图/默认兜底；打靶站的非致命导航、对准或视觉失败会停止当前动作、跳过该靶并继续后续站点与终点；终点精对准失败时仍会停止并尝试停稳，随后播报 `end.mp3` 并发布完成标志。

## Git bundle 车端快进同步

```bash
git bundle create shoot_zhou_ws.bundle <车端基线>..refs/heads/main
scp -i <SSH私钥> shoot_zhou_ws.bundle abot@<车端地址>:/tmp/shoot_zhou_ws.bundle
```

```bash
cd ~/shoot_zhou_ws_ros2
git fetch /tmp/shoot_zhou_ws.bundle main
git merge --ff-only FETCH_HEAD
```
