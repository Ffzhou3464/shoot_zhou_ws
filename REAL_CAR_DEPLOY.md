# 实车部署与验收

本文以 `docker/run_real_car.sh` 和当前 ROS 2 launch 参数为准。脚本通过只读热挂载覆盖选定的 launch、YAML 与 Python 节点文件；改这些文件不需要重建镜像。`real_maps/car_env.sh`（若存在）会在启动时加载，可用 `export NAME=value` 保存本机配置。地图和 IMU 标定文件由现场生成，需保留在 `real_maps/`。

## 实车默认参数

以下是启动脚本透传给容器的默认值；`AIM_PIXEL_X/Y` 留空时使用图像中心作为瞄准像素。`TARGET_RATE` 是检测处理目标频率，实际频率以运行测量为准。

| 变量/参数 | 默认值 | 用途 |
|---|---:|---|
| `TAG_SIZE` | `0.05` m | 实车 ArUco 黑色标记边长 |
| `ARUCO_DICT_MODE` | `alvar_5x5` | 实车码字典 |
| `ARUCO_POSE_MODE` | `fixed_distance` | 固定距离估算模式 |
| `FIXED_TARGET_DISTANCE` | `1.50` m | 固定距离值 |
| `ARUCO_MIN_SIDE_PX` | `9.0` px | 最小码边像素阈值 |
| `TARGET_RATE` | `120.0` Hz | 目标检测处理频率参数 |
| `CAMERA_BACKEND` / `CAMERA_FPS` | `opencv_uvc` / `60` | UVC 相机与采集帧率 |
| `CAMERA_SOFT_AE` | `1` | 启用软件自动曝光 |
| `CAMERA_UNDISTORT` | `0` | 默认不去畸变；可按标定需要启用 |
| `AIM_PIXEL_X/Y` | 空 | 瞄准像素覆盖值；空值采用画面中心 |
| `SHOOT_PULSE_MS` | `180` | 发射器脉冲时长 |
| `fast_omni_executor` | `false` | 实车脚本使用 Nav2 导航控制路径 |

这些值可在 `real_maps/car_env.sh` 中覆盖，例如：

```bash
export TAG_SIZE=0.05
export TARGET_RATE=120.0
export CAMERA_SOFT_AE=1
export CAMERA_UNDISTORT=0
export AIM_PIXEL_X=
export AIM_PIXEL_Y=
export SHOOT_PULSE_MS=180
```

## 当前实车视觉链路

- UVC 相机以 640×480、60 Hz 启动；Soft AE 在独立低频线程读取帧亮度并调节曝光/增益，默认目标亮度为 125。目标检测处理频率参数默认为 120 Hz，不能据此替代实测帧率。
- 目标检测对小码使用 2× 放大解码；有上一帧目标时可检测全宽垂直带，按周期执行全图刷新。预览叠加紧凑 ID/HUD 信息，通过图像遥测发布。
- 环形靶模板在实车命中时使用 80×80 纯圆盘区域；模板中心附近会尝试同心椭圆层精修。模板未命中时，使用全帧同心椭圆层作为回退检测。
- 线索识别使用本地 ONNX 模型分类水果；数学题先由 RapidOCR 提取文字并请求豆包文本 API，离线算术解析作为不可用时的回退。需在 `real_maps/car_env.sh` 配置 `DOUBAO_API_KEY` 和 `DOUBAO_MODEL`（或服务要求的 endpoint ID）；只填写本机环境变量，不要把真实密钥提交进仓库。

## 雷达、音频与热挂载

- RPLIDAR S2 优先使用 `/dev/rplidar`；未提供该设备时，脚本按 `/dev/serial/by-id/` 中匹配的设备 ID 自动选择。实车 `laser_yaw` 为 `+176.64°`（launch 参数约 `3.08295` rad）。Nav2 前由 `scan_box_filter` 过滤指定区域的扫描点。
- 音频通过 PulseAudio socket 与 cookie 挂载；宿主机有 `/dev/snd` 时另将该设备映射进容器作为音频访问兜底。
- `docker/run_real_car.sh` 默认将指定源码、launch 与配置以只读方式热挂载到容器。修改后重新运行对应子命令即可加载；视觉、建图与完整实车模式分别使用脚本支持的 `shell`、`slam`、`start` 等入口。

### Git bundle 快进同步示例

在仓库本机创建从车端当前基线到本地 `main` 的 bundle，并复制到车端：

```bash
git bundle create /tmp/shoot_zhou_ws.bundle <车端基线提交>..refs/heads/main
scp /tmp/shoot_zhou_ws.bundle abot@<车端地址>:/tmp/shoot_zhou_ws.bundle
```

车端在仓库目录中只快进合并 bundle：

```bash
cd ~/shoot_zhou_ws_ros2
git fetch /tmp/shoot_zhou_ws.bundle refs/heads/main
git merge --ff-only FETCH_HEAD
```

## 现场检查顺序

1. **开灯视觉检查**：使用比赛照明，启动纯视觉入口；检查 `/camera/image_raw` 与 `/target/detections` 时间戳、曝光/增益日志、靶标 ID 与预览 HUD。核实相机曝光和识别稳定后再进入导航或标定。
2. **建图**：确认雷达设备路径与 `laser_yaw`，运行 `./docker/run_real_car.sh slam` 完成场地覆盖；结束后确认 `real_maps/field_map.yaml` 与配套图像文件生成，再启动定位导航检查地图、扫描和位姿。
3. **1.5 m 瞄准/实弹标定**：把标准靶面放在距镜头 1.50 m 处，记录目标检测的瞄准像素、相机中心与枪口落点偏差；按现场多次落点结果调整 `AIM_PIXEL_X/Y` 或控制外参/提前量。先完成瞄准点核对，再按比赛标定流程记录实弹落点并复测；保存已确认的参数到本机 `car_env.sh`，不要把临时值或密钥提交。

## 常用入口

```bash
./docker/run_real_car.sh shell   # 交互式容器 shell
./docker/run_real_car.sh slam    # 在线建图
./docker/run_real_car.sh start   # 完整实车硬件、Nav2 与视觉流程
./docker/run_real_car.sh shoot   # 射击器驱动测试
./docker/run_real_car.sh imu-cal # IMU 静止校准
```

实车导航默认由 `real_car.launch.py` 启动 Nav2，控制器配置为 MPPI；传入真实地图路径并检查 `/scan`、`/odom`、TF 与 Nav2 状态。设置 `use_slam:=true` 时启动在线建图，不启动 Nav2 规划/控制器。
