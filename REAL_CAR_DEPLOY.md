# 实车部署清单

## 仿真与实车节点切换

| 功能 | 仿真入口 | 实车入口 |
|---|---|---|
| 底盘、IMU、里程计 | Gazebo、`truth_odom.py`、仿真 EKF | `abot_driver_ros2` 的真实串口底盘、IMU 与 `hardware_ekf.yaml` |
| 激光与地图定位 | `map_scan.py`、仿真静态 `map -> odom`、仿真 AMCL | 实车 `/scan`、真实建图地图与 AMCL（`tf_broadcast: true`） |
| 相机与视觉 | Gazebo 相机、仿真 CameraInfo、`simulation_mode:=true` | 实机相机（默认普通 USB 相机 V4L2 640×480 YUYV 30fps；Orbbec 可显式切回）、`simulation_mode:=false`、线索服务与目标检测默认 50Hz |
| 靶标与场地 | `shoot_sim.py`、`target_motion.py`、Gazebo 世界 | 实际靶标与比赛场地 |

`real_car.launch.py` 只启动硬件驱动、Nav2 和视觉，不包含 Gazebo、仿真里程计/雷达、靶标仿真或静态 `map -> odom`。

## 上电前五项必检

1. 确认当前用户可访问底盘与发射器串口（默认 `/dev/abot`、`/dev/shoot`），并确认设备节点对应正确。
2. 默认相机为普通 USB 相机 V4L2（`CAMERA_BACKEND=v4l2`、`CAMERA_PIXEL_FORMAT=YUYV`、`CAMERA_FPS=30`、`TARGET_RATE=50.0`）。实车测试确认当前镜像内 `v4l2_camera` 不支持 MJPG 输入；MJPG 会导致图像编码异常且不发布图像。若切回 Orbbec，显式设置 `CAMERA_BACKEND=orbbec`、`ORBBEC_LAUNCH_FILE=gemini2.launch.py`、`CAMERA_FPS=60`。
3. 在 **1.5m、1.9m** 两个距离做实弹两点外参/落点标定，记录相机到枪口偏移及 `rotating_fire_lead`、`moving_fire_lead`。
4. 首跑限制全向巡航速度为 **0.40m/s**、拐角速度为 **0.20m/s**；确认里程计、急停和速度方向后再逐步提高。
5. 用真实场地地图（`real_maps/field_map.yaml`）启动 AMCL（`nav2_params_real.yaml`，`real_car.launch.py` 检测到 `field_map.yaml` 时自动将 `initial_pose` 重置为 `0, 0, 0, 0`），并核对 `map -> odom -> base_footprint` 连通。



## 网络与无显示器部署

- 远程命令行操作统一使用有线网或同一稳定热点入口；先确认 SSH 链路，再启动长时间建图或遥测。
- 无显示器部署可不启动 RViz；遥测桥仅在活跃图像源上编码 JPEG，地图通过 map_version 协商减少重复传输。
- fastdds_local_shm.xml 的 UDP 白名单限制为 loopback，ROS 2 节点间数据应走本机共享内存；不要把此配置用于跨主机 ROS 2 通信。
- 默认摄像头处理频率为 50 Hz（`TARGET_RATE=50.0`）；相机默认使用普通 USB 相机 V4L2（`CAMERA_BACKEND=v4l2`、`CAMERA_PIXEL_FORMAT=YUYV`、`CAMERA_FPS=30`）。实测 640×480 YUYV 约 29.5–29.9 Hz；当前镜像的 `v4l2_camera` 对 MJPG 报不支持并异常退出。切回 Orbbec 时设置 `CAMERA_BACKEND=orbbec`、`ORBBEC_LAUNCH_FILE=gemini2.launch.py`、`CAMERA_FPS=60`。其他参数可设置 `VIDEO_DEVICE`、`TARGET_RATE`、`TAG_SIZE` 后由 `docker/run_real_car.sh` 透传。
- 可选 `CAMERA_APPLY_V4L2=1` 会用 v4l2-ctl 设置 640×480，像素格式跟随 `CAMERA_PIXEL_FORMAT`（默认 YUYV）。曝光自动模式与绝对曝光值需按摄像头实际支持的 controls 显式设置 CAMERA_EXPOSURE_AUTO / CAMERA_EXPOSURE_ABSOLUTE；未设置时保留摄像头当前曝光。启动脚本会先读取 controls，兼容 auto_exposure / exposure_auto 与 exposure_time_absolute / exposure_absolute；设备不支持或设置失败时记录 WARNING 并继续启动视觉栈。

## 命令行运行与容器内 RViz2

在实车仓库根目录使用命令行运行各模式：

```bash
./docker/run_real_car.sh slam      # 在线建图；交互终端中自动启用键盘遥控
./docker/run_real_car.sh start     # 完整实车流程
./docker/run_real_car.sh shoot     # 射击驱动测试
./docker/run_real_car.sh imu-cal   # IMU 静止校准
```

无需重建镜像即可覆盖实车仓库中的 YAML、Launch 和指定 Python 核心文件：脚本默认只读挂载这些源文件到镜像安装路径，源文件缺失时跳过；设置 `SHOOT_MOUNT_SRC=0` 可关闭覆盖。可选的 `real_maps/car_env.sh` 会在脚本启动时自动 source，可用 `export NAME=value` 固定 `SHOOT_PULSE_MS`、`TAG_SIZE`、`SHOOT_CONTROL_ARGS` 等现场参数；修改后重新运行对应子命令即可生效。

只需运行 `./docker/run_real_car.sh slam`：等待 `/slam_toolbox` active 后，若宿主机有 `DISPLAY` 和 `/tmp/.X11-unix`，流程会启动容器内 RViz2；交互终端会以前台启动 `teleop_twist_keyboard`。退出键盘遥控或按 Ctrl+C 会进入统一清理并保存 `field_map.yaml` 与 `field_map.pgm`。若宿主机有图形会话，脚本会自动运行 `xhost +local:docker` 并透传 `DISPLAY` 与 X11 socket。主容器运行后，也可在另一终端检查并运行 RViz2：

```bash
docker exec -it shoot_zhou_real_active bash -lc 'command -v rviz2 || echo NO_RVIZ2'
docker exec -it shoot_zhou_real_active bash -lc 'rviz2'
```

若镜像内没有 `rviz2`，检查命令会输出 `NO_RVIZ2`；X11 透传本身不负责安装 RViz2。

## ArUco 尺度与地图原点参数

- 实车 TAG_SIZE 应按 ArUco 黑色标记外缘实测边长填写，不要把白色画布边缘算入尺寸；默认值为 0.07 m。
- field_origin_offset_x、field_origin_offset_y 单位为米，field_origin_offset_yaw 单位为弧度。默认均为 0.0，直接使用原场地点位；只有实测出地图原点偏移后才设置。
- post_shot_dwell_sec 实车默认 0.45 s；仿真 use_sim_time=true 时控制节点将其置为 0.0。实车精定位默认 2.5 cm / 1.5°，仿真沿用 0.8 cm / 0.5°。

## 首跑核对

1. ros2 launch shoot_bringup real_car.launch.py --show-args 核对相机设备、target_processing_rate、target_tag_size 和 use_slam 参数。
2. 建图使用 use_slam=true：仅启动 slam_toolbox/online_async_launch.py，不启动 Nav2 规划/控制器；导航使用 use_slam=false 并提供地图。
3. 比赛前确认 /camera/image_raw、/target/detections、/scan、/odom 时间戳持续更新；底盘里程计超时 500 ms 会要求零速，控制串口参数仍按原 64 字节协议发送。
4. 运行 docker/run_real_car.sh start 或 slam 结束后检查 real_logs/ 与 real_maps/ 属主可由当前用户读写。SIGTERM 会给建图容器 15 秒保存地图，其他模式 5 秒。
5. 需要固定串口设备名时，先用 udevadm info --query=property --name=/dev/ttyUSB0 读取对应设备的 ID_SERIAL_SHORT，填入 docker/99-shoot-car.rules 模板；加载规则需要管理员权限。

## 两终端启动

先在终端 1 启动硬件、Nav2 和视觉（把地图路径替换为实车地图）：

```bash
cd ~/shoot_zhou_ws_ros2
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
ros2 launch shoot_bringup real_car.launch.py map:=/absolute/path/to/real_map.yaml base_port:=/dev/abot shoot_port:=/dev/shoot
```

Nav2、相机和目标检测就绪后，在终端 2 启动比赛控制：

```bash
cd ~/shoot_zhou_ws_ros2
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
ros2 launch shoot_control_ros2 shoot_control.launch.py use_sim_time:=false auto_start:=true mock_clue:=false fast_omni_executor:=true omni_cruise_speed:=0.40 omni_corner_speed:=0.20 rotating_fire_lead:=0.0 moving_fire_lead:=0.0
```

发射提前量应使用两点实测结果替换，不能直接把默认值当作实车标定值。
