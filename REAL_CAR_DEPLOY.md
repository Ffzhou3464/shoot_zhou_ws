# 实车部署清单

## 仿真与实车节点切换

| 功能 | 仿真入口 | 实车入口 |
|---|---|---|
| 底盘、IMU、里程计 | Gazebo、`truth_odom.py`、仿真 EKF | `abot_driver_ros2` 的真实串口底盘、IMU 与 `hardware_ekf.yaml` |
| 激光与地图定位 | `map_scan.py`、仿真静态 `map -> odom`、仿真 AMCL | 实车 `/scan`、真实建图地图与 AMCL（`tf_broadcast: true`） |
| 相机与视觉 | Gazebo 相机、仿真 CameraInfo、`simulation_mode:=true` | 实机相机 CameraInfo、`simulation_mode:=false`、线索服务与目标检测 50Hz |
| 靶标与场地 | `shoot_sim.py`、`target_motion.py`、Gazebo 世界 | 实际靶标与比赛场地 |

`real_car.launch.py` 只启动硬件驱动、Nav2 和视觉，不包含 Gazebo、仿真里程计/雷达、靶标仿真或静态 `map -> odom`。

## 上电前五项必检

1. 确认当前用户可访问底盘与发射器串口（默认 `/dev/abot`、`/dev/shoot`），并确认设备节点对应正确。
2. 相机输出设为 **640×480 MJPEG**；锁定曝光、增益和白平衡，避免识别期间自动变化。
3. 在 **1.5m、1.9m** 两个距离做实弹两点外参/落点标定，记录相机到枪口偏移及 `rotating_fire_lead`、`moving_fire_lead`。
4. 首跑限制全向巡航速度为 **0.40m/s**、拐角速度为 **0.20m/s**；确认里程计、急停和速度方向后再逐步提高。
5. 用真实场地地图启动 AMCL；完成建图后将定位参数切换至工程中的 `slam_toolbox_localization.yaml`，并核对 `map -> odom -> base_footprint` 连通。

## 两终端启动

先在终端 1 启动硬件、Nav2 和视觉（把地图路径替换为实车地图）：

```bash
cd ~/shoot_zhou_ws
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
ros2 launch shoot_bringup real_car.launch.py map:=/absolute/path/to/real_map.yaml base_port:=/dev/abot shoot_port:=/dev/shoot
```

Nav2、相机和目标检测就绪后，在终端 2 启动比赛控制：

```bash
cd ~/shoot_zhou_ws
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
ros2 launch shoot_control_ros2 shoot_control.launch.py use_sim_time:=false auto_start:=true mock_clue:=false fast_omni_executor:=true omni_cruise_speed:=0.40 omni_corner_speed:=0.20 rotating_fire_lead:=0.0 moving_fire_lead:=0.0
```

发射提前量应使用两点实测结果替换，不能直接把默认值当作实车标定值。
