# ROS 2 Jazzy 虚拟机运行

本目录增加了独立的 `ros2_ws` overlay，使用原仓库的 Abot URDF、网格和 ROS 2 赛场地图。原有 ROS 1/Catkin 源码和启动脚本没有迁移或改写。

## 构建

在仓库根目录执行：

```bash
source /opt/ros/jazzy/setup.bash
colcon build \
  --base-paths ros2_ws/src \
  --build-base ros2_ws/build \
  --install-base ros2_ws/install
source ros2_ws/install/setup.bash
```

## 启动仿真

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
ros2 launch shoot_bringup sim.launch.py headless:=true
```

默认 `scan_source:=map render_engine:=ogre` 适用于当前虚拟机。`/static_map_scan` 根据 Gazebo `/sim/ground_truth_odom` 的仿真真值位姿，在赛场静态占据栅格上计算射线并发布 `/scan`。该扫描不包含动态障碍或激光噪声。

为避免 VMware 下麦轮接触求解造成的横向滑动误差，仿真底盘使用 Gazebo Harmonic `VelocityControl` 平面速度控制，ROS `/cmd_vel` 直接桥接给模型；`/wheel_odom` 由 ROS 侧真值里程计整形节点提供并供 EKF 融合。该节点以 Gazebo 首帧出生位姿为 odom 原点，并从后续真值 pose 差计算局部 pose 和机体速度，避免首帧伪速度。这条理想运动学路径保留底盘和赛场碰撞几何，但不验证实体轮胎摩擦、编码器里程计或真实驱动器性能。

相机线索板纹理取自用户提供的比赛识别模型 PDF 第 1 页；`clue_starfruit.png` 与 `clue_mangosteen.png` 分别来自第 6、11 页。`headless:=false` 可打开 Gazebo 图形界面。

## 启动 Nav2

```bash
ros2 launch shoot_bringup nav.launch.py headless:=true rviz:=false
```

需要 RViz 时使用 `rviz:=true`。默认导航模式与仿真模式使用相同的地图射线扫描。Nav2 footprint 按仿真 SDF 中的底盘和车轮外形设置。

## 主要话题

- `/cmd_vel`：底盘速度命令
- `/odom`、`/tf`：仿真里程计和坐标变换
- `/scan`：地图射线仿真，或可选的 Gazebo GPU 雷达
- `/camera/image_raw`、`/camera/camera_info`：640×480 仿真相机，5 Hz
- `/shoot`、`/shoot_sim/request_count`：仿真射击请求及计数

仿真射击节点只记录请求，不打开串口，也不模拟命中结果。原仓库的实体设备启动脚本仍属于 ROS 1 硬件路径。
