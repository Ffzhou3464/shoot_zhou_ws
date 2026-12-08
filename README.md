# ROS 2 Jazzy 全向轮射击机器人

本仓库包含 Gazebo Harmonic 射击比赛仿真，以及面向实车的 ROS 2 Jazzy Docker 离线部署与视觉。仓库保留现有 ROS 1 文件；ROS 2 功能集中在 `ros2_ws/`。

## 文档导航

- [实车部署与首跑检查](REAL_CAR_DEPLOY.md)
- [实车最终定型基线与已知边界](docs/REAL_CAR_AUDIT_AND_FIXES.md)
- [项目结构](docs/PROJECT_STRUCTURE.md)
- [ROS 2 Jazzy 仿真说明](docs/SIMULATION_JAZZY.md)
- [Docker 镜像与实车命令行](docker/README_DOCKER.md)
- [通宵仿真报告](docs/reports/OVERNIGHT_REPORT.md)（[对比图](docs/reports/overnight_comparison.png)、[稳定性图](docs/reports/overnight_stability.png)）

## 本地仿真

准备 ROS 2 Jazzy、Gazebo Harmonic，并在仓库根目录构建工作区：

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths ros2_ws/src --build-base ros2_ws/build --install-base ros2_ws/install
source ros2_ws/install/setup.bash
```

无头运行：

```bash
./run_sim.sh
```

打开 Gazebo 图形界面：

```bash
./run_sim.sh gui
```

仿真参数和节点说明见 [仿真文档](docs/SIMULATION_JAZZY.md)。

## 实车命令行部署

实车部署使用 `docker/run_real_car.sh` 热挂载选定的 ROS 2 源码、launch 与 YAML，无需因这些文件改动重建镜像。UVC 相机默认 640×480 MJPG/60 Hz、旋转 180°，sharpness/contrast 为 3/32，Soft AE 目标亮度为 110、曝光上限 140；目标码默认 5 cm `alvar_5x5`，固定相机靶距 1.35 m。实车完整流程默认使用 Nav2+MPPI，`fast_omni_executor:=false`。`docker/aim_shoot_tune.sh` 启动车端 ROS 2 调参节点和宿主机原生 GTK 3 瞄准界面，界面逻辑位于 `aim_shoot_tuner.py`。具体环境变量、雷达/音频接入和现场验收步骤见[实车部署文档](REAL_CAR_DEPLOY.md)；历史实测及已知边界见[实车审计基线](docs/REAL_CAR_AUDIT_AND_FIXES.md)。

首次部署时，将仓库和离线镜像包复制到实车并导入镜像：

```bash
sudo docker load -i shoot_zhou_real_jazzy.tar.gz
docker image inspect shoot_zhou_real:jazzy
```

实车功能通过 `docker/run_real_car.sh` 子命令运行：

```bash
./docker/run_real_car.sh slam      # 在线建图，Ctrl+C 保存地图
./docker/run_real_car.sh start     # 完整实车导航与视觉流程
./docker/run_real_car.sh shoot     # 射击驱动测试
./docker/run_real_car.sh imu-cal   # IMU 静止校准
```

可在 `real_maps/car_env.sh` 用 `export NAME=value` 保存本机参数；该文件和现场地图/IMU 标定不提交到 Git。源码改动后再次运行对应子命令即可通过只读热挂载加载。

## 容器内 RViz2

在有图形会话的实车终端启动 `start` 或 `slam` 时，如果宿主机同时设置了 `DISPLAY` 且存在 `/tmp/.X11-unix`，启动脚本会自动把显示变量和 X11 socket 透传到容器。另开终端后可检查并启动 RViz2：

```bash
docker exec -it shoot_zhou_real_active bash -lc 'command -v rviz2 || echo NO_RVIZ2'
docker exec -it shoot_zhou_real_active bash -lc 'rviz2'
```

若检查输出 `NO_RVIZ2`，当前离线镜像未包含 RViz2 可执行文件；无需在实车宿主机安装桌面 Python 包。地图、IMU 标定和日志保存在仓库的 `real_maps/` 与 `real_logs/` 中。
