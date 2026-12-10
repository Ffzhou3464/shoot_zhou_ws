# ROS 2 Jazzy 全向轮射击机器人

本仓库提供面向实车射击比赛的 ROS 2 Jazzy 软件、离线 Docker 部署、视觉识别与导航控制；ROS 2 代码集中在 `ros2_ws/`。

## 文档导航

- [实车部署与首跑检查](REAL_CAR_DEPLOY.md)
- [项目结构](docs/PROJECT_STRUCTURE.md)
- [Docker 镜像与实车命令行](docker/README_DOCKER.md)

## 实车命令行部署

实车部署使用 `docker/run_real_car.sh` 热挂载选定的 ROS 2 源码、launch 与 YAML，无需因这些文件改动重建镜像。UVC 相机默认 640×480 MJPG/60 Hz、旋转 180°，sharpness/contrast 为 3/32，Soft AE 目标亮度为 110、曝光上限 140；目标码默认 5 cm `alvar_5x5`，固定相机靶距 1.35 m。实车完整流程默认使用 Nav2+MPPI，`fast_omni_executor:=false`。`docker/aim_shoot_tune.sh` 启动车端 ROS 2 调参节点和宿主机原生 GTK 3 瞄准界面，界面逻辑位于 `aim_shoot_tuner.py`；`docker/waypoint_tune.sh` 启动地图点位标定流程，`waypoint_tuner.py` 提供容器 ROS 2 节点和宿主机 GTK 3 地图界面。运行 `docker/install_desktop_shortcuts.sh` 可在车端桌面生成点位标定快捷方式。实车开关见 `docker/shoot_config.yaml`，也可复制到车端桌面 `~/Desktop/shoot_config.yaml`，控制 `enable_rviz`、`enable_rviz_camera`、`camera_debug_fps`、`camera_soft_ae`、`camera_rotate_180`、`doubao_disable_thinking`。具体环境变量、雷达/音频接入和现场验收步骤见[实车部署文档](REAL_CAR_DEPLOY.md)。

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

可在 `real_maps/car_env.sh` 用 `export NAME=value` 保存本机参数；该文件和现场地图/IMU 标定不提交到 Git。开关配置优先级为命令行显式环境变量 > `SHOOT_CONFIG_YAML` > 桌面配置 > 仓内模板 > `real_maps/car_env.sh`。源码改动后再次运行对应子命令即可通过只读热挂载加载。

## 容器内 RViz2

正式比赛默认 `enable_rviz: 0`、`enable_rviz_camera: 0`，减少双核工控机上的 RViz2 负载。调试时在 `shoot_config.yaml` 设 `enable_rviz_camera: 1`，会自动联动启动 RViz2 并发布 320×240、10 Hz 的 `/camera/debug_preview`；这不影响底层 640×480、60 Hz 检测，帧率可用 `camera_debug_fps` 调整。`nav` 模式支持 `enable_rviz: 1` 打开 RViz2。图形显示还要求可用的 `DISPLAY` 和 X11 透传。

在运行中的容器内可检查 RViz2：

```bash
docker exec -it shoot_zhou_real_active bash -lc 'command -v rviz2 || echo NO_RVIZ2'
docker exec -it shoot_zhou_real_active bash -lc 'rviz2'
```

若检查输出 `NO_RVIZ2`，当前离线镜像未包含 RViz2 可执行文件。地图、IMU 标定和日志保存在仓库的 `real_maps/` 与 `real_logs/` 中。
