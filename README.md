# ROS 2 Jazzy 全向轮射击机器人

本仓库包含 Gazebo Harmonic 射击比赛仿真，以及面向实车的 ROS 2 Jazzy Docker 离线部署、视觉和桌面控制台。仓库保留现有 ROS 1 文件；ROS 2 功能集中在 `ros2_ws/`。

## 文档导航

- [实车部署与首跑检查](REAL_CAR_DEPLOY.md)
- [项目结构](docs/PROJECT_STRUCTURE.md)
- [ROS 2 Jazzy 仿真说明](docs/SIMULATION_JAZZY.md)
- [Docker 镜像与实车控制台](docker/README_DOCKER.md)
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

## Windows 远程直控

Windows 桌面控制台可通过 OpenSSH 直接管理 Ubuntu 实车主机，适用于 Ubuntu 18.04 Melodic 等旧系统。ROS 2 Jazzy 在 Docker 镜像内运行；实车主机需要可用的 `sshd`、Docker、仓库脚本和设备权限，不需要 Python 3、PyQt5 或 `v4l-utils`。Windows 本机安装 Python 3.9+ 后运行安装脚本，由本机虚拟环境提供 PyQt6（或 PyQt5 回退）与 NumPy：

```powershell
.\install_windows_shortcuts.ps1 -Remote abot@192.168.137.50
```

默认远端仓库目录为 `~/shoot_zhou_ws_ros2`。若仓库放在其他位置，可传 `-RemoteDir '/实际/仓库/路径'`；SSH 端口和私钥可分别通过 `-SshPort`、`-SshKey` 指定。先将 Windows 公钥加入实车用户的 `~/.ssh/authorized_keys`，并确认 `ssh -o BatchMode=yes abot@192.168.137.50 hostname` 可免交互连接。安装脚本会写入本地忽略文件 `remote_car.json` 并在 Windows 桌面创建全程、建图、射击和 IMU 校准四个快捷方式。

遥测和相机视频通过 SSH 隧道转发到 Windows 本机回环地址；热点 IP 变更时编辑仓库内的 `remote_car.json` 即可。远程视觉设置保存到实车仓库的 `real_maps/vision_settings.json`。详细说明见 [实车部署清单](REAL_CAR_DEPLOY.md)。

## 实车离线部署快速上手

1. 将仓库和单独交付的 `shoot_zhou_real_jazzy.tar.gz` 复制到机器人；在仓库根目录导入镜像并确认标签：

   ```bash
   sudo docker load -i shoot_zhou_real_jazzy.tar.gz
   docker image inspect shoot_zhou_real:jazzy
   ```

2. 让电脑和机器人连接同一热点。先通过 SSH 确认机器人可达，再用 VNC 客户端连接同一机器人 IP 的桌面会话：

   ```bash
   ssh <机器人用户名>@<机器人IP>
   ```

3. 在机器人桌面安装 PyQt5 并创建快捷方式，随后打开射击测试控制台：

   ```bash
   sudo apt-get install -y python3-pyqt5 python3-numpy
   ./install_desktop_shortcut.sh
   ./启动实车控制台.sh shoot
   ```

   工作台为单窗四页签（一键跑全程 / 一键建图 / IMU 校准 / 射击测试），兼容 Ubuntu 18.04 系统 Python 3.6 + PyQt5，仍支持通过 `./启动实车控制台.sh race`、`slam`、`imu`、`shoot` 直接进入对应页签。建图页内置全向遥控与 50 Hz PID/斜坡 CSV 录制；射击页视觉配置保存在 `real_maps/vision_settings.json`，供其他带相机模式复用。

4. 地图准备好后运行完整实车链路；需要在线建图时先执行 SLAM 模式：

   ```bash
   ./docker/run_real_car.sh slam
   ./docker/run_real_car.sh start
   ```

设备节点、热点/VNC、相机曝光、地图和首跑步骤见 [实车部署清单](REAL_CAR_DEPLOY.md) 与 [Docker 说明](docker/README_DOCKER.md)。`real_maps/` 会在克隆时创建；现场地图、IMU 标定和视觉配置保留在本机，不纳入 Git。
