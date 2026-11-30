# shoot_zhou_ws 项目协作说明

## 项目概况

这是面向 abot 全向移动机器人竞赛的 ROS 1 Catkin 工作空间。源码包位于 `src/`，根目录包含比赛启动和运维脚本。

## 目录与功能包

- `abot_base/`：底盘驱动与 bringup、IMU、机器人模型、雷达滤波；底盘射击串口设备使用 `/dev/shoot`。
- `rplidar_ros/`：RPLIDAR 驱动。
- `robot_slam/`：比赛主控、导航 launch、地图和本地 MP3 播报资源。
- `abot_slam/`：通用建图与导航配置。
- `abot_vlm/`：视觉大模型线索识别，包含火山方舟相关脚本。
- `track_tag/`：AR 标签定位及相机标定。
- `abot_find/`：基于 find_object_2d 的环形靶识别。
- `abot_object_detect/`：通用视觉检测工具。
- `robot_voice/`：讯飞语音识别及语音节点。
- `TTS_audio/`：火山 TTS 服务包；比赛主控当前设置 `tts_fallback=false`，以本地 MP3 播报为主。

## 启动与台架测试

- 比赛主入口：在小车 ROS 环境中运行 `./4-2026_shoot.sh`。该脚本启动 `robot_slam/clue_shoot_2026.launch`，再包含 `mult_goal_shoot_20206.launch` 并运行 `shoot_clue_mode.py`。
- 射击台架测试：按需要运行 `python shoot_fire_test.py`；该脚本用于单独检查射击控制流程。
- 同步到小车后需在 `~/shoot_zhou_ws` 下执行一次 `catkin_make`，再运行比赛入口。

## 运行环境约束

- ROS 1 常规节点使用 Python 2；保留其现有 `#!/usr/bin/env python2` shebang 和 Python 2 依赖。
- `abot_vlm` 的视觉大模型脚本独立使用小车 Anaconda Python 3（`/home/abot/anaconda3/bin/python3`）。不要统一或改写这些脚本的 shebang、解释器版本和依赖。
- 不要改动 `src/abot_vlm/scripts/API_KEY.py`、`API_KEY_DOUBAO.py` 与 `src/TTS_audio/scripts/TTS.py` 中的鉴权配置；修改相关功能前避免输出密钥值。
- 不要擅自改动赛场点位坐标、瞄准/提前量参数、相机标定、地图图像/模板图和业务逻辑。本地备份提交仅保存在本机。

## 后续事项

- 若赛场、相机或机械结构变化，再按实测情况重新标定与调参；修改前保留现有标定和参数证据。
- 上车后运行 `rospack find robot_localization` 确认已安装（未安装则 `sudo apt install ros-$ROS_DISTRO-robot-localization`），编译 `catkin_make` 后静止放置运行一次 `rosservice call /imu/calibrate_imu` 完成 60 秒实测标定。
- 未来若接入私有远程仓库，先检查提交内容并对鉴权配置、日志和本地路径做脱敏审查；未经明确要求不配置 remote、不推送。
