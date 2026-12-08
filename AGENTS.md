# 项目协作说明

本仓库以 ROS 2 Jazzy 为主，仿真工作区和实车部署代码位于 `ros2_ws/`。先看根目录 `README.md`、`REAL_CAR_DEPLOY.md` 与 `docs/PROJECT_STRUCTURE.md`；实车已验证数据和边界以 `docs/REAL_CAR_AUDIT_AND_FIXES.md` 为准。

## 实车运行入口

- `docker/run_real_car.sh`：命令行运行建图、完整实车导航/视觉、单独射击器、IMU 校准或容器 shell。
- `docker/aim_shoot_tune.sh`：专用调参容器与宿主机 GTK 3 原生瞄准调参窗口；快捷方式为 `~/Desktop/Abot瞄准调参.desktop`。
- 运行时优先使用脚本现有的只读热挂载更新 Python、launch 和 YAML，无需重建镜像。改动 C++、构建产物或未挂载文件时，热挂载不能替代镜像构建。
- `real_maps/car_env.sh`、现场地图和 IMU 标定属于车端数据；除非用户明确指定，不覆盖或重写已有文件。

## 硬件与仿真边界

- 未获明确要求，不启动底盘运动、雷达、Nav2 或发射器；日志、参数和文件检查优先使用只读方式。
- 不修改宿主机 udev、apt、系统服务、PulseAudio 或其他设备配置。不要修改或提交 `real_maps/` 下既有地图和 IMU 标定。
- `simulation_mode=true` / `use_sim_time=true` 路径须保持原行为；实车参数变更不得带入仿真默认值。
- Docker 镜像不自动重建。容器中的旧镜像版本与宿主机热挂载源码要分开描述。

## 配置与凭据

- 真实凭据只放在车端本地环境文件，不写入代码、文档、日志样例或提交。文档示例使用占位符；豆包模型名统一写 `Doubao-Seed-2.1-lite`。
- 修改前确认工作区、分支和用户指定文件范围；保留未跟踪文件，除非用户明确要求检查并清理。
- 文档必须标明历史测量的日期、配置和验证边界，不把一次采样表述为长期保证或当前实测。

## 校验、推送与车端同步

- Python 修改后按影响范围运行 `py -3 -m py_compile`；Shell 修改后运行 `bash -n`；文档提交前运行 `git diff --check`。
- 按用户要求仅暂时使用本机代理推送，不修改持久 Git 配置：

  ```powershell
  git -c http.proxy=http://127.0.0.1:10808 -c https.proxy=http://127.0.0.1:10808 push origin main
  ```

- 车端网络不可直连 GitHub 时，通过临时 Git bundle 和指定 SSH 密钥做快进同步；核对车端原 HEAD、工作区状态、校验结果，并在传输后删除临时 bundle。不要覆盖车端未提交改动。
- 车端脚本经 SSH 标准输入 `bash -s` 执行，避免 Windows PowerShell 多层引号转义；只运行本次授权的命令。
