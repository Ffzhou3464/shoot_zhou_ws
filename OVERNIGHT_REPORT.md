# 通宵仿真优化报告

生成时间：2026-12-03 12:53（北京时间）
分支：`feat/overnight-marathon-opt`
基线：`ffc3e22e`；所有工作均在独立分支，未改 `main`。

## 结论

默认仿真完成 10/10 连续比赛验收。十轮全部 30/30，终点 `body_inside=True`，`collisions=0`，`no_entry_violations=0`。在当前回调参数下最快一轮为 74.310s；这比本次同 VM 基线轮 92.905s 快 18.595s（20.0%）。用户给出的既有基线 86.610s 与本次基线轮不同，报告同时保留两者口径，不混为一次测量。

本次完成 `realistic_sim` seed 42/43/44 各一轮，但三轮均未完整结束：seed 42 在旋转靶瞄准超时（10/30），seed 43/44 在移动靶瞄准超时（19/30、20/30）。恢复默认模式的回归轮完整通过 30/30，终点 `body_inside=True`，碰撞/越线均为 0。真实感压测未达到跨种子稳定目标，图表按实际发射结果绘制。

## 分支与里程碑提交

- 基线：`ffc3e22e`（当前 `main`，仅作为起点引用）。
- 优化序列：

- `9b63f07` perf(nav): finalize 10x-verified high-speed omnidirectional baseline
- `4c16870` fix(control): account for moving target lead at 10 FPS
- `ccc352d` fix(control): catch moving target window at 10 FPS
- `f086b93` perf(control): reduce ring alignment confirmation delay
- `612e44a` fix(control): catch rotating target crossing at 10 FPS
- `69308ac` fix(control): catch rotating target window at 10 FPS
- `f81c6b3` perf(control): improve ring alignment tolerance for 10 FPS camera

- 10/10 验收提交：`9b63f07`（`perf(nav): finalize 10x-verified high-speed omnidirectional baseline`）。
- 阶段 5 图表和报告将另行提交。

## 基线与优化后指标

路线与分段时间来自本分支 round 1（基线）和 round 50（十轮验收中最快轮）；误差均为真实 `SHOT_EVAL`，终点和 clearance 来自 `RESULT finish_zone`。

| 指标 | 基线 round 1 | 优化 round 50 | 变化 (s) | 变化 (%) |
|---|---:|---:|---:|---:|
| 竞赛总仿真时间 | 92.905s | 74.310s | +18.595 | +20.0% |
| 起点→线索 | 5.755 | 6.050 | -0.295 | -5.1% |
| 线索→环靶 | 6.020 | 6.030 | -0.010 | -0.2% |
| 环靶→旋转靶 | 18.500 | 21.175 | -2.675 | -14.5% |
| 旋转靶→移动靶 | 17.445 | 17.385 | +0.060 | +0.3% |
| 终点接近 | 9.360 | 9.555 | -0.195 | -2.1% |
| 用户历史基线参考 | 86.610s（用户提供） | 最快合格轮 74.310s | +12.300 | +14.2% |

| 靶标 | 基线 impact X/Z (cm) | 优化轮 impact X/Z (cm) | 得分 |
|---|---:|---:|---:|
| 环靶 | -0.03 / +0.00 | -0.07 / +0.00 | 10 / 10 |
| 旋转靶 | +0.97 / -0.24 | +1.74 / -0.15 | 10 / 10 |
| 移动靶 | -1.14 / +0.00 | -1.63 / +0.00 | 10 / 10 |

| 终点 / 安全项 | 基线 round 1 | 优化 round 50 | 十轮验收范围 |
|---|---:|---:|---:|
| `body_inside` | True | True | True（10/10） |
| center error | 1.49cm | 1.49cm | 1.49–1.50cm |
| collisions / no-entry | 0 / 0 | 0 / 0 | 0 / 0（10/10） |
| 最小 `min_clearance_cm` | 1.59cm | 1.70cm | 1.61–1.70cm |

## 实验演进与回滚

完整逐轮记录在 `/tmp/overnight_experiments.csv`；总计 57 轮和前期调参记录。早期记录中使用了分离的控制器/导航安装前缀，发现一次过期安装污染后，后续统一以日志中实际运行版本和逐轮输出验收。

- 路线几何批量重构和 0.95m/s 上限未保留：曾出现 pose trim、环靶对齐或目标阶段超时。10 轮失败后按要求逐步将 `vx_max/vy_max` 回调至 0.83，再到 0.79，并将膨胀半径由 0.34m 增至 0.38m；达到当前 10/10。
- 环靶视觉横向容差从 0.015m 调至 0.020m；一次环靶两帧确认提速试验将确认帧数从 3 降至 2。出现环靶无有效对准帧的失败后，静态对准容差从 0.020m 调至 0.025m；round 48 环靶在 0.195s 内完成对准，之后进入十轮连续序列。
- 旋转靶日志出现 `pred_x=0.0396m` 和 `0.0412m` 的窗口边缘情况，记录后扩大确认/开火窗口；第 43 轮仍出现一次反向附近线性速度预测拖尾，实际 `impact_error_x_cm=+6.91`，该轮 20/30、记为失败并未计入连续验收。其余连续验收轮均命中。
- 将移动靶容差单独扩大到 0.030m 曾出现 −4.09cm 实际偏差并丢 10 分；未作为独立成功方案。随后将 `moving_fire_lead` 默认值设为 0.03s，round 36 完整赛验证通过；十轮验收中仍保持默认比赛判定。
- 最终阶段 3 参数只保留上述源代码提交与安全回调配置；命中、入框、碰撞和禁行线判定未改，`mock_clue:=false`。
- 当前十轮中的控制器竞赛总时间均值 79.448s，中位数 79.460s，范围 74.310–86.375s。误差均值：环靶 +0.15cm、旋转靶 +0.05cm、移动靶 +0.26cm；分布范围分别为环靶 -0.07–+0.47cm、旋转靶 -1.76–+2.09cm、移动靶 -2.07–+1.95cm。

## 阶段 3：连续 10 轮明细

| 轮次 | 总仿真时间 | 环靶 X误差(cm) | 旋转 X误差(cm) | 移动 X误差(cm) | 终点误差(cm) | 最小间隙(cm) | 得分 | 碰撞 / 越线 |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 1 | 76.690 | +0.23 | +1.59 | +1.95 | 1.49 | 1.69 | 30/30 | 0 / 0 |
| 2 | 82.035 | +0.10 | -1.32 | +1.20 | 1.49 | 1.70 | 30/30 | 0 / 0 |
| 3 | 74.310 | -0.07 | +1.74 | -1.63 | 1.49 | 1.70 | 30/30 | 0 / 0 |
| 4 | 79.360 | +0.15 | -0.49 | -2.07 | 1.49 | 1.69 | 30/30 | 0 / 0 |
| 5 | 81.735 | +0.10 | +0.76 | -1.70 | 1.49 | 1.68 | 30/30 | 0 / 0 |
| 6 | 79.560 | +0.10 | -0.51 | +0.20 | 1.49 | 1.68 | 30/30 | 0 / 0 |
| 7 | 77.595 | +0.47 | -1.33 | +0.28 | 1.50 | 1.65 | 30/30 | 0 / 0 |
| 8 | 86.375 | +0.31 | -0.28 | +0.85 | 1.49 | 1.63 | 30/30 | 0 / 0 |
| 9 | 75.945 | +0.22 | +2.09 | +1.92 | 1.49 | 1.61 | 30/30 | 0 / 0 |
| 10 | 80.870 | -0.07 | -1.76 | +1.56 | 1.49 | 1.64 | 30/30 | 0 / 0 |

每轮均为默认比赛参数（`mock_clue:=false`），每个 240s 墙钟硬超时内正常结束；比赛后本轮启动的 ROS/Gazebo/bridge 进程通过 Ctrl+C/SIGINT 清理。

## 阶段 4：`realistic_sim` 三种子压测

固定配置：`realistic_sim:=true`、`scan_source:=map`、`render_engine:=ogre`、控制器 `rotating_fire_lead:=0.09 moving_fire_lead:=0.12`。每轮单独启动，墙钟硬限时 240s，结束后对两个 launch 进程组发 Ctrl+C。表中失败轮的“仿真经过时间”由 ROS 仿真时钟的比赛开始到阶段超时差计算；它不是完整比赛总时长。终点列和 `no_entry_violations` 因未触发 `mission_complete` 而无终点评估，记为未报告。

| seed | 墙钟耗时 | 仿真经过时间 | 环靶 impact X/Z (cm) | 旋转靶 impact X/Z (cm) | 移动靶 | 得分 | 终点 / 中心误差 | 碰撞 / 越线 | 结果 |
|---:|---:|---:|---:|---:|---|---:|---|---|---|
| 42 | 106.2s | 83.12s | +0.75 / -0.21 (10) | 未发射 | 未到达 | 10/30 | 未报告 | 0 / 未报告 | 旋转靶 `target_aim` 超时 19.980s |
| 43 | 154.6s | 135.85s | +3.62 / +0.43 (9) | -0.92 / +0.22 (10) | 未发射 | 19/30 | 未报告 | 0 / 未报告 | 移动靶 `target_aim` 超时 19.970s |
| 44 | 146.6s | 130.34s | -0.98 / +0.82 (10) | +2.63 / -0.98 (10) | 未发射 | 20/30 | 未报告 | 0 / 未报告 | 移动靶 `target_aim` 超时 19.960s |

> 三轮已观察到的 `SHOT_EVAL` 碰撞计数均为 0；因比赛提前中止，无法从 `RESULT finish_zone` 核实越线和终点入框。不得将未报告视为 0 或通过。

### `realistic_sim:=false` 基线复验

墙钟 115.4s；控制器比赛时间 92.960s。三靶 impact X/Z：环靶 +0.15/0.00cm、旋转靶 +1.96/-0.13cm、移动靶 -0.50/0.00cm，合计 30/30。终点 `body_inside=True`，中心误差 1.49cm，`collisions=0`、`no_entry_violations=0`，最小间隙 1.68cm；`shoot_sim` 的 finish 事件时间为 101.075s。

### 抗噪调优与回滚

| 试调（每轮只改一个根因） | 实测结果 | 决定 |
|---|---|---|
| AMCL `sigma_hit` 0.08→0.04 | 只得 10/30；环靶到旋转靶时从估计位置 (-0.92, 1.77) 到 (0.25, 1.50) 规划失败 | 回滚，保留 0.08 |
| realistic MPPI `vx_max/vy_max` 0.79→0.68m/s | 两靶 20/30；移动靶预测窗超时 19.965s | 回滚，保留 0.79 |
| 移动靶连续确认帧 2→1，命中窗仍为 ±0.030m | 三发均命中；预测中心 +0.52cm 时发射，但终点 pose trim 仍超时，残差 5.21cm | 未达到终点/安全验收，不保留 |
| 姿态 trim 时限 12→20s（保留上项候选） | 三发均命中；终点残差由 5.21cm 降到 4.31cm，仍大于 4cm 护栏且未产生 finish_zone | 未达到验收，不保留 |

试调结束后以上四个试验值均已回滚；`shoot_sim.py` 命中、入框、碰撞和越线判定未改，truth-odom、map-scan、IMU、执行器扰动及射击散布噪声未降低。保留的刹停终检仍为 `final_error <= 0.04m` 且 `final_yaw_error <= 2°`，环靶视觉横移上限为 0.06m/s，AMCL/MPPI realistic 文件保留已有 `inflation_radius: 0.30` 与 `cost_scaling_factor: 8.0`。

当前证据显示两个主要短板：一是 seed 43/44 的移动靶预测在狭窄窗口内缺少两帧稳定确认，最终等待约 20s 后超时；单帧候选能发射，但尚未通过终点安全验证。二是各任务站真值中心偏差较大，seed43/44 旋转靶任务中心误差分别为 32.79cm/21.66cm；首轮 seed42 虽 30/30，终点真值中心误差仍为 30.69cm、`body_inside=False`、`no_entry_violations=1`。对任一真实感种子都不能宣称零越线稳定通过。

### 实车风险提示

`map_scan.py` 是用静态地图射线投射生成的仿真扫描，不等同于实际雷达数据；这组结果没有验证真实 L2S 扫描、轮速尺度/侧滑、相机遮挡/帧率波动或弹丸延迟散布。实车上场前应先记录真实传感器时间戳和轮速/IMU数据，标定执行延迟与制动距离，再低速逐靶核验预测误差、急停和禁行区域；当前模拟 0.79m/s 上限及 costmap 参数不可直接当作实车值。

## 轨迹与图表

- `overnight_comparison.png`：官方 3.6m 场地、围挡、两块挡板、y=−0.10m 禁行线、起终点和任务点，叠加 round 1 基线与 round 50 最快合格轨迹；右图展示五段导航与总用时。
- `overnight_stability.png`：round 48–57 基线稳定性与 seed 42/43/44 实测部分得分、已发射靶标误差；右侧以缺失靶标留空并标记中止阶段。
- 最佳与末轮轨迹另存于 `/tmp/optimized_traj.csv`；基线轨迹为 `/tmp/baseline_traj.csv`。

## 一键复现

在 VM 的仓库根目录：

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths ros2_ws/src --build-base ros2_ws/build --install-base ros2_ws/install --symlink-install --packages-select shoot_bringup shoot_control_ros2 shoot_vision_ros2
source ros2_ws/install/setup.bash
# 终端 1：默认比赛环境，保留 Fast DDS SHM 与无头 OGRE/map scan
ros2 launch shoot_bringup nav.launch.py headless:=true rviz:=false render_engine:=ogre scan_source:=map use_clue_vision:=true
# 终端 2：比赛控制器；mock clue 保持关闭
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
ros2 launch shoot_control_ros2 shoot_control.launch.py auto_start:=true mock_clue:=false
```

阶段 3 最终配置由提交 `9b63f07` 固定；上述命令在本 VM 使用当前 Jazzy 安装和 `shoot_zhou_ws` 工作空间。
