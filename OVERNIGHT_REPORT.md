# 通宵仿真优化报告

生成时间：2026-12-03 08:49（北京时间）
分支：`feat/overnight-marathon-opt`  
基线：`ffc3e22e`；所有工作均在独立分支，未改 `main`。

## 结论

默认仿真完成 10/10 连续比赛验收。十轮全部 30/30，终点 `body_inside=True`，`collisions=0`，`no_entry_violations=0`。在当前回调参数下最快一轮为 74.310s；这比本次同 VM 基线轮 92.905s 快 18.595s（20.0%）。用户给出的既有基线 86.610s 与本次基线轮不同，报告同时保留两者口径，不混为一次测量。

阶段 4 的启动条件要求在 08:30 前尚未进入阶段 5；实际 08:32 完成 10 轮前半段，故没有启动 `realistic_sim` 五种子压测。报告和图中不填造该部分结果。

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

## 阶段 4：`realistic_sim` 种子压测

**未执行**：08:30 时间门槛时优先完成 10 轮连续验收，未能在阶段 4 前留出完整测试时间。种子 42–46 没有成绩；`nav2_params_realistic.yaml`、扰动噪声和火控 lead 未基于随机种子做过本轮实测调优。当前图表对应位置明确标注为未运行。

实车迁移建议（待台架/场地验证）：先保持仿真与实车配置隔离；逐项标定轮速/侧滑、相机实际帧间隔、弹丸延迟与发射散布，再从低速验证单靶开火窗口和急停距离，随后逐步提高限速。当前模拟的 0.79m/s 上限及 0.38m costmap 膨胀不应直接视为实车参数。

## 轨迹与图表

- `overnight_comparison.png`：官方 3.6m 场地、围挡、两块挡板、y=−0.10m 禁行线、起终点和任务点，叠加 round 1 基线与 round 50 最快合格轨迹；右图展示五段导航与总用时。
- `overnight_stability.png`：round 48–57 总用时及三靶 X 误差；右侧如实说明阶段 4 未运行。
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
