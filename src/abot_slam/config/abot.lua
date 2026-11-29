include "map_builder.lua"
include "trajectory_builder.lua"

options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,

  map_frame = "map",
  tracking_frame = "base_imu",
  published_frame = "base_footprint",
  odom_frame = "odom",
  provide_odom_frame = true,
  publish_frame_projected_to_2d = true,

  use_odometry = true,
  use_nav_sat = false,
  use_landmarks = false,

  num_laser_scans = 1,
  num_multi_echo_laser_scans = 0,
  num_subdivisions_per_laser_scan = 1,
  num_point_clouds = 0,

  lookup_transform_timeout_sec = 0.2,
  submap_publish_period_sec = 0.3,
  pose_publish_period_sec = 5e-3,
  trajectory_publish_period_sec = 30e-3,

  rangefinder_sampling_ratio = 1.,
  odometry_sampling_ratio = 1.,
  fixed_frame_pose_sampling_ratio = 1.,
  imu_sampling_ratio = 1.,
  landmarks_sampling_ratio = 1.,
}

MAP_BUILDER.use_trajectory_builder_2d = true
MAP_BUILDER.num_background_threads = 4

-- 子图: 增大了图帧数, 提高单子图稳定性
TRAJECTORY_BUILDER_2D.submaps.num_range_data = 60
TRAJECTORY_BUILDER_2D.submaps.grid_options_2d.grid_type = "PROBABILITY_GRID"
TRAJECTORY_BUILDER_2D.submaps.grid_options_2d.resolution = 0.03

-- 激光范围: 适配3.6m小房间 (对角线5.1m, 5m覆盖全室且滤除门外噪声)
TRAJECTORY_BUILDER_2D.min_range = 0.15
TRAJECTORY_BUILDER_2D.max_range = 5.0
TRAJECTORY_BUILDER_2D.missing_data_ray_length = 0.3

TRAJECTORY_BUILDER_2D.use_imu_data = true
TRAJECTORY_BUILDER_2D.use_online_correlative_scan_matching = true

-- 实时CSM: 进一步放宽搜索窗口, 确保打滑时也能匹配上
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.linear_search_window = 0.12
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.angular_search_window = math.rad(10.)
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.translation_delta_cost_weight = 20.
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.rotation_delta_cost_weight = 1.5

-- Ceres前端: 提高权重, 在重复环境中更严格约束帧间匹配, 减少累积漂移
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.occupied_space_weight = 20.
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.translation_weight = 20.
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.rotation_weight = 60.
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.ceres_solver_options.max_num_iterations = 30
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.ceres_solver_options.num_threads = 2

-- 运动滤波器: 收紧密集匹配, 子图数据更多更准
TRAJECTORY_BUILDER_2D.motion_filter.max_time_seconds = 0.1
TRAJECTORY_BUILDER_2D.motion_filter.max_distance_meters = 0.03
TRAJECTORY_BUILDER_2D.motion_filter.max_angle_radians = 0.015

-- 位姿图优化: 降低huber_scale让离群约束(误匹配)被更有效地抑制
POSE_GRAPH.optimization_problem.huber_scale = 5e1           -- 更低, 对离群值更敏感 → 假闭环约束被huber loss拉低 (原1e2)
POSE_GRAPH.optimization_problem.ceres_solver_options.max_num_iterations = 80
POSE_GRAPH.optimization_problem.ceres_solver_options.num_threads = 4
POSE_GRAPH.optimize_every_n_nodes = 10

-- 全局采样率: 减少全局定位尝试次数, 降低重复环境误触发概率
POSE_GRAPH.global_sampling_ratio = 0.1

-- 约束构建器: 针对3.6m重复环境 —— 核心: 提高阈值、限制搜索、降低闭环权重
--   重复特征下宁可少闭环, 也不能产生假阳性闭环把地图扯歪
POSE_GRAPH.constraint_builder.sampling_ratio = 0.3            -- 降低采样密度, 减少重复区域误匹配概率
POSE_GRAPH.constraint_builder.max_constraint_distance = 4.5   -- 收窄到房间对角线以内 (3.6*√2≈5.1, 取4.5更安全)
POSE_GRAPH.constraint_builder.min_score = 0.70                -- 大幅提高: 只有高置信度才建立约束 (原0.50)
POSE_GRAPH.constraint_builder.global_localization_min_score = 0.75  -- 大幅提高全局重定位门槛 (原0.55)
POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher.linear_search_window = 3.0   -- 小房间不需要5m搜索 (原5.0)
POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher.angular_search_window = math.rad(10.)
POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher.branch_and_bound_depth = 7   -- 降低搜索深度, 大幅减少假阳性 (原10)
POSE_GRAPH.constraint_builder.ceres_scan_matcher.occupied_space_weight = 50.   -- 提高 (原30)
POSE_GRAPH.constraint_builder.ceres_scan_matcher.translation_weight = 25.      -- 提高 (原15)
POSE_GRAPH.constraint_builder.ceres_scan_matcher.rotation_weight = 80.         -- 提高 (原60)
POSE_GRAPH.constraint_builder.loop_closure_translation_weight = 1e3       -- 大幅降低, 假闭环不会扯烂地图 (原3e4)
POSE_GRAPH.constraint_builder.loop_closure_rotation_weight = 1.5e3       -- 大幅降低 (原4e5)

return options


