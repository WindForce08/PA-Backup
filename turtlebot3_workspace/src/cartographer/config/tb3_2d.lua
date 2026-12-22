-- tb3_2d.lua : TurtleBot3 Waffle Pi 2D Cartographer SLAM 설정
--
-- 프레임·토픽은 src/bringup 기준
--   odom -> base_footprint : bringup base_driver (publish_tf: true)
--   base_scan              : 라이다 프레임 (urdf)
--   /scan /odom /imu       : 입력 토픽
--
-- 참고: Cartographer 에는 "파티클 개수"와 "코스트맵" 옵션이 없습니다.
--   - 파티클 필터를 쓰지 않음 (gmapping·AMCL 과 다름). 대신 스캔 매칭 + 포즈 그래프 최적화.
--     파티클 개수와 가장 비슷한 역할 = 스캔 매칭 탐색 창 크기·루프 클로저 표본 비율 (아래 [3]·[5]).
--   - 코스트맵은 Nav2 쪽 설정. Cartographer 는 점유 격자 지도(/map)만 냄.
--     지도 해상도와 /map 발행 주기는 cartographer_occupancy_grid_node 인자
--     (-resolution, -publish_period_sec) 로 launch 에서 정함 (아래 [6] 메모).
--   알 수 없는 키를 넣으면 노드가 시작할 때 멈추므로, 여기에는 실제 있는 키만 씀.

include "map_builder.lua"
include "trajectory_builder.lua"

-- ===========================================================================
-- [1] 프레임 · 입력 센서
-- ===========================================================================
options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,

  map_frame = "map",
  tracking_frame = "base_footprint",   -- IMU 를 쓰면 "imu_link" 로
  published_frame = "odom",            -- bringup 이 odom->base_footprint 를 이미 냄
  odom_frame = "odom",
  provide_odom_frame = false,          -- odom 프레임을 Cartographer 가 만들지 않음
  publish_frame_projected_to_2d = true,
  use_pose_extrapolator = true,

  use_odometry = true,                 -- /odom 사용
  use_nav_sat = false,
  use_landmarks = false,

  num_laser_scans = 1,                 -- /scan 1개
  num_multi_echo_laser_scans = 0,
  num_subdivisions_per_laser_scan = 1,
  num_point_clouds = 0,

  lookup_transform_timeout_sec = 0.2,

  -- =========================================================================
  -- [2] 발행 주기 (초)
  -- =========================================================================
  submap_publish_period_sec = 0.3,     -- /submap_list
  pose_publish_period_sec = 5e-3,      -- map->odom TF (200 Hz)
  trajectory_publish_period_sec = 30e-3,

  -- 센서 표본 비율 (1.0 = 전부 씀)
  rangefinder_sampling_ratio = 1.,
  odometry_sampling_ratio = 1.,
  fixed_frame_pose_sampling_ratio = 1.,
  imu_sampling_ratio = 1.,
  landmarks_sampling_ratio = 1.,
}

MAP_BUILDER.use_trajectory_builder_2d = true
MAP_BUILDER.num_background_threads = 4   -- 최적화 스레드 수 (Pi 에서 돌리면 2)

-- ===========================================================================
-- [3] 로컬 SLAM (프런트엔드) : 스캔 → 서브맵
-- ===========================================================================
local TB2D = TRAJECTORY_BUILDER_2D

-- 라이다 범위 (LDS-01/02 : 0.12 ~ 3.5 m)
TB2D.min_range = 0.12
TB2D.max_range = 3.5
TB2D.missing_data_ray_length = 3.     -- 반사 없는 빔을 빈 공간으로 칠할 길이
TB2D.use_imu_data = false             -- true 면 tracking_frame = "imu_link"
TB2D.num_accumulated_range_data = 1   -- 스캔 몇 개를 모아 한 번 매칭할지
TB2D.voxel_filter_size = 0.025

-- 실시간 상관 스캔 매칭 : 오도메트리가 나쁠 때 켬 (CPU 더 씀)
-- 탐색 창이 넓을수록 후보 자세가 많아짐 (파티클 개수와 비슷한 손잡이)
TB2D.use_online_correlative_scan_matching = true
TB2D.real_time_correlative_scan_matcher.linear_search_window = 0.1        -- m
TB2D.real_time_correlative_scan_matcher.angular_search_window = math.rad(20.)

-- Ceres 스캔 매처 가중치
TB2D.ceres_scan_matcher.occupied_space_weight = 1.
TB2D.ceres_scan_matcher.translation_weight = 10.
TB2D.ceres_scan_matcher.rotation_weight = 40.

-- 모션 필터 : 이만큼 움직이지 않으면 스캔을 버림 (주기 조절)
TB2D.motion_filter.max_time_seconds = 5.
TB2D.motion_filter.max_distance_meters = 0.1
TB2D.motion_filter.max_angle_radians = math.rad(0.2)

-- ===========================================================================
-- [4] 서브맵 크기 · 해상도
-- ===========================================================================
TB2D.submaps.num_range_data = 45                         -- 서브맵 하나에 넣을 스캔 수
TB2D.submaps.grid_options_2d.resolution = 0.05           -- m/칸 (내부 서브맵 격자)

-- ===========================================================================
-- [5] 글로벌 SLAM (백엔드) : 루프 클로저 · 포즈 그래프
-- ===========================================================================
local PG = MAP_BUILDER.pose_graph   -- = POSE_GRAPH

PG.optimize_every_n_nodes = 30      -- 노드 몇 개마다 최적화 (0 이면 끔 = 로컬만)
PG.constraint_builder.sampling_ratio = 0.3          -- 루프 클로저 후보 표본 비율
PG.constraint_builder.max_constraint_distance = 15. -- m
PG.constraint_builder.min_score = 0.65              -- 루프 클로저 받아들일 최소 점수
PG.constraint_builder.global_localization_min_score = 0.7
PG.constraint_builder.fast_correlative_scan_matcher.linear_search_window = 7.
PG.constraint_builder.fast_correlative_scan_matcher.angular_search_window = math.rad(30.)

-- ===========================================================================
-- [6] 결과 지도 (/map) — launch 에서 정할 값 메모
-- ===========================================================================
-- cartographer_occupancy_grid_node 인자
--   -resolution 0.05          : /map 한 칸 크기 (m)
--   -publish_period_sec 1.0   : /map 발행 주기 (초)

return options
