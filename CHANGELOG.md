# Changelog

All notable changes to this repository are documented in this file.

## [2026-02-09]

### Changed

- Split runtime and evaluation pipelines:
  - `g1_slam_algorithm/launch/g1_autonomous_explore.launch.py` now starts runtime-only nodes (SLAM + Nav2 + Explore + motion control).
  - Removed rosbag/scoring/system-metrics startup from runtime launch.

- Added dedicated evaluation launch files:
  - `g1_slam_algorithm/launch/g1_score_record.launch.py` for delayed recording of score-critical topics.
  - `g1_slam_algorithm/launch/g1_score_from_bag.launch.py` for offline scoring via bag replay.

- Updated startup staging in runtime launch for stability:
  - SLAM delayed to 5s
  - Nav2 delayed to 12s
  - g1_move delayed to 16s
  - Explore delayed to 22s

### Added

- Parameter A/B engineering workflow doc:
  - `g1_slam_algorithm/docs/parameter_ab_test_workflow.md`

## [2026-02-07]

### Fixed

- Fixed missing static TF for `mid360_link`:
  - `g1_slam_algorithm/g1_slam_algorithm/motion_to_tf.py` now publishes `base -> mid360_link` once via `/tf_static`
  - Prevents `Message Filter dropping message ... reason 'Unknown'` for frame `mid360_link` in slam_toolbox / Nav2 costmaps

### Changed

- `g1_slam_algorithm/launch/g1_autonomous_explore.launch.py` now passes `use_sim_time` to `motion_to_tf`

## [2026-02-06]

### Added

- Added `system_metrics_node`:
  - New file `g1_slam_algorithm/g1_slam_algorithm/system_metrics_node.py`
  - Publishes host runtime metrics to `/g1_system_metrics`
  - Supports `psutil` and fallback collection path

- Added `score_vector_node`:
  - New file `g1_slam_algorithm/g1_slam_algorithm/score_vector_node.py`
  - Online aggregation of mapping/exploration/consistency/runtime metrics
  - Writes `JSON + MD` vector report on shutdown

- Added engineering/usage documentation:
  - `PlanB_在线评分改动与使用说明.md`

### Changed

- Updated launch integration in `g1_slam_algorithm/launch/g1_autonomous_explore.launch.py`:
  - Added launch args:
    - `enable_scoring`
    - `enable_system_metrics`
    - `score_output_dir`
    - `score_scene_id`
    - `score_run_id`
  - Added Stage 1 nodes:
    - `system_metrics_node`
    - `score_vector_node`
  - Added rosbag topics:
    - `/map_updates`
    - `/g1_system_metrics`

- Updated package entry points in `g1_slam_algorithm/setup.py`:
  - `system_metrics_node`
  - `score_vector_node`

- Updated dependencies in `g1_slam_algorithm/package.xml`:
  - `rcl_interfaces`
  - `map_msgs`
  - `visualization_msgs`
  - `diagnostic_msgs`
  - `action_msgs`
  - `tf2_msgs`
  - `python3-psutil` (`exec_depend`)

### Notes

- Scoring output follows vector-only design (no linear weighted total score).
- This change is tailored for fixed-scene autonomous exploration evaluation.
