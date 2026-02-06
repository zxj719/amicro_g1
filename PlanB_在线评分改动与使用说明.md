# Plan B 在线评分改动与使用说明

## 1. 目标

在 `g1_autonomous_explore.launch.py` 的自主探索链路中，增加一套**在线采集 + 结束时落盘**的评分向量机制，用于周度对比，不依赖基准地图，不设置阈值门槛，不做线性总分。

## 2. 本次修改点

### 2.1 新增节点

- `g1_slam_algorithm/g1_slam_algorithm/system_metrics_node.py`
  - 发布 `/g1_system_metrics`（`diagnostic_msgs/DiagnosticArray`）。
  - 指标：`cpu_percent`、`mem_used_mb`、`mem_available_mb`。
  - 优先使用 `psutil`，不可用时回退到 `os.getloadavg` + `/proc/meminfo`。

- `g1_slam_algorithm/g1_slam_algorithm/score_vector_node.py`
  - 在线订阅以下关键话题并累计统计：
    - `/map`、`/map_updates`
    - `/explore/frontiers`
    - `/navigate_to_pose/_action/status`
    - `/tf`、`/odom`、`/plan`
    - `/cmd_vel`
    - `/rosout`
    - `/g1_tf_diagnostics`
    - `/g1_system_metrics`
  - 在节点退出时自动输出：
    - `vector_run_<run_id>.json`
    - `vector_run_<run_id>.md`

### 2.2 修改入口与依赖

- `g1_slam_algorithm/setup.py`
  - 新增 console entry points：
    - `system_metrics_node = g1_slam_algorithm.system_metrics_node:main`
    - `score_vector_node = g1_slam_algorithm.score_vector_node:main`

- `g1_slam_algorithm/package.xml`
  - 新增依赖：
    - `rcl_interfaces`
    - `map_msgs`
    - `visualization_msgs`
    - `diagnostic_msgs`
    - `action_msgs`
    - `tf2_msgs`
    - `python3-psutil`（`exec_depend`）

### 2.3 修改主启动文件

- `g1_slam_algorithm/launch/g1_autonomous_explore.launch.py`
  - 新增 launch 参数：
    - `enable_scoring`（默认 `true`）
    - `enable_system_metrics`（默认 `true`）
    - `score_output_dir`（默认 `~/g1_scores`）
    - `score_scene_id`（默认 `SCENE_001`）
    - `score_run_id`（默认空，空则自动用时间戳）
  - 在 Stage 1 接入：
    - `system_metrics_node`
    - `score_vector_node`
  - rosbag 录制新增：
    - `/map_updates`
    - `/g1_system_metrics`

## 3. 指标向量定义

输出 4 个向量，不合成为单一总分：

- `V_map = [A_known_end, R_unknown_drop, R_map_growth, H_map_change]`
- `V_explore = [N_frontier_detect, R_goal_success, R_goal_abort, T_goal_cycle]`
- `V_consistency = [J_map_odom_p95, R_tf_timeout, D_odom_drift_proxy, N_replan]`
- `V_runtime = [CPU_mean, CPU_p95, Mem_p95, R_cmd_stall]`

说明：向量定义与周报模板对应 `建图Score_向量标准报告格式.md`。

## 4. 使用方法

### 4.1 构建

```bash
colcon build --packages-select g1_slam_algorithm
source install/setup.bash
```

### 4.2 启动（默认开启评分）

```bash
ros2 launch g1_slam_algorithm g1_autonomous_explore.launch.py
```

### 4.3 启动（显式指定场景与输出路径）

```bash
ros2 launch g1_slam_algorithm g1_autonomous_explore.launch.py \
  enable_scoring:=true \
  enable_system_metrics:=true \
  score_scene_id:=SCENE_001 \
  score_output_dir:=/home/$USER/g1_scores \
  score_run_id:=W06_RUN_01
```

### 4.4 结束与报告生成

- 正常结束（`Ctrl+C`）后，`score_vector_node` 会在退出流程里写出结果。
- 默认输出目录：`~/g1_scores`
- 文件示例：
  - `~/g1_scores/vector_run_20260206_143000.json`
  - `~/g1_scores/vector_run_20260206_143000.md`

## 5. 报告最小检查项

- `scene_id`、`run_id` 是否正确。
- `duration_sec` 是否覆盖完整探索时段。
- 4 个向量是否均有值（允许个别分量为 `nan`，但应可解释）。
- `counters` 中 `goal_terminal_count`、`plan_message_count`、`tf_error_events` 是否与日志现象一致。

## 6. 现阶段约束

- `R_cmd_stall` 来自 `/cmd_vel` 近零占比，是停滞代理量，不等于真实“卡死”判定。
- `D_odom_drift_proxy` 是无真值条件下的一致性代理量，不是绝对定位误差。
- 若异常退出（例如进程被强杀），可能无法触发最终落盘。
