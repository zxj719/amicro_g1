# G1 参数 A/B 对比实验流程（工程版）

## 1. 目标

在不破坏主运行链路稳定性的前提下，对 `slam_toolbox`、`Nav2`、`explore_lite` 参数做可复现实验，并能判定“变好/变坏”。

核心原则：
- 运行链路与评估链路解耦。
- 单变量实验（一次只改一组参数）。
- 三层判定：行为端优先 -> 现场话题检查 -> rosbag 离线复盘。


## 2. 启动链路拆分

1) 运行链路（不带录包和评分）  
`ros2 launch g1_slam_algorithm g1_autonomous_explore.launch.py`

2) 评分录包链路（延后启动）  
`ros2 launch g1_slam_algorithm g1_score_record.launch.py start_after_sec:=20.0`

说明：该录包 launch 默认会启动 `system_metrics_node`，确保 `/g1_system_metrics` 可用于离线评分。

3) 离线评分链路（回放 bag）  
`ros2 launch g1_slam_algorithm g1_score_from_bag.launch.py bag_path:=<bag目录>`


## 3. 实验设计（必须遵守）

1. 固定场景：同一场地、同一起点、同一任务时长（建议 10-15 分钟）。
2. 固定环境：尽量减少人流/障碍变化。
3. 单变量：每次只改一个参数组（SLAM 或 Nav2 或 Explore）。
4. 每组至少 3 次重复，取中位数。
5. 每次实验记录 `run_id`，并保留参数快照（yaml 备份）。


## 4. 三层判定方法

### 层 A：行为端（优先）

先看机器人最终行为，不先看曲线：
- 是否出现人工接管/急停。
- 是否持续探索（不是原地抖动/原地打转）。
- 目标执行成功率是否下降（`/navigate_to_pose/_action/status`）。
- 同时长下，已知区域是否明显变小。

判定建议：
- 出现安全风险、频繁卡死、明显退化 -> 直接判坏（无需进入下一层）。
- 行为持平或更好 -> 进入层 B 做现场验证。

### 层 B：现场 ROS2 话题检查

当行为层不能明确区分时，现场看关键健康指标：
- `ros2 topic hz /scan`：是否稳定（不应长时间掉频）。
- `ros2 topic hz /map` 与 `/map_updates`：是否持续更新。
- `ros2 topic hz /tf`：是否连续。
- `ros2 run tf2_ros tf2_echo odom base`：TF 是否持续可查。
- `ros2 topic echo /navigate_to_pose/_action/status --once`：状态是否正常推进。

典型坏信号：
- `/map_updates` 长时间停更。
- `tf lookup/timeout` 显著增多。
- 行为树频繁恢复但前进效果差。

若仍无法下结论 -> 进入层 C。

### 层 C：rosbag 离线复盘（最终兜底）

流程：
1. 用 `g1_score_record.launch.py` 采集关键话题。
2. 用 `g1_score_from_bag.launch.py` 回放并生成 `vector_run_*.json`。
3. 对比基线 run 与候选 run 的指标向量。

重点对比（建议）：
- `V_map`: `A_known_end`, `R_unknown_drop`, `R_map_growth`
- `V_explore`: `R_goal_success`, `R_goal_abort`, `T_goal_cycle`
- `V_consistency`: `J_map_odom_p95`, `R_tf_timeout`
- `V_runtime`: `CPU_mean`, `CPU_p95`, `R_cmd_stall`

最终判定规则（建议）：
- 安全/稳定性项任何一项显著变差 -> 判坏。
- 稳定性不变且地图/探索效率有提升 -> 判好。
- 改善不明显且方差大 -> 判持平，继续加重复次数。


## 5. 建议记录模板

每次实验至少记录：
- `experiment_id`
- 参数改动点（文件+键+旧值/新值）
- 场景与时长
- 行为层结论（好/坏/不确定）
- 现场话题结论（好/坏/不确定）
- 离线向量对比结论（好/坏/不确定）
- 最终结论（保留/回退）


## 6. 回退策略

满足任一条件立即回退参数：
- 触发人工急停或有安全风险。
- 地图更新中断或 TF 错误显著增加。
- 三次重复里两次以上出现明显退化。
