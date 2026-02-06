# 建图 Score 向量标准报告格式（单场景自主探索）

> 适用范围：`g1_autonomous_explore.launch.py` 一键链路（SLAM + Nav2 + Explore Lite）。
> 本标准用于周度对比，不依赖基准地图，不设置达标阈值，不计算线性总分。

## 1. 评估原则

- 固定单一测试场景（同一环境、同一障碍布局）。
- 任务方式为自主探索（不固定路线，不固定目标序列）。
- 不使用基准真值地图（不计算 IoU/ATE-GT 等指标）。
- 不设置门槛阈值（不做 Pass/Fail）。
- 输出为多维向量，不合成一个线性总分。

## 2. 采集规范

### 2.1 固定项

- `scene_id` 固定。
- 机器人硬件与传感器配置固定。
- 参数版本固定（slam/nav2/explore 参数文件哈希）。
- 每次 run 时长固定，例如 `20 min` 或 `30 min`。

### 2.2 运行项

- 每周运行次数建议 `N >= 5`。
- 每次 run 记录：
  - rosbag 路径
  - 参数快照（文件路径 + 哈希）
  - 软件版本（git commit）

### 2.3 最小话题集

- 地图与增量：`/map`、`/map_updates`
- 位姿链路：`/tf`、`/odom`
- 探索行为：`/explore/frontiers`、`/navigate_to_pose/_action/status`
- 导航输出：`/cmd_vel`、`/plan`
- 诊断日志：`/rosout`、`/g1_tf_diagnostics`、`/g1_system_metrics`

## 3. Score 向量定义（无总分）

### 3.1 地图产出向量 `V_map`

`V_map = [A_known_end, R_unknown_drop, R_map_growth, H_map_change]`

- `A_known_end`：结束时已知栅格面积（m²）
- `R_unknown_drop`：未知栅格下降率（%/min）
- `R_map_growth`：已知面积增长率（m²/min）
- `H_map_change`：地图变化熵（描述更新抖动强度）

### 3.2 探索行为向量 `V_explore`

`V_explore = [N_frontier_detect, R_goal_success, R_goal_abort, T_goal_cycle]`

- `N_frontier_detect`：累计前沿检测数量
- `R_goal_success`：导航目标成功率
- `R_goal_abort`：导航目标中止率
- `T_goal_cycle`：目标闭环平均时长（s）

### 3.3 一致性向量 `V_consistency`

`V_consistency = [J_map_odom_p95, R_tf_timeout, D_odom_drift_proxy, N_replan]`

- `J_map_odom_p95`：`map->odom` 跳变量 95 分位
- `R_tf_timeout`：TF 异常日志频率（次/min）
- `D_odom_drift_proxy`：里程漂移代理量
- `N_replan`：单位时间重规划次数（次/min）

### 3.4 运行健康向量 `V_runtime`

`V_runtime = [CPU_mean, CPU_p95, Mem_p95, R_cmd_stall]`

- `CPU_mean`：CPU 平均占用（%）
- `CPU_p95`：CPU 95 分位（%）
- `Mem_p95`：内存 95 分位（MB）
- `R_cmd_stall`：速度指令近零占比

## 4. 统计方式

由于自主探索路线不可固定，采用分布统计而非单次值：

- run 级：每次输出 4 个向量。
- 周级：每个分量统计 `median / IQR / min / max`。
- 对比级（本周 vs 上周）：输出 `Δmedian`。

## 5. 标准报告模板

```md
# 建图评估报告（向量制）
- 周期：YYYY-MM-DD ~ YYYY-MM-DD
- scene_id：SCENE_XXX
- 模式：自主探索
- 单次时长：T_run = XX min
- 运行次数：N = X
- 版本：
  - g1_slam_algorithm: <commit>
  - g1_nav: <commit>
  - m-explore-ros2: <commit>
- 参数快照：
  - slam: <file + hash>
  - nav2: <file + hash>
  - explore: <file + hash>

## Run级结果
| RunID | Bag | V_map | V_explore | V_consistency | V_runtime | 备注 |
|---|---|---|---|---|---|---|
| R01 | path | [..] | [..] | [..] | [..] |  |
| R02 | path | [..] | [..] | [..] | [..] |  |

## 周级聚合（median / IQR / min / max）
### V_map
| 分量 | median | IQR | min | max |
|---|---:|---:|---:|---:|
| A_known_end |  |  |  |  |
| R_unknown_drop |  |  |  |  |
| R_map_growth |  |  |  |  |
| H_map_change |  |  |  |  |

### V_explore
| 分量 | median | IQR | min | max |
|---|---:|---:|---:|---:|
| N_frontier_detect |  |  |  |  |
| R_goal_success |  |  |  |  |
| R_goal_abort |  |  |  |  |
| T_goal_cycle |  |  |  |  |

### V_consistency
| 分量 | median | IQR | min | max |
|---|---:|---:|---:|---:|
| J_map_odom_p95 |  |  |  |  |
| R_tf_timeout |  |  |  |  |
| D_odom_drift_proxy |  |  |  |  |
| N_replan |  |  |  |  |

### V_runtime
| 分量 | median | IQR | min | max |
|---|---:|---:|---:|---:|
| CPU_mean |  |  |  |  |
| CPU_p95 |  |  |  |  |
| Mem_p95 |  |  |  |  |
| R_cmd_stall |  |  |  |  |

## 向量差分（本周 - 上周）
| 分量 | Δmedian | 变化解释 | 可能原因 | 下周动作 |
|---|---:|---|---|---|
| A_known_end |  |  |  |  |
| R_goal_success |  |  |  |  |
| J_map_odom_p95 |  |  |  |  |
| CPU_p95 |  |  |  |  |
```

## 6. 检查清单

- [ ] 未使用基准地图
- [ ] 未设置达标门槛
- [ ] 未计算线性总分
- [ ] 固定单一场景
- [ ] 使用自主探索模式
- [ ] 输出包含 4 个向量和分量统计
