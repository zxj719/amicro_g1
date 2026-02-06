# G1 SLAM + Nav2 + Explore 工程报告（底层逻辑版）

## 1. 报告范围

本文基于以下实际调用顺序进行工程解析：

1. `g1_slam_algorithm/launch/g1_slam_toolbox.launch.py`
2. `g1_nav/launch/2d_g1_nav2_bringup.launch.py`
3. `m-explore-ros2/explore/launch/explore.launch.py`

重点覆盖：
- 启动编排逻辑（谁先启动、依赖谁）
- 端到端数据流（Topic / TF / Action）
- 核心算法底层机制（SLAM、Nav2、前沿探索）
- 现有实现中的关键工程风险点

---

## 2. 系统总览

该系统是一个典型的“建图-导航-自主探索”闭环：

- `g1_slam_toolbox` 阶段建立底座能力：传感器数据、`/odom`、TF树、`/scan`、`slam_toolbox`建图。
- `g1_nav` 阶段启动 Nav2 导航栈和运动执行接口。
- `explore_lite` 阶段在地图上做 frontier（未知边界）搜索，并通过 `navigate_to_pose` action 持续下发探索目标。

闭环路径：

`机器人运动状态 -> /odom + TF -> SLAM建图 -> Nav2可通行规划 -> Explore选新目标 -> Nav2下发速度 -> 机器人继续运动`

---

## 3. 启动链路与职责拆分

## 3.1 第一阶段：`g1_slam_toolbox.launch.py`

### 3.1.1 实际启动组件

该 launch 文件当前会启动以下模块：

- `domain_bridge`（跨域桥接）
- `g1_slam_algorithm/motion_to_tf`（自研里程计与TF发布）
- `slam_toolbox/async_slam_toolbox_node`
- `g1_sim/launch/g1_urdf2tf.launch.py`
- `g1_lidar_processing/launch/cloud_to_scan.launch.py`
- `livox_ros_driver2/launch_ROS2/rviz_MID360_launch.py`
- `rviz2`
- `g1_slam_algorithm/trajectory_visualizer`

对应代码位置：
- `g1_slam_algorithm/launch/g1_slam_toolbox.launch.py`

### 3.1.2 第一阶段关键输入输出

- 输入：
  - `odommodestate`（`unitree_go/msg/SportModeState`）
  - Livox 点云（来自 `livox_ros_driver2`）
- 输出：
  - `/odom`（`motion_to_tf` 生成）
  - `/tf`（`odom -> base` 动态TF）
  - `/scan`（点云转激光）
  - `/map`、`/map_updates`（`slam_toolbox`）

### 3.1.3 关键实现细节

- `use_sim_time` 虽被声明为 LaunchArgument，但在 launch 内被硬编码为 `False`，导致传参无效。
  - 见：`g1_slam_algorithm/launch/g1_slam_toolbox.launch.py:18` 与 `g1_slam_algorithm/launch/g1_slam_toolbox.launch.py:25`

---

## 3.2 第二阶段：`2d_g1_nav2_bringup.launch.py`

### 3.2.1 实际启动组件

该 launch 里真正加入 `LaunchDescription` 的只有：

- `nav2_bringup/launch/navigation_launch.py`
- `g1_cmd/g1_move`

对应代码：
- `g1_nav/launch/2d_g1_nav2_bringup.launch.py:144`
- `g1_nav/launch/2d_g1_nav2_bringup.launch.py:146`

注意：
- 文件中虽然定义了 `slam_launch`、`rviz_node`、`livox`、`cloud2scan` 等，但当前都未实际加入返回列表（被注释或未引用）。

### 3.2.2 第二阶段关键输入输出

- 输入：`/map`、`/scan`、`/tf`、`/odom`
- 输出：`/cmd_vel`（供底盘控制）
- 执行：`g1_move` 负责把导航速度指令转化为机器人运动控制

---

## 3.3 第三阶段：`explore.launch.py`

### 3.3.1 实际启动组件

- `explore_lite/explore`（节点名 `explore_node`）

对应代码：
- `m-explore-ros2/explore/launch/explore.launch.py`

### 3.3.2 参数入口

默认参数文件：
- `m-explore-ros2/explore/config/params.yaml`

关键配置：
- `costmap_topic: /map`
- `costmap_updates_topic: /map_updates`
- `planner_frequency: 0.15`
- `progress_timeout: 30.0`
- `potential_scale: 3.0`
- `gain_scale: 1.0`
- `min_frontier_size: 0.75`
- `return_to_init: true`

---

## 4. 底层算法逻辑

## 4.1 自研里程计与TF：`motion_to_tf.py`

源码：
- `g1_slam_algorithm/g1_slam_algorithm/motion_to_tf.py`

### 4.1.1 输入源

- 订阅 `odommodestate`（`SportModeState`）
- 从消息读取：
  - `position[0:3]`
  - `imu_state.quaternion`
  - `velocity[0:3]`
  - `imu_state.gyroscope[0:3]`

### 4.1.2 坐标归一化逻辑（核心）

节点将“机器人上电初始状态”视作新坐标原点（B系），把原始状态（A系）转换到B系：

- 初始帧记录：
  - `p_A0 = initial_position_A`
  - `R_A0 = initial_orientation_A`
- 目标初始定义：
  - `p_B0 = [0,0,0]`
  - `R_B0 = I`
- 旋转补偿：
  - `R_offset = R_B0 * R_A0^{-1}`
- 当前位姿变换：
  - `p_B = R_offset * (p_A - p_A0) + radar_to_base_offset`
  - `R_B = R_offset * R_A`

其中：
- `radar_to_base_offset = [0, 0, -0.47618]`

### 4.1.3 发布行为

- 发布 `nav_msgs/Odometry` 到 `/odom`
  - `frame_id = odom`
  - `child_frame_id = base`
- 发布动态TF：`odom -> base`
- 发布诊断：
  - `/g1_tf_diagnostics`
  - `/g1_debug_info`

定时器频率：20 Hz。

### 4.1.4 工程注意点

- 代码里构造了 `base -> mid360_link` 静态变换，但实际发送被注释，默认不会发布。
- 节点启动初期在第一帧有效状态到来前，`/odom`和TF可能处于默认值状态。

---

## 4.2 建图内核：`slam_toolbox`（异步模式）

参数文件：
- `g1_slam_algorithm/config/mapper_params_online_async.yaml`

### 4.2.1 配置要点

- `mode: mapping`
- `odom_frame: odom`
- `map_frame: map`
- `base_frame: base`
- `scan_topic: /scan`
- `transform_publish_period: 0.02`（约50 Hz）
- `map_update_interval: 4.0`
- `resolution: 0.05`
- `minimum_travel_distance: 0.3`
- `minimum_travel_heading: 0.3`
- `do_loop_closing: true`
- 后端求解器：Ceres

### 4.2.2 底层流程

1. 接收 `/scan`，结合 `odom->base` 作为初值进行 scan matching。
2. 当位移或转角超过阈值（0.3m / 0.3rad）时插入关键帧节点。
3. 对相邻帧建立约束；在设定半径内做回环候选搜索。
4. 回环满足响应阈值后写入图约束，交给 Ceres 做位姿图优化。
5. 用优化后的轨迹栅格化生成 `/map`，并发布 `map->odom` TF。

### 4.2.3 本项目中的意义

- `motion_to_tf` 负责短时运动一致性（`odom`系）。
- `slam_toolbox` 负责全局一致性（`map`系，回环后全局漂移收敛）。

---

## 4.3 导航内核：Nav2（`navigation_launch.py` + `nav2_params_2d.yaml`）

参数文件：
- `g1_nav/config/nav2_params_2d.yaml`

## 4.3.1 行为树与任务编排

`bt_navigator` 使用 `navigate_w_replanning_and_recovery.xml`，典型流程为：

- 计算全局路径
- 跟踪局部路径
- 失败后执行恢复行为（清图、旋转、后退、等待）

## 4.3.2 全局规划（Planner）

- 当前插件：`nav2_navfn_planner/NavfnPlanner`
- 作用：在 `global_costmap` 上计算从当前位置到目标点的全局路径。
- 关键配置：`allow_unknown: true`，可在未完全建图区域规划。

## 4.3.3 局部控制（Controller）

- 当前控制器：`dwb_core::DWBLocalPlanner`
- 通过速度采样 + 多评价器打分选择局部最优速度。
- 主要采样参数：
  - `vx_samples: 15`
  - `vtheta_samples: 20`
  - `sim_time: 1.2`
- 主要评分器：
  - `PathAlign`、`GoalAlign`
  - `PathDist`、`GoalDist`
  - `BaseObstacle`
  - `RotateToGoal`

## 4.3.4 代价地图（Costmap）

- `local_costmap`
  - `global_frame: odom`
  - `rolling_window: true`
  - 尺寸 3m x 3m
  - 层：`static + obstacle + inflation`
- `global_costmap`
  - `global_frame: map`
  - `track_unknown_space: true`
  - 层：`static + obstacle + inflation`
- 障碍物观测源：`/scan`

## 4.3.5 速度与恢复

- `velocity_smoother` 对 `/cmd_vel` 做加减速约束和滤波。
- `behavior_server` 执行恢复动作（spin / backup / wait 等）。
- `g1_move` 把导航速度命令落到底盘执行。

---

## 4.4 自主探索内核：`explore_lite`

源码：
- `m-explore-ros2/explore/src/explore.cpp`
- `m-explore-ros2/explore/src/frontier_search.cpp`
- `m-explore-ros2/explore/src/costmap_client.cpp`

### 4.4.1 数据入口

`Costmap2DClient` 直接订阅：
- `/map`（全量 OccupancyGrid）
- `/map_updates`（增量更新）

并维护内部 `Costmap2D`。

### 4.4.2 frontier 搜索（底层）

frontier 定义：
- “未知栅格（NO_INFORMATION）且 4 邻域至少有一个自由栅格（FREE_SPACE）”。

搜索流程：

1. 取机器人当前位置，先映射到地图坐标。
2. 从离机器人最近的自由栅格开始 BFS 扩展。
3. 遇到新 frontier cell 时，做 8 邻域聚类，形成 Frontier 对象。
4. 过滤掉过小 frontier：
   - `frontier.size * resolution >= min_frontier_size`
5. 计算代价并排序。

代价函数（源码）

`cost = potential_scale * min_distance * resolution - gain_scale * size * resolution`

含义：
- 距离越近越优（潜力项）
- frontier 越大越优（收益项）

### 4.4.3 任务执行状态机

`Explore::makePlan()` 核心逻辑：

1. 搜索 frontiers，若为空则停止探索。
2. 跳过黑名单 frontier。
3. 选择第一候选 frontier 的 `centroid` 作为目标点。
4. 若目标长期无进展（> `progress_timeout`），加入黑名单并重规划。
5. 通过 Nav2 `navigate_to_pose` action 发送目标。
6. 在 action result callback 中继续循环。

黑名单机制：
- ABORTED 目标直接拉黑。
- “同一目标 + 长时间距离无下降”也会拉黑。

附加机制：
- 订阅 `explore/resume`（Bool）控制暂停/恢复。
- `return_to_init=true` 时，探索结束后自动回初始位姿。

---

## 5. 端到端话题与TF链路

## 5.1 主数据链

1. `livox_ros_driver2` 输出点云。
2. `cloud_to_scan` 转换为 `/scan`。
3. `motion_to_tf` 输出 `/odom` + `odom->base`。
4. `slam_toolbox` 消费 `/scan` 与 TF，输出 `/map` + `map->odom`。
5. Nav2 消费 `/map`、`/scan`、TF，输出 `/cmd_vel`。
6. `g1_move` 执行运动，机器人状态再次反馈到 `odommodestate`。

## 5.2 探索控制链

1. `explore_lite` 从 `/map` 抽取 frontier。
2. 向 `navigate_to_pose` action 发送目标。
3. Nav2 规划并跟踪路径。
4. 结果回调触发下一轮 frontier 选择。

---

## 6. 当前配置下的重要工程风险

## 6.1 时钟参数不一致风险

- `g1_slam_toolbox.launch.py` 实际固定 `use_sim_time=False`。
- `explore.launch.py` 默认 `use_sim_time=True`。

若第三步不显式传 `use_sim_time:=false`，会引入时钟基准不一致，表现为 TF 超时、位姿获取失败、探索行为异常。

## 6.2 `2d_g1_nav2_bringup` 中存在“定义未启用”模块

- `slam_launch` 被定义但未实际加入返回列表。
- `rviz`、`livox`、`cloud2scan` 等也未启用。

这意味着该 launch 当前定位是“纯导航层+控制执行层”，前置感知建图必须由第一步保证。

## 6.3 `motion_to_tf` 的静态外参未发布

`base -> mid360_link` 虽已计算但发送语句被注释。若其他模块依赖该TF，可能出现传感器坐标链断裂。

## 6.4 `explore_lite` 的地图源是 `/map`

当前探索直接使用 SLAM 地图，而不是 `global_costmap/costmap`。优点是简单；代价是探索决策未显式考虑 Nav2 膨胀后可行驶代价，可能产生“可见但难达”的 frontier。

## 6.5 部分参数存在“插件-参数不匹配”现象

`planner_server` 使用 `NavfnPlanner`，但配置中混入多项更偏向 Hybrid-A* / Smac 类参数。这些参数可能被忽略，不会生效，调参时容易误判。

---

## 7. 推荐运行方式（与当前工程一致）

建议在三个终端按顺序启动，并统一时钟：

```bash
ros2 launch g1_slam_algorithm g1_slam_toolbox.launch.py use_sim_time:=false
ros2 launch g1_nav 2d_g1_nav2_bringup.launch.py use_sim_time:=false
ros2 launch explore_lite explore.launch.py use_sim_time:=false
```

说明：第三条要显式覆盖 `explore.launch.py` 的默认 `true`。

---

## 8. 快速验收清单

- `/scan` 持续发布（频率稳定，无长时间中断）
- `/odom` 与 `odom->base` 连续
- `map->odom` 存在且跳变可控（回环时允许缓慢修正）
- Nav2 生命周期节点全部 active
- `explore/frontiers` 可视化可见，`navigate_to_pose` action 持续收到目标
- `g1_move` 实际执行 `/cmd_vel`

---

## 9. 结论

该三阶段调用顺序在架构上是合理的，形成了完整的“SLAM建图 + Nav2路径规划控制 + Frontier自主探索”闭环。底层算法上：

- 里程计层通过初始姿态归一化构造稳定 `odom` 系；
- SLAM层通过 scan matching + 位姿图优化提供全局一致 `map`；
- 导航层通过 BT + 全局/局部规划生成可执行速度；
- 探索层通过 frontier BFS 与代价排序持续生成新目标。

当前主要瓶颈不在主算法，而在工程配置一致性（时钟、TF发布完整性、参数与插件匹配关系）。先收敛这些工程细节，系统稳定性会明显提升。
