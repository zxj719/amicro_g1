# Nav2 原理详解（结合 G1 工程配置）

> 本文面向“工程可落地”的理解方式：先讲 Nav2 的整体运行机制，再把机制映射到本工程参数文件。  
> 关联文件：  
> - 参数文件：`g1_nav/config/nav2_params_2d.yaml`  
> - 启动入口：`g1_nav/launch/2d_g1_nav2_bringup.launch.py`（内部 include `nav2_bringup/launch/navigation_launch.py`）  
> - SLAM 输入：本工程通常由 `slam_toolbox` 发布 `/map` 与 `map->odom`，并由 `motion_to_tf` 发布 `/odom` 与 `odom->base`

---

## 0. Nav2 是什么：它解决的“导航闭环”

Nav2（Navigation2）是 ROS2 的导航框架，目标是把一个“导航任务”变成可持续运行的闭环：

1. **输入**：目标（Goal / Waypoint）、定位（TF）、环境表示（地图/代价地图）、障碍物观测（激光/深度等）
2. **处理**：全局路径规划 + 局部轨迹生成/控制 + 恢复/脱困
3. **输出**：速度指令 `/cmd_vel`（线速度、角速度），驱动底盘运动

在工程上，Nav2 不是一个节点，而是一组“服务器（server）+ 管理器（lifecycle）+ 插件（plugin）”组成的系统。

---

## 1. Nav2 的核心架构：Server 化 + Plugin 化 + Lifecycle 化

### 1.1 Server 化（职责拆分）

Nav2 把导航拆成多个可独立配置/替换的 server：

- `bt_navigator`：任务编排（行为树 BT），决定何时规划、何时跟踪、何时恢复
- `planner_server`：全局路径规划（在 global costmap 上求一条从当前位置到目标的路径）
- `controller_server`：局部控制（跟踪全局路径，在 local costmap 上选速度/轨迹）
- `smoother_server`：路径平滑（对全局路径做平滑/细化）
- `behavior_server`：恢复行为（spin / backup / drive_on_heading / wait 等）
- `recoveries_server`：恢复服务（部分版本/配置会单独拆分）
- `waypoint_follower`：多点任务（巡航/航点序列）
- `velocity_smoother`：速度平滑（对输出速度做滤波与加减速约束）
- `global_costmap` / `local_costmap`：环境表示（代价地图，来自 static/obstacle/inflation 等层）

你可以把它理解成：**BT 是总控；planner 给“路”；controller 给“怎么走”；costmap 决定“哪里能走”；behavior/recoveries 负责“卡住怎么办”。**

### 1.2 Plugin 化（算法可插拔）

planner/controller/smoother 的核心算法不是写死的，而是通过插件加载：

- `planner_plugins`：如 `NavfnPlanner`、`SmacPlanner2D/Hybrid` 等
- `controller_plugins`：如 `DWBLocalPlanner`、`RegulatedPurePursuit` 等
- `smoother_plugins`：如 `SimpleSmoother` 等

好处：

- 可以在不改 Nav2 主体的前提下切换算法（例如从 Navfn 切到 Smac Hybrid-A*）
- 同一工程里可并存多个插件，通过 BT/配置切换

### 1.3 Lifecycle 化（可控启停与一致性）

Nav2 采用 ROS2 Lifecycle 节点，节点状态通常是：

`unconfigured -> inactive -> active -> finalized`

`lifecycle_manager_navigation` 统一管理这些节点的激活顺序与失败处理。工程上常见的问题（“刚启动就报 TF/地图不可用”）很多都与 lifecycle 启动时序有关。

---

## 2. 一次 NavigateToPose 的“内部流水线”

以最常见的 `NavigateToPose` 为例（Explore、RViz2 2D Nav Goal、本地业务节点都会用到它），内部流程可以理解为：

1. **接收目标**：`bt_navigator` 接到 `navigate_to_pose` action goal（目标点位姿）
2. **全局规划**：调用 `planner_server` 产出 `nav_msgs/Path`
3. **可选平滑**：调用 `smoother_server` 对路径平滑
4. **局部跟踪**：`controller_server` 在每个控制周期计算速度 `/cmd_vel`
5. **动态避障**：`controller_server` 使用 `local_costmap` 的 obstacle/inflation 层避障
6. **进度监控**：progress checker 判断是否在推进（否则触发恢复）
7. **恢复/脱困**：`behavior_server` / `recoveries_server` 执行恢复动作并尝试重新规划/跟踪
8. **成功判定**：goal checker 判断是否到达（位置/朝向容差）

关键点：

- Nav2 的“导航”不是一次性算完；而是 **持续循环**（tick 规划、控制、恢复），直到成功/失败/被取消。
- **全局规划**解决“宏观可达”；**局部控制**解决“短期安全与可执行”；两者靠 costmap 与 TF 串起来。

---

## 3. Costmap（代价地图）的底层逻辑：Nav2 的“世界模型”

Nav2 真正用来规划/避障的不是 `/map` 原始栅格，而是 costmap（`nav2_costmap_2d`）：

- `global_costmap`：用于全局规划（通常 frame 是 `map`）
- `local_costmap`：用于局部避障与控制（通常 frame 是 `odom`，rolling window）

### 3.1 分层结构（Layered Costmap）

costmap 由多个 layer 叠加得到：

- `StaticLayer`：订阅 `/map`（通常来自 SLAM 或 map_server）
- `ObstacleLayer`：订阅传感器（如 `/scan` 或点云）实时标记/清除障碍
- `InflationLayer`：对障碍物做膨胀（生成安全距离代价场）

直觉理解：

- StaticLayer 决定“哪里是墙/已知障碍”
- ObstacleLayer 决定“哪里出现了动态障碍/临时障碍”
- InflationLayer 决定“离墙太近也不行”（路径会偏离墙体，控制会更保守）

### 3.2 膨胀为什么会导致“贴障停住”

当机器人进入膨胀区域（特别是局部 costmap 膨胀），局部控制器会在采样的速度轨迹上打分：

- 如果轨迹进入高代价区域（离障碍太近），会被 `BaseObstacle` 等 critic 强烈惩罚
- 当所有可采样轨迹都被判定“不安全”时，controller 会输出接近 0 的速度，表现为“停住”

这不是 bug，而是参数与环境几何的结果：常见根因是 **膨胀半径/footprint/代价缩放** 与实际通行空间不匹配。

---

## 4. Planner（全局规划）的底层逻辑

Nav2 planner 的核心输入是 `global_costmap`，输出是 `nav_msgs/Path`。

本工程使用的是：

- `planner_server -> GridBased -> plugin: nav2_navfn_planner/NavfnPlanner`

`NavfnPlanner` 本质上是基于栅格的全局搜索（传统 Dijkstra/A* 类变体）。它依赖 costmap 的障碍与膨胀结果：

- costmap 没标障碍：路径就可能穿过去
- costmap 把未知当可通行：路径就可能穿未知区域（后续变成障碍导致频繁重规划）

因此，“规划穿障”的定位优先级通常是：

1. 先查 `global_costmap/costmap` 是否正确标出障碍（比查 planner 参数更关键）
2. 再查 `allow_unknown / track_unknown_space` 等“未知区域语义”
3. 最后才是 planner 算法本身

---

## 5. Controller（局部控制）的底层逻辑：以 DWB 为例

本工程局部控制使用：

- `controller_server -> FollowPath -> plugin: dwb_core::DWBLocalPlanner`

DWB 的工作方式可以概括为“三件事”：

1. **采样速度空间**：在 `vx/vy/wz` 的范围内采样一堆候选速度（`vx_samples/vtheta_samples/...`）
2. **前向模拟轨迹**：对每个候选速度模拟一小段时间（`sim_time`），得到一条局部轨迹
3. **多 critic 打分**：每条轨迹用多个 critic 计算代价（贴路径、靠近目标、障碍碰撞、振荡等），选总代价最小者

所以 DWB 的“调参入口”主要分三类：

- 运动学采样：`max_vel_x/max_vel_theta/...`、`vx_samples/vtheta_samples`、`sim_time`
- 约束/容忍：`transform_tolerance`、进度/目标判定容差
- critic 权重：`PathAlign/GoalAlign/BaseObstacle/... .scale`

工程现象对照：

- 机器人“犹豫/抖动”：critic 权重冲突或采样不足
- 机器人“过度保守”：膨胀过大 + BaseObstacle 权重高
- 机器人“冲得太近”：膨胀过小或障碍观测没进 costmap

---

## 6. 恢复与脱困：behavior_server / recoveries_server

Nav2 将“卡住”的处理标准化为恢复行为：

- `Spin`：原地旋转（常用于重新观测、脱离局部最优）
- `BackUp`：后退（脱离贴障/陷入角落）
- `Wait`：等待（让动态障碍先走）
- `DriveOnHeading`：沿某方向走一段

在 BT 中，这些恢复通常被放在“失败分支”，当 planner/controller 多次失败或 progress checker 判定无进展时触发。

你想实现的“脱困机制”，很多时候可以先从：

- progress checker 参数
- BT 恢复节点配置
- behavior/recoveries 的参数与触发条件

这三处入手，先得到稳定可复现的“卡住->恢复->继续”的闭环，然后再做更高级策略（如 Voronoi/重新选点/重置局部图）。

---

## 7. 结合本工程参数：关键链路与关键风险点

### 7.1 关键输入输出

- 输入：`/map`（来自 SLAM）、`/scan`（障碍物观测）、`/tf`（map/odom/base）、`/odom`
- 输出：`/cmd_vel`（经 `velocity_smoother` 平滑后由底盘执行）

### 7.2 Frame 选择的工程含义

常见推荐：

- `global_costmap.global_frame = map`
- `local_costmap.global_frame = odom`（rolling window，避免 map->odom 修正导致局部抖动）

如果 controller/behavior 使用的 frame 与 costmap frame 不一致，会带来额外的 TF 转换链路与容忍度问题（表现为频繁 TF timeout / extrapolation）。

### 7.3 “规划穿障”的最常见根因（比 planner 更常见）

- `global_costmap` 的 `ObstacleLayer` 没把 `/scan` 标上去（话题不对、frame 不对、TF 不通、range 配错）
- `StaticLayer` 订阅的 `/map` 不是你以为的那张（namespace / transient local / map frame id 不一致）
- 未知区域策略导致“先穿未知”：`track_unknown_space=true` + `allow_unknown=true`

---

## 8. 调试抓手（建议固定流程）

1. RViz 同时显示：`/map`、`global_costmap/costmap`、`local_costmap/costmap`、`/scan`、TF
2. 检查 costmap 是否实时“长出”障碍：障碍层是否在正确位置标记/清除
3. 对比规划路径与 costmap：路径是否穿越高代价/致命障碍
4. 观察 controller 输出：`/cmd_vel` 是否被平滑器截断成 0（速度/加速度限制、deadband）
5. 看 BT 状态：是否频繁进入恢复分支（spin/backup）或卡在 progress checker

---

## 9. 小结

Nav2 的本质是一个“持续运行的导航控制系统”：

- costmap 提供世界模型（能走/不能走/离障碍多近）
- planner 给全局可达路径
- controller 在局部动态避障并给出速度
- BT/恢复机制让系统在失败时自动自救

你后续做 Voronoi、脱困、深度避障，本质上都是在：**改 costmap 的代价场、改 controller 的决策、改 BT 的失败处理策略**。


