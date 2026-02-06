# Explorer（Explore Lite）原理详解（教学版，带比喻）

> 这份文档讲的是本仓库使用的 **frontier-based exploration**（前沿探索）实现：`explore_lite`。  
> 关联文件（建议边看边对照）：  
> - 节点源码：`m-explore-ros2/explore/src/explore.cpp`  
> - 前沿搜索：`m-explore-ros2/explore/src/frontier_search.cpp`  
> - 地图客户端：`m-explore-ros2/explore/src/costmap_client.cpp`  
> - 启动文件：`m-explore-ros2/explore/launch/explore.launch.py`  
> - 参数文件：`m-explore-ros2/explore/config/params.yaml`

---

## 1. Explorer 是干什么的：把“建图”变成“主动去探索”

如果 SLAM 是“拿着相机/雷达把世界画出来”，那 Explorer 就是“拿着一张还没画完的地图，决定下一步去哪儿补全空白”。

更形象一点：

- 你在玩一张 **迷雾地图**（fog of war）。  
- 已探索区域像“亮起来的地面”，未知区域像“黑雾”。  
- Explorer 的目标就是：持续找到“亮区和黑雾交界的边缘”，走过去把黑雾打开。

这个交界线，就是 **Frontier（前沿）**。

---

## 2. Explorer 在系统里的位置：它不规划速度，它只负责“选目标”

Explorer（Explore Lite）本质上是一个“目标点生成器”，它自己并不负责运动控制，也不直接算速度。

它做的事只有两件：

1. 从地图里找前沿（frontiers）
2. 选择一个前沿目标点，发给 Nav2 的 `navigate_to_pose` action

### 2.1 本工程的实际输入输出

结合 `m-explore-ros2/explore/config/params.yaml`：

- 输入：
  - 地图：`/map`（`nav_msgs/OccupancyGrid`）
  - 地图增量：`/map_updates`（`map_msgs/OccupancyGridUpdate`）
  - TF：用于查询机器人当前姿态（map frame 下的 base pose）
- 输出：
  - 目标：发送 `navigate_to_pose` action goal（目标点位姿）
  - 可视化：`explore/frontiers`（MarkerArray，若 `visualize=true`）

### 2.2 关键提醒：它吃的是“地图”，不是“Nav2 的 costmap”

你当前的参数是：

- `costmap_topic: /map`
- `costmap_updates_topic: /map_updates`

这让 Explore Lite 用 SLAM 地图来找前沿。

比喻：  
Explorer 像一个“拿着 SLAM 画的草图找空白处的人”。Nav2 的 costmap 则像“加了安全边界（膨胀）、动态障碍（激光实时标记）的施工图”。两张图可能不完全一致。

这会带来一个很重要的工程现象：

- Explorer 认为某个前沿“值得去”，但 Nav2 因为膨胀/动态障碍认为“去不了或太危险”，结果导航 ABORTED。
- Explore Lite 通过黑名单机制处理这种失败（见第 6 节）。

---

## 3. 核心概念讲清楚：地图、栅格、未知、前沿

### 3.1 OccupancyGrid 是什么（像方格纸）

`/map` 是一个二维的方格纸，每个格子是一个 cell：

- FREE（空地，可走）
- OCCUPIED（障碍，不可走）
- UNKNOWN（未知，迷雾）

你可以把它想象成：

> 在方格纸上涂颜色：  
> 白色 = 走得通，黑色 = 墙，灰色 = 还没探索到。

### 3.2 Frontier 是什么（像海岸线）

前沿（Frontier）的定义在源码里非常“硬核”：

- 一个 cell 是 UNKNOWN
- 并且它在 4 邻域（上下左右）里至少挨着一个 FREE cell

比喻：  
UNKNOWN 像“海”，FREE 像“陆地”。Frontier 就是“陆地与海的交界线（海岸线）”。  
你沿着海岸走，就能把海那边逐渐变成陆地（探索到）。

### 3.3 为什么用 4 邻域做判定，8 邻域做聚类

Explore Lite 做了两种邻域：

- 4 邻域：定义“边界”（更严格，避免对角线误判）
- 8 邻域：把一整段边界连成一个“前沿簇”（更连贯）

比喻：  
4 邻域像“只算上下左右的接触”，确保真的是贴着已知地带；  
8 邻域像“把斜对角也算连接”，方便把一段海岸线收集成一个“沙滩区域”。

---

## 4. 地图怎么进来：Costmap2DClient（把 /map 变成可搜索结构）

源码：`m-explore-ros2/explore/src/costmap_client.cpp`

Explore Lite 有个 `Costmap2DClient`，它做三件工程事：

1. 订阅 `/map`（全量）并建立内部 `Costmap2D`
2. 订阅 `/map_updates`（增量）并更新局部区域
3. 通过 TF 得到机器人在 map frame 下的当前位置（用于从当前位置开始搜索）

### 4.1 为什么叫 Costmap2DClient，但你喂的是 /map

它内部用的是 `nav2_costmap_2d::Costmap2D` 数据结构（所以名字里有 costmap），但数据来源可以是：

- Nav2 的 costmap（如 `/global_costmap/costmap`）
- 或 SLAM 的 `/map`（你当前就是这样）

比喻：  
它像一个“通用地形底图加载器”，不管你给的是草图还是施工图，它都会把它铺成同样的方格数据结构，方便后面做 BFS 搜索。

### 4.2 占据值如何映射（translation table）

OccupancyGrid 的数值通常是：

- `-1`：unknown
- `0`：free
- `100`：lethal obstacle

Explore Lite 会把这些映射到 costmap char 值（0-255）以便统一处理（源码里有一个静态 translation table）。

工程含义：  
只要你喂的地图符合 ROS 习惯，这个映射就能把“未知/空地/障碍”正确转成内部成本地图。

---

## 5. 前沿怎么找出来：FrontierSearch（核心算法）

源码：`m-explore-ros2/explore/src/frontier_search.cpp`

### 5.1 一句话描述

> 从机器人位置开始，在“可走的白色区域”做一次“泛洪（flood fill）”，当洪水边缘碰到迷雾时，就把那条边缘收集成前沿。

### 5.2 更教学的比喻：墨水扩散

想象你在地图上从机器人脚下滴一滴墨水：

- 墨水只在 FREE 区域扩散（表示你能走到的区域）
- 当墨水扩散到某个地方，发现旁边贴着 UNKNOWN 的格子，这些 UNKNOWN 格子就像“纸上还没画的地方”
- 把这些 UNKNOWN 的边界格子收集起来，就是前沿

### 5.3 从源码看 `searchFrom()`：两层 BFS 的组合

`FrontierSearch::searchFrom()`（`frontier_search.cpp`）的结构非常典型：

1. **外层 BFS（4 邻域）**：在“可走区域”里扩散（像墨水泛洪），覆盖机器人可达的 free-space
2. **内层 BFS（8 邻域）**：当发现 frontier cell，就把相邻 frontier cell 聚成一个“前沿簇”

你可以把它理解成两步：

- 第一步是“我能走到哪些地方？”  
- 第二步是“这些地方的边缘，哪里连成一片海岸线？”

#### 5.3.1 外层 BFS：从机器人附近的 FREE cell 开始扩散

代码做了一个“保险动作”：

- 如果机器人所在 cell 不是 FREE，它会先找一个最近的 FREE cell 作为 BFS 起点（`nearestCell()`）
- 找不到也没关系，就从当前位置硬着头皮开始（会降低质量，但不至于挂掉）

比喻：  
你要在迷宫里“走遍能走的路”，但你一开始可能站在门槛上（不是空地）。算法会先把你挪到最近的走廊里（FREE），再开始扩散。

外层 BFS 扫描逻辑（概念化）：

```text
queue <- 起点
visited[start] = true
while queue not empty:
  idx = queue.pop()
  for nbr in nhood4(idx):
    if nbr 更“可走” 且未访问:
      visited[nbr] = true
      queue.push(nbr)
    else if nbr 是新的 frontier cell:
      frontier_flag[nbr] = true
      frontier = buildNewFrontier(nbr)
      if frontier 足够大: push 到列表
```

这里的“更可走”在代码里用的是 `map_[nbr] <= map_[idx]`。  
工程解释：这是为了兼容“起点不是 FREE”的情况，让搜索能从较差 cell 逐步走向更可走的区域（值更小的 cell）。

#### 5.3.2 什么是 “new frontier cell”

`isNewFrontierCell(idx)` 的判断非常关键：

- 该 cell 必须是 `NO_INFORMATION`（未知）
- 且没被标记过 frontier（`frontier_flag`）
- 且它的 4 邻域至少有一个是 `FREE_SPACE`

比喻：  
你在海岸线上找“海岸线的点”。必须是海（水域未知），但旁边必须挨着陆地（free）。否则就是“纯海中间”，不是边界。

#### 5.3.3 内层 BFS：把“海岸线点”聚成一段前沿（buildNewFrontier）

一旦发现一个 frontier cell，`buildNewFrontier()` 会用 8 邻域 BFS 把整段连通的 frontier 都收集起来，形成一个 `Frontier` 对象：

- `points`：前沿上所有 cell 的世界坐标点（用于 RViz 显示）
- `size`：前沿 cell 数量（大致对应“海岸线长度/规模”）
- `centroid`：所有点的均值（前沿的“几何中心”）
- `min_distance`：机器人到该前沿最近点的距离（衡量“走过去要多远”）
- `middle`：离机器人最近的那个 frontier cell（更像“最近接触点”）

比喻：  
你从海岸线上捡贝壳：捡到一个（初始 frontier cell），你就沿着沙滩把一整段都捡起来（8 邻域聚类），最后得到：

- 这段沙滩所有贝壳的位置（points）
- 沙滩有多长（size）
- 沙滩中心点（centroid）
- 离你最近的沙滩入口（middle/min_distance）

### 5.4 前沿如何排序：代价函数像“性价比”

Explore Lite 的 frontier cost 函数（源码）：

```text
cost = potential_scale * min_distance * resolution
     - gain_scale      * size        * resolution
```

它会对 cost **从小到大排序**，选择最小 cost 的前沿优先探索。

可以把它当成一个“性价比公式”：

- `min_distance`：走过去的路程（成本）
- `size`：这块前沿的规模（收益，能打开更多迷雾）
- `potential_scale`：你有多讨厌走远路（越大越爱近）
- `gain_scale`：你有多贪心想一次打开大片（越大越爱大前沿）
- `resolution`：把 cell 数量换算成“米”的比例尺

比喻：  
你在选“下一个要去的景点”：近一点是省时间（potential），景点大一点是收获大（gain）。你调的就是“懒 vs 贪”的权重。

### 5.5 `min_frontier_size`：过滤“牙签前沿”

算法会过滤太小的前沿：

```text
frontier.size * resolution >= min_frontier_size
```

以本工程 `min_frontier_size: 0.75`、地图分辨率 `0.05` 为例：

- 需要 `frontier.size >= 0.75 / 0.05 = 15` 个 cell 才算有效前沿

比喻：  
不要为了捡一粒米跑一公里。太小的前沿往往只是传感器噪声、地图小缝隙或门缝，探索它会导致机器人“抖来抖去”。

---

## 6. 从前沿到运动：Explore 节点状态机（核心逻辑）

源码：`m-explore-ros2/explore/src/explore.cpp`

Explore 节点可以理解成一个“导游 + 记仇本”的组合：

- 导游：不断选一个新的前沿景点（goal）让你去
- 记仇本：去不了的景点划掉（blacklist），避免重复撞墙

### 6.1 启动阶段发生什么（构造函数）

节点启动时会：

1. 读取参数（`planner_frequency`、`progress_timeout`、`potential/gain`、`min_frontier_size` 等）
2. 创建 `NavigateToPose` action client，并等待 Nav2 action server 可用
3. 构造 `FrontierSearch`（把 costmap 指针传进去）
4. 若 `visualize=true`：创建 `explore/frontiers` MarkerArray 发布器
5. 订阅 `explore/resume`（Bool）用于暂停/恢复探索
6. 若 `return_to_init=true`：读取当前机器人初始位姿（通过 TF）保存为 `initial_pose_`
7. 启动定时器，每 `1/planner_frequency` 秒调用一次 `makePlan()`
8. 启动即调用一次 `makePlan()`（不等待定时器）

比喻：  
旅行团出发前：导游先确认“司机（Nav2）在不在”、把地图摊开、记下出发点（回程用）、然后立刻开始报第一个目的地。

### 6.2 `makePlan()`：一次“选目标 -> 发送 -> 监控”的循环

`makePlan()` 的逻辑可以按 6 步理解：

1. 获取机器人当前位姿（map frame 下）
2. 搜索前沿列表（已按 cost 排序）
3. 可视化前沿（如开启）
4. 从前沿列表里选一个“没在黑名单”的目标（默认用 `centroid`）
5. 进度监控：如果长时间没更接近目标，则拉黑该目标并重新规划
6. 如果目标变化了，就向 Nav2 发送 `NavigateToPose` goal

比喻：  
导游看一眼你现在在哪，然后从地图上找一圈“还没去过的景点”，挑一个最划算的。如果你在路上卡住太久没靠近，就认为这个景点路堵了，把它划掉换下一个。

### 6.3 “卡住”的定义：progress_timeout + min_distance

Explore Lite 判断“有没有进展”的核心指标不是速度，而是：

- 当前目标是否与上一目标相同（`same_goal`）
- 与该前沿的最近距离 `min_distance` 是否在下降

如果：

- 同一个目标持续存在
- 并且 `now - last_progress_ > progress_timeout`

它就把该目标加入黑名单并重新 `makePlan()`。

比喻：  
你牵着狗去一个地点，如果 30 秒都没更靠近（距离不下降），大概率是被墙挡住、陷进泥里、或者被膨胀区逼停了。导游就会说“这条路不通，换个地方”。

### 6.4 黑名单：避免重复撞墙（goalOnBlacklist）

黑名单比较不是精确点相等，而是给了一个容差：

- 在 `5 * costmap_resolution` 的范围内视为同一目标（避免“差一格就又去试”）

比喻：  
你在纸质地图上把一个死胡同打叉，不是只叉掉门口那一点，而是把那一小片区域都标为“别去”。

### 6.5 发送目标：通过 NavigateToPose action

Explore Lite 发送给 Nav2 的目标是：

- `frame_id = costmap 的 global_frame`（来自地图 header）
- `position = frontier.centroid`
- `orientation.w = 1.0`（不强制朝向）

它不关心速度、转向、路径细节，全交给 Nav2 处理。

比喻：  
导游只说“去这个景点”，至于走哪条路、开多快、怎么绕障碍，是司机（Nav2）决定的。

### 6.6 结果回调：SUCCEEDED / ABORTED / CANCELED

当 Nav2 返回结果时：

- `SUCCEEDED`：目标到达，立刻 `makePlan()` 寻找下一个前沿
- `ABORTED`：目标失败，把该目标加入黑名单（认为不可达/危险/控制失败）
- `CANCELED`：通常是外部 stop/resume 或任务切换导致，Explore 不会立即再规划

比喻：  
导游派你去一个景点：到了就继续下一个；走不通就把它划掉；被叫停就先暂停等待下一次启动。

### 6.7 暂停/恢复：`explore/resume`

Explorer 支持通过 topic 控制：

- 发布 `True` 到 `explore/resume`：恢复探索（重置 timer 并立刻规划）
- 发布 `False`：停止探索（取消所有目标、停掉 timer）

比喻：  
像旅行团的“暂停/继续”按钮：暂停就原地待命；继续就马上报下一个目的地。

### 6.8 “探索完回家”：return_to_init

如果 `return_to_init=true`：

- 启动时记录初始位姿
- 当前沿为空或都在黑名单时，认为“探索完成”
- 停止探索并向 Nav2 发送“回到初始点”的 goal

比喻：  
像你进洞穴探险，路上撒了面包屑。探完了就沿着面包屑回到入口。

---

## 7. 可视化怎么读：`explore/frontiers` MarkerArray

当 `visualize=true`，Explorer 会发布 `explore/frontiers`：

- 蓝色点：每个前沿簇的所有 frontier points（海岸线点）
- 红色点：被黑名单的前沿（“去过/去不了”）
- 绿色球：每个前沿的接触点（并用球大小暗示 cost，越优先通常越大）

比喻：  
蓝色是“海岸线”，绿色球是“这段海岸线的入口牌子”，红色是“此路不通”的红叉。

---

## 8. 参数详解（结合 `params.yaml`，按工程含义讲）

参数文件：`m-explore-ros2/explore/config/params.yaml`

### 8.1 `costmap_topic` / `costmap_updates_topic`

- 你当前用：`/map` + `/map_updates`

可选（更贴近“可通行性”的版本）：

- 用 Nav2 的全局 costmap：`/global_costmap/costmap` + `/global_costmap/costmap_updates`
  - 参考：`m-explore-ros2/explore/config/params_costmap.yaml`

比喻：  
你现在拿的是“SLAM 草图”，换成 `global_costmap` 就是“带安全边界的施工图”。施工图更适合做“能不能开车过去”的判断。

### 8.2 `planner_frequency`

单位是 Hz（每秒规划次数）。本工程是 `0.15`，约每 6.67 秒 tick 一次。

注意：  
Explore Lite 还会在“到达目标”或“拉黑目标”时立即调用 `makePlan()`，所以不是严格周期。

比喻：  
导游多频繁“抬头看地图”。太频繁会来回改主意，太慢会反应迟钝。

### 8.3 `progress_timeout`

多久不靠近目标就认为“卡住”。本工程 `30s`。

比喻：  
走 30 秒还没更接近景点，就当“路堵了”。

### 8.4 `potential_scale` 与 `gain_scale`

决定“近 vs 大”的偏好：

- `potential_scale` 越大：越讨厌走远路，更偏好近前沿
- `gain_scale` 越大：越偏好大前沿（一次开更多迷雾）

比喻：  
一个是“懒惰系数”，一个是“贪心系数”。

### 8.5 `min_frontier_size`

过滤小前沿。本工程 `0.75m`。

比喻：  
忽略“牙签大小的景点”，别为了小缝隙浪费时间。

### 8.6 `transform_tolerance` 与 `robot_base_frame`

用于获取机器人在地图中的位置：

- `robot_base_frame` 必须和 TF 树一致（本工程用 `base`）
- `transform_tolerance` 太小会因为 TF 延迟而频繁失败，太大可能引入滞后

比喻：  
你在问“我现在在哪”，如果 GPS（TF）晚了 0.3 秒，你还愿不愿意相信它。

### 8.7 `orientation_scale`（目前基本不生效）

该参数在节点里读取了，但当前实现并未用于 cost 函数/目标选择逻辑。  
所以它更像一个“预留旋钮”。

---

## 9. 常见现象与定位（用“现象 -> 根因 -> 抓手”讲清楚）

### 9.1 Explorer 不动/不发目标

常见根因：

- 没收到地图（`costmap_topic` 不对、没有 `/map`）
- TF 不通（map frame 到 base frame 的 transform 不可用）
- Nav2 action server 不可用（还没启动 `bt_navigator`）

抓手：

- 看日志是否一直在 “Waiting for costmap...” 或 “Waiting to connect to move_base nav2 server”
- RViz 看 TF 树是否完整，`map/odom/base` 是否连通

### 9.2 目标经常 ABORTED（像“总是撞墙”）

常见根因：

- 选的是 `centroid`，但 centroid 在几何上可能落在“不可达/太贴墙/门缝”位置
- Explorer 用 `/map` 找前沿，但 Nav2 的通行性由 costmap 决定，两者语义不一致

抓手：

- RViz 叠加：前沿 marker + global_costmap + planner path
- 把 Explore Lite 输入切到 `/global_costmap/costmap` 做对比（更贴近可达性）

### 9.3 在两个前沿之间“反复横跳”

常见根因：

- `planner_frequency` 太高导致频繁换目标
- `min_frontier_size` 太小导致噪声前沿很多
- `potential_scale/gain_scale` 设置让两个前沿 cost 很接近

抓手：

- 提高 `min_frontier_size`
- 降低 `planner_frequency`（先稳定）
- 调整 `potential_scale/gain_scale` 拉开 cost 差距

### 9.4 地图很大时 CPU 飙升

原因：

- FrontierSearch 的 BFS 会在“可达 free-space”范围内扩散，地图越大、free-space 越大，搜索越慢

抓手：

- 降低更新频率（planner_frequency）
- 降低地图刷新/增量范围（从 SLAM 或 costmap 侧优化）

---

## 10. 你可以怎么升级（让 Explorer 更像“聪明的导游”）

这部分是工程改造方向，理解原理后更容易做：

1. **从 centroid 换成“更可达的目标点”**  
   - 例如使用 `middle`（离机器人更近的前沿点），或在前沿上采样多个候选点并做可达性筛选。

2. **在发 goal 前做可达性验证**  
   - 调用 Nav2 的 `ComputePathToPose`（或 planner server）先试算路径：算不出来就提前拉黑，而不是等 ABORTED。

3. **把探索地图换成 global_costmap**  
   - 让 frontiers 的生成考虑膨胀/动态障碍，更接近“能不能开过去”的语义。

4. **加入“安全距离偏好”（例如 Voronoi 场）**  
   - 这相当于在 cost 函数里加入“离障碍越远越好”的奖励项。  
   - 比喻：导游不只选景点，还会选“更宽的路、离悬崖更远的路”。

---

## 11. 一句话总结（教学收束）

Explore Lite 是一个非常“朴素但有效”的探索器：

- 用 BFS 在 free-space 里找出“已知与未知的边界”
- 把边界聚类成前沿簇，并用简单的“近 vs 大”的代价函数排序
- 通过 Nav2 action 下发目标，并用黑名单 + 超时机制绕开不可达点

它像一个拿着半成品地图的导游：不停带你去海岸线，遇到死路就划掉，直到迷雾被打开或所有路都被证明走不通。


