# mid360_link TF 冲突问题分析与重构方案

## 1. 问题现象

启动 `g1_autonomous_explore.launch.py` 时，rviz 中 2D 点云短暂显示后停止更新，报错：

```
Message Filter dropping message: frame 'mid360_link' at time X for reason 'Unknown'
```

`g1_slam_toolbox.launch.py` 在修复后已恢复正常，但 `g1_autonomous_explore.launch.py` 仍有同样问题。

---

## 2. 根本原因：mid360_link 有两个父坐标系

ROS2 TF 树的规则：**每个 child frame 只能有一个 parent frame**。违反此规则会导致 TF 树断裂。

当前系统中，`mid360_link` 存在 **两个潜在来源**：

### 来源 1：URDF（通过 `robot_state_publisher`）

URDF 定义的关节链：
```
base (根链接)
  └─ waist_yaw_link   (waist_yaw_joint: fixed)
      └─ waist_roll_link  (waist_roll_joint: revolute)
          └─ torso_link       (waist_pitch_joint: revolute)
              └─ mid360_link     (mid360_joint: fixed, xyz="0.0003 0.00003 0.406")
```

`robot_state_publisher` 会发布所有 fixed joint 的静态 TF，revolute joint 的 TF 则依赖 `joint_state_publisher` 发布关节状态。

### 来源 2：`motion_to_tf.py`（通过 `StaticTransformBroadcaster`）

代码中定义了直接的 `base → mid360_link` 静态变换：
- 平移：`(0.171, 0.0, 0.0908)`
- 旋转：绕 Z 轴 90°

commit `adb7fc6` 添加了 `sendTransform` 调用来发布此变换。

### 冲突

当两个来源同时存在时：
- URDF 发布 `torso_link → mid360_link`（`mid360_link` 的 parent = `torso_link`）
- `motion_to_tf.py` 发布 `base → mid360_link`（`mid360_link` 的 parent = `base`）
- TF 树中 `mid360_link` 出现两个 parent → **TF 树断裂** → slam_toolbox 查找 `odom → mid360_link` 变换失败

---

## 3. 当前代码状态

`motion_to_tf.py` 中：
- `__init__` 仍然创建了 `StaticTransformBroadcaster` 和 `static_transform_stamped`（第 75-76 行）
- `motion_callback` 中仍然在每次回调时填充 `static_transform_stamped` 数据（第 214-234 行）
- `publish_all` 中不再调用 `sendTransform`（已修复）

**问题**：虽然不再发布，但死代码增加了混淆和未来误用的风险。`StaticTransformBroadcaster` 对象的存在本身是无害的，但代码意图不清晰。

---

## 4. 完整的 TF 链路要求

### slam_toolbox 需要的 TF 链
```
map → odom → base → ... → mid360_link
```

| TF 变换 | 发布者 | 频率 |
|---------|--------|------|
| `map → odom` | slam_toolbox | 50Hz |
| `odom → base` | motion_to_tf.py (动态 TF) | 20Hz |
| `base → ... → torso_link → mid360_link` | robot_state_publisher + joint_state_publisher (URDF) | 静态+动态 |

### Nav2 需要的 TF 链
```
map → odom → base
```
Nav2 的 costmap 订阅 `/scan`（frame_id = `mid360_link`），需要能查到 `mid360_link → base` 的变换。

### 关键配置文件确认
- `mapper_params_online_async.yaml`: `odom_frame: odom`, `base_frame: base`, `scan_topic: /scan`
- `nav2_params_2d.yaml` / `nav2_explore_params.yaml`: `robot_base_frame: base`, `global_frame: map`
- `explore_lite_params.yaml`: `robot_base_frame: base`
- `frame_id_modifier.py`: 将 `/scan` 的 frame_id 设为 `mid360_link`

---

## 5. 重构方案

### 方案原则
- **唯一来源原则**：每个 TF 变换只由一个节点发布
- **URDF 优先**：`base → mid360_link` 的变换由 URDF + robot_state_publisher 负责
- **motion_to_tf.py 职责单一**：只负责 `odom → base` 动态 TF 和 `/odom` 话题

### 5.1 重构 `motion_to_tf.py`

**删除所有静态 TF 相关代码**：

```python
# 删除以下 import
from tf2_ros import StaticTransformBroadcaster  # 从导入中移除

# 删除 __init__ 中的：
self.static_broadcaster = StaticTransformBroadcaster(self)      # 第 75 行
self.static_transform_stamped = TransformStamped()               # 第 76 行

# 删除 motion_callback 中 "静态tf生成" 整个代码块（第 212-234 行）

# 同时删除不再需要的：
self.tf_buffer = Buffer(...)   # 第 80 行，从未使用
self.radar_to_base_offset      # 第 57 行，如果仅用于静态 TF 则删除
```

**保留的核心功能**：
- 订阅 `odommodestate` 话题
- 计算并发布 `odom → base` 动态 TF（20Hz）
- 发布 `/odom` 里程计话题
- 诊断信息发布

### 5.2 清理后的 `motion_to_tf.py` 结构

```python
class DynamicTFPublisher(Node):
    def __init__(self):
        # 状态变量初始化
        # QoS 配置
        # 订阅 odommodestate
        # 创建 TransformBroadcaster（动态 TF）
        # 创建 odom 发布器
        # 创建定时器（20Hz）
        # 诊断功能

    def motion_callback(self, msg):
        # 获取位置和姿态
        # 计算坐标变换（A→B）
        # 填充 odom 消息
        # 填充动态 TF（odom → base）

    def publish_all(self):
        # 发布 odom
        # 广播动态 TF（odom → base）

    def _publish_diagnostics(self, ros_now):
        # 诊断信息
```

### 5.3 确认 URDF TF 链完整性

URDF 中 `base → mid360_link` 经过两个 **revolute** 关节（`waist_roll_joint`, `waist_pitch_joint`）。
`joint_state_publisher` 会为这些关节发布默认零位状态，`robot_state_publisher` 据此计算并发布完整 TF 链。

**验证方法**（启动后执行）：
```bash
# 检查 TF 树是否包含 mid360_link
ros2 run tf2_tools view_frames

# 检查 base → mid360_link 变换是否可用
ros2 run tf2_ros tf2_echo base mid360_link
```

### 5.4 同步清理 `d3_motion_to_tf.py` 和 `motion_to_tf0.py`

这两个文件也存在相同的静态 TF 代码（虽然已注释），应同步清理以保持一致性。

---

## 6. 为什么 `g1_slam_toolbox.launch.py` 修复后生效但 `g1_autonomous_explore.launch.py` 没有

两个 launch 文件使用 **同一个** `motion_to_tf` 可执行文件。如果 `g1_slam_toolbox.launch.py` 已修复，那么 `g1_autonomous_explore.launch.py` 也应该修复。

可能的原因：
1. **未重新构建**：修改 `motion_to_tf.py` 后未执行 `colcon build`，或 `install` 目录中的旧文件仍在使用
2. **多个 install 空间**：可能有多个 workspace 的 `setup.bash` 互相覆盖
3. **Nav2 引入的额外 TF 需求**：Nav2 costmap 需要完整的 `mid360_link → base` 变换用于激光数据投影到 costmap

**排查步骤**：
```bash
# 1. 确认使用的是最新构建
colcon build --packages-select g1_slam_algorithm
source install/setup.bash

# 2. 启动后检查 TF 树
ros2 run tf2_tools view_frames

# 3. 检查是否有 TF 冲突
ros2 topic echo /tf_static --once
```

---

## 7. 实施步骤

| 步骤 | 操作 | 文件 |
|------|------|------|
| 1 | 清理 `motion_to_tf.py`：删除所有静态 TF 代码 | `g1_slam_algorithm/motion_to_tf.py` |
| 2 | 删除未使用的 `tf_buffer` 和 `radar_to_base_offset` | 同上 |
| 3 | 删除未使用的 `StaticTransformBroadcaster` import | 同上 |
| 4 | 同步清理 `d3_motion_to_tf.py`、`motion_to_tf0.py` | 对应文件 |
| 5 | `colcon build --packages-select g1_slam_algorithm` | 终端 |
| 6 | 分别测试两个 launch 文件 | 机器人上验证 |
| 7 | 使用 `tf2_echo` 和 `view_frames` 验证 TF 树正确性 | 终端 |

---

## 8. 风险评估

- **低风险**：删除的代码是死代码，不影响运行时行为
- **注意**：`radar_to_base_offset` 在里程计位置计算中也有使用（第 162 行：`final_position = relative_position + self.radar_to_base_offset`），**不能删除**，仅删除静态 TF 部分
- **回退方案**：如果 URDF 的 TF 链有问题，可以在 `motion_to_tf.py` 中恢复 `base → mid360_link` 的静态 TF 发布，但必须同时从 URDF 中删除 `mid360_joint` 以避免冲突
