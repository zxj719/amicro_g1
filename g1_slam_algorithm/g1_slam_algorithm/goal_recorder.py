#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
import yaml
import os
import sys
from typing import List, Dict

# 定义保存地点的YAML文件路径（可自行修改）
LOCATIONS_FILE = os.path.expanduser("~/unitree_ros2/locations.yaml")

class GoalLocationsRecorder(Node):
    def __init__(self):
        super().__init__('goal_locations_recorder')
        # 缓存最新的目标位姿
        self.latest_pose = None
        # 订阅/goal_pose话题（队列大小1，只保留最新的点）
        self.subscription = self.create_subscription(
            PoseStamped,
            '/goal_pose',
            self.goal_pose_callback,
            1  # 队列大小=1，确保只存最新的点
        )
        # 初始化YAML文件（若不存在则创建空结构）
        self.init_locations_file()
        self.get_logger().info("✅ 地点记录器已启动！")
        self.get_logger().info(f"📝 保存路径：{LOCATIONS_FILE}")
        self.get_logger().info("💡 在RViz中点击2D Goal Pose后，终端会提示输入地点名\n")

    def init_locations_file(self):
        """初始化YAML文件，确保locations列表存在"""
        if not os.path.exists(LOCATIONS_FILE):
            # 创建空的locations结构
            init_data = {"locations": []}
            with open(LOCATIONS_FILE, 'w', encoding='utf-8') as f:
                # 用yaml.dump保证格式和示例一致（缩进2个空格，双引号）
                yaml.dump(init_data, f, indent=2, default_flow_style=False, allow_unicode=True)
            self.get_logger().info(f"📁 初始化地点文件：{LOCATIONS_FILE}")

    def goal_pose_callback(self, msg: PoseStamped):
        """收到新目标点后，缓存并提示输入地点名"""
        # 缓存最新的位姿（只保留核心字段）
        self.latest_pose = {
            "position_x": msg.pose.position.x,
            "position_y": msg.pose.position.y,
            "orientation_z": msg.pose.orientation.z,
            "orientation_w": msg.pose.orientation.w
        }
        self.get_logger().info("\n📍 检测到新的目标点！")
        # 提示用户输入地点名（阻塞等待输入）
        self.prompt_location_name()

    def prompt_location_name(self):
        """终端提示输入地点名，并保存到YAML"""
        if not self.latest_pose:
            self.get_logger().error("❌ 无可用的目标点数据！")
            return

        # 终端输入地点名（支持中文）
        try:
            location_name = input("🔤 请输入该地点的名称（如：大门口）：").strip()
            if not location_name:
                self.get_logger().warning("⚠️ 地点名不能为空，请重新输入！")
                self.prompt_location_name()
                return
        except KeyboardInterrupt:
            self.get_logger().info("\n🛑 取消本次记录")
            self.latest_pose = None
            return

        # 读取现有地点数据
        with open(LOCATIONS_FILE, 'r', encoding='utf-8') as f:
            data = yaml.safe_load(f) or {"locations": []}

        # 检查是否已存在同名地点（可选：提示覆盖）
        for loc in data["locations"]:
            if loc["name"] == f'"{location_name}"' or loc["name"] == location_name:
                overwrite = input(f"⚠️ 已存在同名地点「{location_name}」，是否覆盖？(y/n)：").strip()
                if overwrite.lower() != 'y':
                    self.get_logger().info("📛 取消覆盖，本次记录已放弃")
                    self.latest_pose = None
                    return
                # 移除旧数据
                data["locations"].remove(loc)
                break

        # 构造新地点数据（严格匹配你的格式）
        new_location = {
            "name": f'"{location_name}"',  # 带双引号
            "x": self.latest_pose["position_x"],
            "y": self.latest_pose["position_y"],
            "z": self.latest_pose["orientation_z"],
            "w": self.latest_pose["orientation_w"]
        }

        # 追加新地点到列表
        data["locations"].append(new_location)

        # 写入YAML文件（保持格式一致）
        with open(LOCATIONS_FILE, 'w', encoding='utf-8') as f:
            yaml.dump(
                data,
                f,
                indent=2,          # 缩进2个空格
                default_flow_style=False,  # 禁用流式格式
                allow_unicode=True,        # 支持中文
                sort_keys=False            # 保持字段顺序（name→x→y→z→w）
            )

        # 反馈记录成功
        self.get_logger().info(f"✅ 已记录地点：「{location_name}」")
        self.get_logger().info(f"   坐标：x={self.latest_pose['position_x']:.6f}, y={self.latest_pose['position_y']:.6f}")
        self.get_logger().info(f"   朝向：z={self.latest_pose['orientation_z']:.6f}, w={self.latest_pose['orientation_w']:.6f}\n")
        
        # 清空缓存，准备下一次记录
        self.latest_pose = None

def main(args=None):
    # 检查pyyaml是否安装
    try:
        import yaml
    except ImportError:
        print("❌ 缺少pyyaml库，请先安装：pip install pyyaml")
        sys.exit(1)

    rclpy.init(args=args)
    node = GoalLocationsRecorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("\n🛑 地点记录器已停止")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
