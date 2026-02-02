#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import yaml
import sys
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point

class SemanticLabelPublisher(Node):
    def __init__(self):
        super().__init__('semantic_label_publisher')
        self.publisher = self.create_publisher(Marker, 'semantic_markers', 10)
        
        # 硬编码YAML文件路径（请确认路径正确）
        yaml_path = "/home/unitree/unitree_ros2/unitree_g1_ros2_function_pkg/src/g1_nav/semantic/semantic_markers.yaml"
        
        try:
            with open(yaml_path, 'r') as f:
                data = yaml.safe_load(f)
                
                # 校验YAML内容
                if data is None:
                    self.get_logger().error("YAML文件内容为空")
                    self.destroy_node()
                    sys.exit(1)
                if 'labels' not in data:
                    self.get_logger().error("YAML文件缺少 'labels' 字段")
                    self.destroy_node()
                    sys.exit(1)
                
                # 解析标签数据
                self.markers = []
                for idx, label in enumerate(data['labels']):
                    # 提取坐标参数（处理默认值）
                    x = float(label['x'])
                    y = float(label['y'])
                    z = float(label.get('z', 0.0))  # z默认0.0
                    w = float(label.get('w', 1.0))  # 字体大小默认1.0
                    
                    # 创建Marker消息
                    marker = Marker()
                    marker.header.frame_id = "map"
                    marker.type = Marker.TEXT_VIEW_FACING
                    marker.action = Marker.ADD
                    marker.ns = "semantic_labels"
                    marker.id = idx
                    marker.text = label['name']
                    marker.pose.position = Point(x=x, y=y, z=z)
                    marker.scale.z = w  # 控制字体大小
                    
                    # 设置颜色（白色不透明）
                    marker.color.r = 1.0
                    marker.color.g = 1.0
                    marker.color.b = 1.0
                    marker.color.a = 1.0
                    
                    self.markers.append(marker)
                
                self.get_logger().info(f"成功加载 {len(self.markers)} 个语义标签")
                self.timer = self.create_timer(1.0, self.publish_markers)
                
        except FileNotFoundError:
            self.get_logger().error(f"YAML文件未找到: {yaml_path}")
            self.destroy_node()
            sys.exit(1)
        except yaml.YAMLError as e:
            self.get_logger().error(f"YAML格式错误: {str(e)}")
            self.destroy_node()
            sys.exit(1)
        except KeyError as e:
            self.get_logger().error(f"缺少必要字段: {str(e)}")
            self.destroy_node()
            sys.exit(1)
        except Exception as e:
            self.get_logger().error(f"未知错误: {str(e)}")
            self.destroy_node()
            sys.exit(1)

    def publish_markers(self):
        """发布所有标签到ROS2话题"""
        timestamp = self.get_clock().now().to_msg()
        for marker in self.markers:
            marker.header.stamp = timestamp
            self.publisher.publish(marker)
        # 使用正确的节流参数名（关键修正点）
        self.get_logger().info("已发布语义标记", throttle_duration_sec=1)

def main(args=None):
    rclpy.init(args=args)
    try:
        node = SemanticLabelPublisher()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()