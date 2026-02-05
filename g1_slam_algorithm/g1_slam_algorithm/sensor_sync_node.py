#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo, LaserScan, PointCloud2, Imu, CompressedImage
from message_filters import TimeSynchronizer, ApproximateTimeSynchronizer, Subscriber
from cv_bridge import CvBridge
import cv2

class SensorSyncNode(Node):
    def __init__(self):
        super().__init__('sensor_sync_node')
        
        # 创建CV桥接器
        self.bridge = CvBridge()
        
        # 创建各传感器的订阅器（注意：实际使用时请确认这些话题名称与你的系统匹配）
        self.rgb_sub = Subscriber(self, Image, '/camera/color/image_raw')
        self.depth_sub = Subscriber(self, Image, '/camera/depth/image_rect_raw')
        self.rgb_compressed_sub = Subscriber(self, CompressedImage, '/rgb/image/compressed')
        self.depth_compressed_sub = Subscriber(self, CompressedImage, '/depth/image/compressed')
        self.camera_info_sub = Subscriber(self, CameraInfo, '/camera/color/camera_info')
        self.pointcloud_sub = Subscriber(self, PointCloud2, '/livox/lidar')
        self.imu_sub = Subscriber(self, Imu, '/livox/imu')

        # 严格时间同步器（要求所有消息时间戳完全一致）
        # 注意：这里订阅器的顺序必须与回调函数的参数顺序完全一致！
        self.ts = TimeSynchronizer(
            [self.rgb_sub, 
             self.depth_sub,
             self.rgb_compressed_sub,
             self.depth_compressed_sub,
             self.camera_info_sub,
             self.pointcloud_sub,
             self.imu_sub],
            queue_size=10
        )

        # 或者使用宽松时间同步器（允许0.1秒的时间误差）
        # self.ts = ApproximateTimeSynchronizer(
        #     [self.rgb_sub, 
        #      self.depth_sub,
        #      self.rgb_compressed_sub,
        #      self.depth_compressed_sub,
        #      self.camera_info_sub,
        #      self.pointcloud_sub,
        #      self.imu_sub],
        #     queue_size=10,
        #     slop=0.1  # 允许的时间误差（秒）
        # )

        self.ts.registerCallback(self.sync_callback)
        
        # 创建同步后的发布器
        self.rgb_pub = self.create_publisher(Image, 'sync/rgb/image', 10)
        self.depth_pub = self.create_publisher(Image, 'sync/depth/image', 10)
        self.rgb_compressed_pub = self.create_publisher(CompressedImage, 'sync/rgb/image/compressed', 10)
        self.depth_compressed_pub = self.create_publisher(CompressedImage, 'sync/depth/image/compressed', 10)
        self.camera_info_pub = self.create_publisher(CameraInfo, 'sync/rgb/camera_info', 10)
        self.pointcloud_pub = self.create_publisher(PointCloud2, 'sync/points', 10)
        self.imu_pub = self.create_publisher(Imu, 'sync/imu', 10)
        
        self.get_logger().info('传感器同步节点已启动，等待数据...')

    def sync_callback(self, rgb_msg, depth_msg, rgb_compressed_msg, depth_compressed_msg,
                    camera_info_msg, pointcloud_msg, imu_msg):
        """
        处理同步后的传感器数据
        参数顺序必须与TimeSynchronizer中订阅器的顺序完全一致！
        """
        try:
            # 获取当前ROS时间作为新的时间戳
            current_time = self.get_clock().now().to_msg()
            
            # 为所有消息更新统一的时间戳
            for msg in [rgb_msg, depth_msg, rgb_compressed_msg, depth_compressed_msg,
                       camera_info_msg, pointcloud_msg, imu_msg]:
                msg.header.stamp = current_time
            
            # 发布所有同步后的消息
            self.rgb_pub.publish(rgb_msg)
            self.depth_pub.publish(depth_msg)
            self.rgb_compressed_pub.publish(rgb_compressed_msg)
            self.depth_compressed_pub.publish(depth_compressed_msg)
            self.camera_info_pub.publish(camera_info_msg)
            self.pointcloud_pub.publish(pointcloud_msg)
            self.imu_pub.publish(imu_msg)
            
            # 限频打印日志（每秒最多1次）
            self.get_logger().info('成功发布一组同步传感器数据', throttle_duration_sec=1.0)
            
        except Exception as e:
            self.get_logger().error(f'处理同步数据时出错: {str(e)}')

def main(args=None):
    rclpy.init(args=args)
    node = SensorSyncNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()