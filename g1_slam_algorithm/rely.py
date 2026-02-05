#!/usr/bin/env python3

import os
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from unitree_go.msg import SportModeState

class TopicForwarder:
    def __init__(self):
        # 配置 QoS（确保跨域可靠传输）
        self.qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            depth=10
        )

        # Subscriber (DOMAIN 0)
        os.environ['ROS_DOMAIN_ID'] = '0'
        rclpy.init()
        self.node_sub = Node('topic_forwarder_sub')
        self.sub = self.node_sub.create_subscription(
            SportModeState,
            '/odommodestate',
            self.callback,
            self.qos
        )

        # Publisher (DOMAIN 1)
        os.environ['ROS_DOMAIN_ID'] = '1'
        self.node_pub = Node('topic_forwarder_pub')
        self.pub = self.node_pub.create_publisher(
            SportModeState,
            '/odommodestate',
            self.qos
        )

        self.node_sub.get_logger().info("Topic forwarder initialized")

    def callback(self, msg):
        self.node_sub.get_logger().info("Forwarding message to DOMAIN 1")
        self.pub.publish(msg)

def main():
    forwarder = TopicForwarder()
    executor_sub = rclpy.executors.SingleThreadedExecutor()
    executor_sub.add_node(forwarder.node_sub)

    executor_pub = rclpy.executors.SingleThreadedExecutor()
    executor_pub.add_node(forwarder.node_pub)

    try:
        while rclpy.ok():
            executor_sub.spin_once(timeout_sec=0.1)
            executor_pub.spin_once(timeout_sec=0.1)
    except KeyboardInterrupt:
        pass

    forwarder.node_sub.destroy_node()
    forwarder.node_pub.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()