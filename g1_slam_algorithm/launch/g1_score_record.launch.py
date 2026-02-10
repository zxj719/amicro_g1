"""
Record minimal high-value topics for offline score evaluation.

This launch is separated from the runtime autonomy launch to avoid
early-stage resource contention.
"""

import os
from datetime import datetime

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    start_after_sec = LaunchConfiguration("start_after_sec")
    bag_path = LaunchConfiguration("bag_path")
    use_sim_time = LaunchConfiguration("use_sim_time")
    enable_system_metrics = LaunchConfiguration("enable_system_metrics")

    default_bag_path = os.path.join(
        os.path.expanduser("~"),
        "g1_rosbags",
        f"score_topics_{datetime.now().strftime('%Y%m%d_%H%M%S')}",
    )

    declare_start_after_sec_cmd = DeclareLaunchArgument(
        "start_after_sec",
        default_value="20.0",
        description="Seconds to wait before starting rosbag record",
    )

    declare_bag_path_cmd = DeclareLaunchArgument(
        "bag_path",
        default_value=default_bag_path,
        description="Output path for rosbag recording",
    )

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Use simulation clock for metrics node if true",
    )

    declare_enable_system_metrics_cmd = DeclareLaunchArgument(
        "enable_system_metrics",
        default_value="true",
        description="Run system_metrics_node to publish /g1_system_metrics during recording",
    )

    # Keep only score-critical topics by default to reduce IO/CPU pressure.
    score_topics = [
        "/map",
        "/map_updates",
        "/tf",
        "/tf_static",
        "/odom",
        "/scan",
        "/cmd_vel",
        "/plan",
        "/navigate_to_pose/_action/status",
        "/explore/frontiers",
        "/g1_tf_diagnostics",
        "/g1_system_metrics",
    ]

    record_info = LogInfo(
        msg=["[score_record] Start rosbag after ", start_after_sec, " s, output: ", bag_path]
    )

    rosbag_record_cmd = ExecuteProcess(
        cmd=["ros2", "bag", "record", "-o", bag_path] + score_topics,
        output="screen",
        name="rosbag_record_score_topics",
    )

    system_metrics_node = Node(
        package="g1_slam_algorithm",
        executable="system_metrics_node",
        name="system_metrics_node",
        parameters=[{"use_sim_time": use_sim_time}],
        condition=IfCondition(enable_system_metrics),
        output="screen",
    )

    delayed_record = TimerAction(
        period=start_after_sec,
        actions=[record_info, rosbag_record_cmd],
    )

    return LaunchDescription(
        [
            declare_start_after_sec_cmd,
            declare_bag_path_cmd,
            declare_use_sim_time_cmd,
            declare_enable_system_metrics_cmd,
            system_metrics_node,
            delayed_record,
        ]
    )
