"""
G1 autonomous exploration runtime launch.

This launch intentionally excludes rosbag recording and score collection.
Use the dedicated launch files below for evaluation:
- g1_score_record.launch.py
- g1_score_from_bag.launch.py
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    # ==================== Parameters ====================
    use_sim_time = LaunchConfiguration("use_sim_time")
    slam_params_file = LaunchConfiguration("slam_params_file")
    nav2_params_file = LaunchConfiguration("nav2_params_file")
    explore_params_file = LaunchConfiguration("explore_params_file")

    slam_pkg_dir = get_package_share_directory("g1_slam_algorithm")
    g1_sim_dir = get_package_share_directory("g1_sim")
    lidar_processing_dir = get_package_share_directory("g1_lidar_processing")
    nav2_bringup_dir = get_package_share_directory("nav2_bringup")

    try:
        g1_nav_dir = get_package_share_directory("g1_nav")
        default_nav2_params = os.path.join(g1_nav_dir, "config", "nav2_params_2d.yaml")
    except Exception:
        default_nav2_params = os.path.join(slam_pkg_dir, "config", "nav2_explore_params.yaml")

    # ==================== Declare Arguments ====================
    declare_use_sim_time_cmd = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Use simulation clock if true",
    )

    declare_slam_params_file_cmd = DeclareLaunchArgument(
        "slam_params_file",
        default_value=os.path.join(slam_pkg_dir, "config", "mapper_params_online_async.yaml"),
        description="Full path to the SLAM parameters file",
    )

    declare_nav2_params_file_cmd = DeclareLaunchArgument(
        "nav2_params_file",
        default_value=default_nav2_params,
        description="Full path to the Nav2 parameters file",
    )

    declare_explore_params_file_cmd = DeclareLaunchArgument(
        "explore_params_file",
        default_value=os.path.join(slam_pkg_dir, "config", "explore_lite_params.yaml"),
        description="Full path to the explore_lite parameters file",
    )

    safety_warning = LogInfo(
        msg=(
            "\n"
            + "=" * 60
            + "\n"
            + "  G1 AUTONOMOUS EXPLORATION - SAFETY WARNING\n"
            + "  - Ensure G1 is STANDING before continuing\n"
            + "  - Keep emergency stop ready (Ctrl+C)\n"
            + "  - Monitor robot continuously\n"
            + "  - Recording/scoring are split into dedicated launch files\n"
            + "=" * 60
            + "\n"
        )
    )

    # ==================== Stage 1: Basic Nodes ====================
    domain_bridge_node = ExecuteProcess(
        cmd=[
            "ros2",
            "run",
            "domain_bridge",
            "domain_bridge",
            PathJoinSubstitution(
                [FindPackageShare("domain_bridge"), "examples", "example_bridge_config.yaml"]
            ),
        ],
        output="screen",
    )

    motion_to_tf_node = Node(
        package="g1_slam_algorithm",
        executable="motion_to_tf",
        name="motion_to_tf",
        parameters=[{"use_sim_time": use_sim_time}],
        output="screen",
    )

    urdf_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(g1_sim_dir, "launch", "g1_urdf2tf.launch.py")])
    )

    livox_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [os.path.join(get_package_share_directory("livox_ros_driver2"), "launch_ROS2/rviz_MID360_launch.py")]
        )
    )

    lidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [os.path.join(lidar_processing_dir, "launch", "cloud_to_scan.launch.py")]
        )
    )

    # ==================== Stage 2: SLAM ====================
    slam_toolbox_node = Node(
        parameters=[slam_params_file, {"use_sim_time": use_sim_time}],
        package="slam_toolbox",
        executable="async_slam_toolbox_node",
        name="slam_toolbox",
        output="screen",
    )

    # ==================== Stage 3: Visualization ====================
    rviz_file = os.path.join(slam_pkg_dir, "rviz", "g1_slam.rviz")
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", rviz_file],
        parameters=[{"use_sim_time": use_sim_time}],
        output="screen",
    )

    trajectory_visualizer = Node(
        package="g1_slam_algorithm",
        executable="trajectory_visualizer",
        name="trajectory_visualizer",
        output="screen",
    )

    # ==================== Stage 4: Nav2 ====================
    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_bringup_dir, "launch", "navigation_launch.py")),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "params_file": nav2_params_file,
            "autostart": "true",
        }.items(),
    )

    # ==================== Stage 5: Motion + Explore ====================
    g1_move_node = Node(
        package="g1_cmd",
        executable="g1_move",
        name="g1_move",
        output="screen",
    )

    explore_node = Node(
        package="explore_lite",
        executable="explore",
        name="explore",
        parameters=[explore_params_file, {"use_sim_time": use_sim_time}],
        remappings=[("/tf", "tf"), ("/tf_static", "tf_static")],
        output="screen",
    )

    return LaunchDescription(
        [
            safety_warning,
            declare_use_sim_time_cmd,
            declare_slam_params_file_cmd,
            declare_nav2_params_file_cmd,
            declare_explore_params_file_cmd,
            domain_bridge_node,
            motion_to_tf_node,
            urdf_launch,
            livox_launch,
            lidar_launch,
            # Delay settings tuned for stability:
            # scan pipeline ~3s ready, then SLAM first, Nav2 later.
            TimerAction(period=5.0, actions=[slam_toolbox_node]),
            TimerAction(period=6.0, actions=[rviz_node, trajectory_visualizer]),
            TimerAction(period=12.0, actions=[nav2_launch]),
            TimerAction(period=16.0, actions=[g1_move_node]),
            TimerAction(period=22.0, actions=[explore_node]),
        ]
    )
