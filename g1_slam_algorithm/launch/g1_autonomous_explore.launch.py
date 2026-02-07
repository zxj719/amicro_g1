"""
G1 Autonomous Exploration Launch File (ROS2 Foxy Compatible)

This launch file integrates:
- SLAM Toolbox for mapping
- Nav2 navigation stack (via nav2_bringup)
- Explore Lite for autonomous exploration
- G1 motion control interface (g1_cmd/g1_move)
- Rosbag recording for debugging

SAFETY NOTES:
- Ensure G1 is in standing position before launching
- Test in open environment first
- Monitor robot status continuously
- Be ready to emergency stop (kill this process)

Usage:
    ros2 launch g1_slam_algorithm g1_autonomous_explore.launch.py

    # Disable rosbag recording:
    ros2 launch g1_slam_algorithm g1_autonomous_explore.launch.py record_bag:=false

    # Custom bag output directory:
    ros2 launch g1_slam_algorithm g1_autonomous_explore.launch.py bag_path:=/path/to/bags
"""

import os
from datetime import datetime
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
    ExecuteProcess,
    LogInfo,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # ==================== Parameters ====================
    use_sim_time = LaunchConfiguration('use_sim_time')
    slam_params_file = LaunchConfiguration('slam_params_file')
    nav2_params_file = LaunchConfiguration('nav2_params_file')
    explore_params_file = LaunchConfiguration('explore_params_file')
    record_bag = LaunchConfiguration('record_bag')
    bag_path = LaunchConfiguration('bag_path')
    enable_scoring = LaunchConfiguration('enable_scoring')
    enable_system_metrics = LaunchConfiguration('enable_system_metrics')
    score_output_dir = LaunchConfiguration('score_output_dir')
    score_scene_id = LaunchConfiguration('score_scene_id')
    score_run_id = LaunchConfiguration('score_run_id')

    # Get package directories
    slam_pkg_dir = get_package_share_directory("g1_slam_algorithm")
    explore_pkg_dir = get_package_share_directory("explore_lite")
    g1_sim_dir = get_package_share_directory('g1_sim')
    lidar_processing_dir = get_package_share_directory('g1_lidar_processing')
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')

    # Default rosbag output directory with timestamp
    default_bag_path = os.path.join(
        os.path.expanduser('~'),
        'g1_rosbags',
        f'explore_{datetime.now().strftime("%Y%m%d_%H%M%S")}'
    )

    # Try to get g1_nav package, fallback to g1_slam_algorithm config
    try:
        g1_nav_dir = get_package_share_directory('g1_nav')
        default_nav2_params = os.path.join(g1_nav_dir, 'config', 'nav2_params_2d.yaml')
    except Exception:
        # Fallback if g1_nav is not built
        default_nav2_params = os.path.join(slam_pkg_dir, 'config', 'nav2_explore_params.yaml')

    # ==================== Declare Arguments ====================
    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation clock if true'
    )

    declare_slam_params_file_cmd = DeclareLaunchArgument(
        'slam_params_file',
        default_value=os.path.join(slam_pkg_dir, 'config', 'mapper_params_online_async.yaml'),
        description='Full path to the SLAM parameters file'
    )

    declare_nav2_params_file_cmd = DeclareLaunchArgument(
        'nav2_params_file',
        default_value=default_nav2_params,
        description='Full path to the Nav2 parameters file'
    )

    declare_explore_params_file_cmd = DeclareLaunchArgument(
        'explore_params_file',
        default_value=os.path.join(slam_pkg_dir, 'config', 'explore_lite_params.yaml'),
        description='Full path to the explore_lite parameters file'
    )

    declare_record_bag_cmd = DeclareLaunchArgument(
        'record_bag',
        default_value='true',
        description='Whether to record rosbag for debugging'
    )

    declare_bag_path_cmd = DeclareLaunchArgument(
        'bag_path',
        default_value=default_bag_path,
        description='Output path for rosbag recording'
    )

    declare_enable_scoring_cmd = DeclareLaunchArgument(
        'enable_scoring',
        default_value='true',
        description='Enable online vector scoring and final report output'
    )

    declare_enable_system_metrics_cmd = DeclareLaunchArgument(
        'enable_system_metrics',
        default_value='true',
        description='Enable host CPU/memory metrics publisher'
    )

    declare_score_output_dir_cmd = DeclareLaunchArgument(
        'score_output_dir',
        default_value=os.path.join(os.path.expanduser('~'), 'g1_scores'),
        description='Directory to store score vector output files'
    )

    declare_score_scene_id_cmd = DeclareLaunchArgument(
        'score_scene_id',
        default_value='SCENE_001',
        description='Scene identifier for score report'
    )

    declare_score_run_id_cmd = DeclareLaunchArgument(
        'score_run_id',
        default_value='',
        description='Run identifier for score report, empty means auto timestamp'
    )

    # ==================== Safety Warning ====================
    safety_warning = LogInfo(
        msg='\n' + '='*60 + '\n'
            '  G1 AUTONOMOUS EXPLORATION - SAFETY WARNING\n'
            '  - Ensure G1 is STANDING before continuing\n'
            '  - Keep emergency stop ready (Ctrl+C)\n'
            '  - Monitor robot continuously\n'
            '='*60 + '\n'
    )

    # ==================== Stage 1: Basic Nodes (Immediate) ====================

    # Domain Bridge for cross-domain communication
    domain_bridge_node = ExecuteProcess(
        cmd=[
            'ros2', 'run', 'domain_bridge', 'domain_bridge',
            PathJoinSubstitution([
                FindPackageShare('domain_bridge'),
                'examples',
                'example_bridge_config.yaml'
            ])
        ],
        output='screen'
    )

    # TF publisher (odom -> base)
    motion_to_tf_node = Node(
        package='g1_slam_algorithm',
        executable='motion_to_tf',
        name='motion_to_tf',
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
    )

    system_metrics_node = Node(
        package='g1_slam_algorithm',
        executable='system_metrics_node',
        name='system_metrics_node',
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(enable_system_metrics),
        output='screen',
    )

    score_vector_node = Node(
        package='g1_slam_algorithm',
        executable='score_vector_node',
        name='score_vector_node',
        parameters=[{
            'use_sim_time': use_sim_time,
            'output_dir': score_output_dir,
            'scene_id': score_scene_id,
            'run_id': score_run_id,
        }],
        condition=IfCondition(enable_scoring),
        output='screen',
    )

    # URDF publisher
    urdf_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(g1_sim_dir, 'launch', 'g1_urdf2tf.launch.py')
        ])
    )

    # Point cloud to laser scan
    lidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(lidar_processing_dir, 'launch', 'cloud_to_scan.launch.py')
        ])
    )

    # Livox driver
    livox_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(
                get_package_share_directory('livox_ros_driver2'),
                'launch_ROS2/rviz_MID360_launch.py'
            )
        ])
    )

    # ==================== Stage 2: SLAM (Delay 2s) ====================

    slam_toolbox_node = Node(
        parameters=[
            slam_params_file,
            {'use_sim_time': use_sim_time}
        ],
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
    )

    # ==================== Stage 3: Nav2 Navigation Stack (Delay 5s) ====================
    # Using standard nav2_bringup to match existing navigation interface

    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, 'launch', 'navigation_launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file': nav2_params_file,
            'autostart': 'true'
        }.items()
    )

    # ==================== Stage 4: G1 Motion Control (Delay 8s) ====================
    # Using g1_cmd/g1_move to match existing navigation interface

    g1_move_node = Node(
        package='g1_cmd',
        executable='g1_move',
        name='g1_move',
        output='screen',
    )

    # ==================== Stage 5: Explore Lite (Delay 15s) ====================
    # Extended delay to ensure Nav2 is fully ready

    explore_node = Node(
        package='explore_lite',
        name='explore',
        executable='explore',
        parameters=[explore_params_file, {'use_sim_time': use_sim_time}],
        output='screen',
        remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
    )

    # ==================== Visualization (Delay 3s) ====================

    rviz_file = os.path.join(slam_pkg_dir, 'rviz', 'g1_slam.rviz')
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_file],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen'
    )

    trajectory_visualizer = Node(
        package='g1_slam_algorithm',
        executable='trajectory_visualizer',
        name='trajectory_visualizer',
        output='screen',
    )

    # ==================== Rosbag Recording (Delay 3s) ====================
    # Topics for debugging and replay:
    # - Core sensor data: /scan, /odom, /tf, /tf_static
    # - SLAM output: /map, /map_metadata
    # - Navigation: /cmd_vel, /goal_pose, /plan, action status/feedback
    # - Costmaps: /local_costmap/costmap, /global_costmap/costmap
    # - Frontier Explorer: /explore/frontiers, exploration_status
    # - G1 specific: odommodestate (G1 motion state)
    # - Debug: /rosout (all node logs), /diagnostics, lifecycle events

    rosbag_topics = [
        # ===== Core sensor & TF (required for replay) =====
        '/scan',
        '/odom',
        '/tf',
        '/tf_static',

        # ===== SLAM output =====
        '/map',
        '/map_metadata',
        '/map_updates',
        '/slam_toolbox/feedback',

        # ===== Navigation commands =====
        '/cmd_vel',
        '/goal_pose',
        '/plan',

        # ===== Navigation Action status (for debugging timing issues) =====
        '/navigate_to_pose/_action/status',
        '/navigate_to_pose/_action/feedback',
        '/navigate_to_pose/_action/result',

        # ===== Costmaps =====
        '/local_costmap/costmap',
        '/global_costmap/costmap',
        '/local_costmap/costmap_updates',
        '/global_costmap/costmap_updates',

    # ===== Explore Lite =====
        '/explore/frontiers',
        '/exploration_status',       # Exploration state and info

        # ===== G1 specific =====
        'odommodestate',             # G1 motion mode state (SportModeState)

        # ===== Debug & Diagnostics (critical for timestamp issues) =====
        '/rosout',                   # All node logs (INFO/WARN/ERROR)
        '/diagnostics',              # System diagnostics
        '/diagnostics_agg',          # Aggregated diagnostics
        '/g1_tf_diagnostics',        # G1 TF timestamp diagnostics (custom)
        '/g1_system_metrics',        # Host CPU/memory diagnostics for scoring
        '/g1_debug_info',            # G1 debug info string (custom)

        # ===== Lifecycle events (Nav2 node state changes) =====
        '/lifecycle_manager_navigation/transition_event',

        # ===== Clock (if using sim_time) =====
        '/clock',

        # ===== Joint states (robot state for replay) =====
        '/joint_states',
    ]

    rosbag_record_cmd = ExecuteProcess(
        condition=IfCondition(record_bag),
        cmd=['ros2', 'bag', 'record', '-o', bag_path] + rosbag_topics,
        output='screen',
        name='rosbag_record',
    )

    rosbag_info = LogInfo(
        condition=IfCondition(record_bag),
        msg=['Rosbag recording to: ', bag_path]
    )

    score_info = LogInfo(
        condition=IfCondition(enable_scoring),
        msg=['Score vector output dir: ', score_output_dir]
    )

    # ==================== Build Launch Description ====================

    return LaunchDescription([
        # Safety warning first
        safety_warning,

        # Declare arguments
        declare_use_sim_time_cmd,
        declare_slam_params_file_cmd,
        declare_nav2_params_file_cmd,
        declare_explore_params_file_cmd,
        declare_record_bag_cmd,
        declare_bag_path_cmd,
        declare_enable_scoring_cmd,
        declare_enable_system_metrics_cmd,
        declare_score_output_dir_cmd,
        declare_score_scene_id_cmd,
        declare_score_run_id_cmd,

        # Stage 1: Basic nodes (immediate)
        domain_bridge_node,
        motion_to_tf_node,
        system_metrics_node,
        score_vector_node,
        score_info,
        urdf_launch,
        livox_launch,
        lidar_launch,

        # Stage 2: SLAM (delay 2s)
        TimerAction(
            period=2.0,
            actions=[slam_toolbox_node]
        ),

        # Stage 3: Visualization (delay 3s)
        TimerAction(
            period=3.0,
            actions=[rviz_node, trajectory_visualizer]
        ),

        # Stage 3.5: Rosbag recording (delay 4s, after sensors ready)
        TimerAction(
            period=4.0,
            actions=[rosbag_info, rosbag_record_cmd]
        ),

        # Stage 4: Nav2 navigation stack (delay 5s)
        # Using nav2_bringup/navigation_launch.py for standard Nav2 interface
        TimerAction(
            period=5.0,
            actions=[nav2_launch]
        ),

        # Stage 5: G1 motion control (delay 10s)
        # Delayed to ensure Nav2 lifecycle is ready
        TimerAction(
            period=10.0,
            actions=[g1_move_node]
        ),

        # Stage 6: Frontier Explorer (delay 15s)
        # Start exploration only after everything else is ready
        TimerAction(
            period=15.0,
            actions=[explore_node]
        ),
    ])
