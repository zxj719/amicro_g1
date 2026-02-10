"""
Offline score launch: replay bag and run score_vector_node.

Typical usage:
  ros2 launch g1_slam_algorithm g1_score_from_bag.launch.py \
    bag_path:=/home/$USER/g1_rosbags/score_topics_YYYYMMDD_HHMMSS
"""

import os

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    LogInfo,
    RegisterEventHandler,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bag_path = LaunchConfiguration("bag_path")
    play_bag = LaunchConfiguration("play_bag")
    bag_rate = LaunchConfiguration("bag_rate")
    bag_start_delay_sec = LaunchConfiguration("bag_start_delay_sec")
    use_sim_time = LaunchConfiguration("use_sim_time")

    score_output_dir = LaunchConfiguration("score_output_dir")
    score_scene_id = LaunchConfiguration("score_scene_id")
    score_run_id = LaunchConfiguration("score_run_id")

    declare_bag_path_cmd = DeclareLaunchArgument(
        "bag_path",
        default_value=os.path.join(os.path.expanduser("~"), "g1_rosbags", "score_topics_latest"),
        description="Path to rosbag directory for replay",
    )

    declare_play_bag_cmd = DeclareLaunchArgument(
        "play_bag",
        default_value="true",
        description="Replay bag automatically if true",
    )

    declare_bag_rate_cmd = DeclareLaunchArgument(
        "bag_rate",
        default_value="1.0",
        description="Playback rate for ros2 bag play",
    )

    declare_bag_start_delay_cmd = DeclareLaunchArgument(
        "bag_start_delay_sec",
        default_value="2.0",
        description="Delay before starting bag playback (let subscribers connect)",
    )

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        "use_sim_time",
        default_value="true",
        description="Use simulation time for score node (true for bag replay)",
    )

    declare_score_output_dir_cmd = DeclareLaunchArgument(
        "score_output_dir",
        default_value=os.path.join(os.path.expanduser("~"), "g1_scores"),
        description="Directory to store score vector output files",
    )

    declare_score_scene_id_cmd = DeclareLaunchArgument(
        "score_scene_id",
        default_value="SCENE_001",
        description="Scene identifier for score report",
    )

    declare_score_run_id_cmd = DeclareLaunchArgument(
        "score_run_id",
        default_value="",
        description="Run identifier for score report, empty means auto timestamp",
    )

    score_vector_node = Node(
        package="g1_slam_algorithm",
        executable="score_vector_node",
        name="score_vector_node",
        parameters=[
            {
                "use_sim_time": use_sim_time,
                "output_dir": score_output_dir,
                "scene_id": score_scene_id,
                "run_id": score_run_id,
            }
        ],
        output="screen",
    )

    bag_info = LogInfo(
        condition=IfCondition(play_bag),
        msg=["[score_from_bag] Replay bag: ", bag_path, " | rate=", bag_rate],
    )

    bag_play_cmd = ExecuteProcess(
        condition=IfCondition(play_bag),
        cmd=["ros2", "bag", "play", bag_path, "--clock", "--rate", bag_rate],
        output="screen",
        name="score_bag_play",
    )

    delayed_bag_play = TimerAction(
        period=bag_start_delay_sec,
        actions=[bag_info, bag_play_cmd],
    )

    # End the whole launch when bag playback exits so score_vector_node can flush outputs.
    shutdown_on_bag_exit = RegisterEventHandler(
        OnProcessExit(
            target_action=bag_play_cmd,
            on_exit=[
                LogInfo(msg="[score_from_bag] Bag replay finished, shutting down."),
                EmitEvent(event=Shutdown(reason="bag replay finished")),
            ],
        )
    )

    return LaunchDescription(
        [
            declare_bag_path_cmd,
            declare_play_bag_cmd,
            declare_bag_rate_cmd,
            declare_bag_start_delay_cmd,
            declare_use_sim_time_cmd,
            declare_score_output_dir_cmd,
            declare_score_scene_id_cmd,
            declare_score_run_id_cmd,
            score_vector_node,
            delayed_bag_play,
            shutdown_on_bag_exit,
        ]
    )
