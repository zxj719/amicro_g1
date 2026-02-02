import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from launch_ros.substitutions import FindPackageShare

from launch.actions import TimerAction




def generate_launch_description():
    # 输入参数声明
    slam_params_file = LaunchConfiguration('slam_params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    #map_yaml_file = LaunchConfiguration('map')
    # 获取launch文件和定义地址
    bringup_dir = get_package_share_directory("g1_slam_algorithm")
    #bringup_map = get_package_share_directory("g1_nav")

    # 是否使用仿真时间（根据实际场景切换，真实机器人设为 False）
    use_sim_time = False


    # 获取rviz配置文件路径
    rviz_file = os.path.join(
        bringup_dir,
        'rviz',
        'g1_slam.rviz'
    )

    # 声明slam-toolbox启动时，参数文件的默认地址
    declare_slam_params_file_cmd = DeclareLaunchArgument(
        'slam_params_file',
        default_value=os.path.join(
            bringup_dir, 'config', 'mapper_params_online_async.yaml'),                
        description='Full path to the slam parameters file to use for the slam_toolbox node'
    )
    
    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',  # 小写false更符合ROS2习惯
        description='Use simulation (Gazebo) clock if true'
    )

    # # 声明地图文件路径参数
    # declare_map_cmd = DeclareLaunchArgument(
    #     'map',
    #     default_value=os.path.join(bringup_map, 'maps', 'map.yaml'),  
    #     description='Full path to map yaml file to load'
    # )    

    # ==================== 传感器与处理节点 ====================

    # Livox转换节点
    # livox_converter_node = Node(
    #     package='livox_to_pointcloud2',
    #     executable='livox_to_pointcloud2_node',
    #     name='livox_converter',
    #     output='screen'
    # )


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
    
    # 使用自定义odom进行tf关系发布
    start_cus_tftree_node = Node(
        package='g1_slam_algorithm',
        executable='motion_to_tf',
        name='motion_to_tf',
        output='screen',
    )
    
    # SLAM工具箱节点
    start_async_slam_toolbox_node = Node(
        parameters=[
            slam_params_file,
            
            {'use_sim_time': use_sim_time}
        ],
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        # async_slam_toolbox_node  localization_slam_toolbox_node
        name='slam_toolbox',
        output='screen',
        # remappings=[('/map', '/map_slamtoolbox_g1')]
    )
        # URDF发布
    g1_sim_dir = get_package_share_directory('g1_sim')
    start_urdf_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(g1_sim_dir, 'launch', 'g1_urdf2tf.launch.py')
        ])
    )

    
    # 激光处理节点
    lidar_processing_dir = get_package_share_directory('g1_lidar_processing')
    start_lidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(lidar_processing_dir, 'launch', 'cloud_to_scan.launch.py')
        ])
    )


    # RViz2节点
    start_rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_file],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen'
    )

    # 运动轨迹显示节点
    start_traject_node = Node(
        package='g1_slam_algorithm',
        executable='trajectory_visualizer',
        name='trajectory_visualizer',
        output='screen',
    )

    # Livox驱动节点
    launch_livox = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(
                get_package_share_directory('livox_ros_driver2'),
                'launch_ROS2/rviz_MID360_launch.py'
            )
        ])
    )




    return LaunchDescription([
        declare_slam_params_file_cmd,
        declare_use_sim_time_cmd,
        #declare_map_cmd,
        domain_bridge_node,
  
        # 硬件接口
        
        # livox_converter_node,
        start_urdf_launch,  # 启动URDF发布
          # 启动激光处理
        
        start_cus_tftree_node,

        start_async_slam_toolbox_node,

        
        start_rviz_node,
       
        # lidar_loc_node,
        start_traject_node,
        launch_livox,
        start_lidar_launch
        #
    ])





