import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from launch_ros.substitutions import FindPackageShare



def generate_launch_description():
    # 输入参数声明
    use_sim_time = LaunchConfiguration('use_sim_time')
    config_path = LaunchConfiguration('config_path')
    config_file = LaunchConfiguration('config_file')
    # 获取launch文件和定义地址
    bringup_dir = get_package_share_directory("g1_slam_algorithm")

    # 获取rviz配置文件路径
    rviz_file = os.path.join(
        bringup_dir,
        'rviz',
        'g1_slam.rviz'
    ) 

    # 声明 Fast LIO 配置参数
    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation clock'
    )

    declare_config_path_cmd = DeclareLaunchArgument(
    'config_path',
    # 指向你的 mid360.yaml 实际所在的 config 目录
    default_value=os.path.join(get_package_share_directory('fast_lio'), 'config'),
    description='Fast LIO config path'
    )

    declare_config_file_cmd = DeclareLaunchArgument(
        'config_file',
        default_value='mid360.yaml',  # 适配 MID360 雷达
        description='Fast LIO config file'
    )
    

    # ==================== 传感器与处理节点 ====================
    # Livox驱动节点
    launch_livox = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(
                get_package_share_directory('livox_ros_driver2'),
                'launch_ROS2/msg_MID360_launch.py'
            )
        ])
    )

    # Livox转换节点，转换为 ROS 2 标准的 sensor_msgs/PointCloud2 消息
    livox_converter_node = Node(
        package='livox_to_pointcloud2',
        executable='livox_to_pointcloud2_node',
        name='livox_converter',
        output='screen'
    )

    #通过 domain_bridge 工具在不同 ROS 2 域（Domain）之间桥接话题 / 服务
    #将 ROS 2 域 0 中发布的 odommodestate 话题（类型为 unitree_go/msg/SportModeState），
    #通过可靠传输方式（确保不丢包）桥接到域 1，并设置消息缓存队列长度为 10，将 Unitree 机器人的运动状态从一个域共享到另一个域的场景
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
    
 
   # Fast LIO 建图节点
    fast_lio_node = Node(
        package='fast_lio',
        executable='fastlio_mapping',
        parameters=[
            PathJoinSubstitution([LaunchConfiguration('config_path'), LaunchConfiguration('config_file')]),
            {'use_sim_time': LaunchConfiguration('use_sim_time')},
            {'tf_cache_time': 2.0}  # 新增：TF 缓存时间设为 2 秒（默认1秒，放宽容错）
        ],
        output='screen'
    )
    # 激光点云处理节点
    lidar_processing_dir = get_package_share_directory('g1_lidar_processing')
    start_lidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(lidar_processing_dir, 'launch', 'cloud_to_scan.launch.py')
        ])
    )

    # URDF及对应的TF变换 发布
    g1_sim_dir = get_package_share_directory('g1_sim')
    start_urdf_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(g1_sim_dir, 'launch', 'g1_urdf2tf.launch.py')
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

    return LaunchDescription([
        
        declare_use_sim_time_cmd,
        declare_config_path_cmd,
        declare_config_file_cmd,
        domain_bridge_node,
  
        # 硬件接口
        launch_livox,
        livox_converter_node,
        start_lidar_launch,  # 启动激光处理
        start_urdf_launch,   # 启动URDF发布
        
        start_cus_tftree_node,
        fast_lio_node,
        start_rviz_node,
        start_traject_node
    ])