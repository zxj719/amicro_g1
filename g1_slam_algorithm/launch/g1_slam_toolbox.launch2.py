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
    slam_params_file = LaunchConfiguration('slam_params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    ekf_params_file = LaunchConfiguration('ekf_params_file')  # 【1. 新增：EKF参数文件】

    # 获取launch文件和定义地址
    bringup_dir = get_package_share_directory("g1_slam_algorithm")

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
    # 【2. 新增：声明EKF参数文件默认路径】
    declare_ekf_params_file_cmd = DeclareLaunchArgument(
        'ekf_params_file',
        default_value=os.path.join(bringup_dir, 'config', 'ekf_params.yaml'),  # 与yaml实际路径一致
        description='Full path to robot_localization EKF params file'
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
    
    # 【3. 新增：EKF融合节点（建图鲁棒性核心）】
    start_ekf_filter_node = Node(
        package='robot_localization',  # ROS2 EKF包名（固定）
        executable='ekf_node',         # EKF可执行文件（固定）
        name='ekf_filter_node',        # 节点名（自定义，避免冲突）
        output='screen',               # 日志输出到终端（方便排查建图问题）
        # 参数配置：加载EKF参数文件 + 同步仿真时间
        parameters=[
            ekf_params_file,           # 加载上述编写的ekf_params.yaml
            {'use_sim_time': use_sim_time}  # 与系统时间同步（真实环境为false）
        ],
        # （可选）若需给slam_toolbox订阅融合后的里程计，可添加重映射（当前无需，slam_toolbox优先用自身匹配）
        # remappings=[('/odometry/filtered', '/odometry/ekf_for_slam')]
    )
    # SLAM工具箱节点，启动 slam_toolbox 包的异步 SLAM 节点（ async_slam_toolbox_node ），是系统的核心算法模块
    # 通过 parameters 传入前面声明的 SLAM 参数文件和 use_sim_time 配置，实现实时地图构建和定位
    start_async_slam_toolbox_node = Node(
        parameters=[
            slam_params_file,
            {'use_sim_time': use_sim_time}
        ],
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        # remappings=[('/map', '/map_slamtoolbox_g1')]
        remappings=[('odom', '/odometry/filtered')]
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

    lidar_loc_node = Node(
        package='lidar_loc',  
        executable='lidar_loc',      
        name='lidar_loc',
        output='screen',
        parameters=[
            {'use_sim_time': use_sim_time},        # 与导航系统保持时间同步
            {'laser_topic': '/scan'},         # 激光话题（需与launch_cloud2scan输出一致）
            {'base_frame': 'base'},           # 机器人底盘坐标系（与URDF一致）
            {'laser_frame': 'mid360_link'},   # 激光雷达坐标系（与URDF一致）laser  mid360_link
            {'odom_frame': 'odom'}            # 里程计坐标系（与底盘驱动一致）
        ],
        # 确保在激光雷达和地图节点启动后再启动lidar_loc
        remappings=[
            ('map', '/map')  # 订阅全局地图（与地图服务器发布的话题一致）
        ]
    )

    return LaunchDescription([
        declare_slam_params_file_cmd,
        declare_use_sim_time_cmd,
        declare_ekf_params_file_cmd,  # 新增EKF参数声明
        
        domain_bridge_node,
  
        # 硬件接口
        launch_livox,
        livox_converter_node,
        start_lidar_launch,  # 启动激光处理
        start_urdf_launch,   # 启动URDF发布
        
        start_cus_tftree_node,  #自定义的tf发布，是motion_to_tf
        start_ekf_filter_node,        # 再启动EKF融合

        start_async_slam_toolbox_node,

        start_rviz_node,
        start_traject_node,
        lidar_loc_node

    ])














# change 6.4 by zsj
# import launch
# import os

# from ament_index_python.packages import get_package_share_directory
# from launch.launch_description_sources import PythonLaunchDescriptionSource
# from launch_ros.actions import Node
# from launch.actions import DeclareLaunchArgument
# from launch.substitutions import LaunchConfiguration
# # from launch_ros.descriptions import ParameterFile
# # from nav2_common.launch import HasNodeParams, RewrittenYaml

# def generate_launch_description():
#     # 输入参数声明

#     slam_params_file = LaunchConfiguration('slam_params_file')
#     use_sim_time = LaunchConfiguration('use_sim_time')

#     # 获取launch文件和定义地址
#     bringup_dir = get_package_share_directory("g1_slam_algorithm")

#     # 获取rviz配置文件路径
#     rviz_file = os.path.join(
#         get_package_share_directory('g1_slam_algorithm'),
#         'rviz',
#         'g1_slam.rviz'
#     )


#     # 声明slam-toolbox启动时，参数文件的默认地址
#     declare_slam_params_file_cmd = DeclareLaunchArgument(
#         'slam_params_file',
#         default_value=os.path.join(bringup_dir,'config', 'mapper_params_online_async.yaml'),                
#         description='Full path to the slam parameters file to use for the slam_toolbox node')
    

#     declare_use_sim_time_cmd = DeclareLaunchArgument(
#         'use_sim_time',
#         default_value='False',
#         description='Use simulation (Gazebo) clock if true')

    
    
#     # 使用自定义odom，进行tf关系发布节点
#     start_cus_tftree_node =  Node(
#             package='g1_slam_algorithm',                      
#             executable='motion_to_tf',             
#             name='motion_to_tf',
#             output='screen',
#         )
    
#     # slam-toolbox节点
#     start_async_slam_toolbox_node = Node(
#             parameters=[
#                 slam_params_file,
#                 {'use_sim_time': use_sim_time}
#             ],
#             package='slam_toolbox',
#             executable='async_slam_toolbox_node',
#             name='slam_toolbox',
#             output='screen',
#             # remappings=[
#             #         ('/map', '/map_slamtoolbox_g1')  # 将 /map 重映射为 /map_slamtoolbox_g1
#             #          ]
#         )
 
#     # 激光frame_id修改launch文件
#     start_lidar_launch_file = launch.actions.IncludeLaunchDescription(
#         PythonLaunchDescriptionSource([get_package_share_directory(
#             'g1_lidar_processing'), '/launch', '/cloud_to_scan.launch.py']),
#     )	


#     # g1的URDF发布launch文件
#     start_urdf_launch_file = launch.actions.IncludeLaunchDescription(
#         PythonLaunchDescriptionSource([get_package_share_directory(
#             'g1_sim'), '/launch', '/g1_urdf2tf.launch.py']),
#     )	

#     # RViz2节点
#     start_rviz_node =Node(
#             package='rviz2',
#             executable='rviz2',
#             name='rviz2',
#             arguments=['-d', rviz_file],
#             parameters=[{'use_sim_time': use_sim_time}],
#             output='screen'
#         )

#     # 运动轨迹显示节点
#     start_traject_node =  Node(
#         package='g1_slam_algorithm',                      
#         executable='trajectory_visualizer',             
#         name='trajectory_visualizer',
#         output='screen',
#     )



#     return launch.LaunchDescription([

        
#         declare_slam_params_file_cmd,
#         declare_use_sim_time_cmd,
  
#         start_lidar_launch_file,        # 启动激光frame_id修改launch文件
#         start_urdf_launch_file,


        
#         start_cus_tftree_node,
#         start_async_slam_toolbox_node,  # slam-toolbox算法节点
#         start_rviz_node,
#         start_traject_node,             # 运动轨迹显示节点



#     ])
