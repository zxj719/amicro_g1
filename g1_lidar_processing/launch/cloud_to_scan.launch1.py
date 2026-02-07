import launch
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import TimerAction

def generate_launch_description(): 

    # 创建节点启动描述
    pointcloud_to_scan_node = Node(
        package='g1_lidar_processing', 
        executable='point_to_scan',  
        name='pointcloud_to_scan_with_height_filter',
        remappings=[
            ('cloud_in', '/converted_pointcloud2'),  
            ('scan', '/scan_old') 
        ],
        output='screen'  
    )

    # 激光frame_id修改+时间戳上位机同步节点
    node_frame =  Node(
            package='g1_slam_algorithm',                      
            executable='frame_id_modifier',             
            name='frame_id_modifier',
            output='screen',
            parameters=[{'new_frame_id': 'mid360_link'}]        # 修改后frameid
        )

    # 延迟启动 node_frame
    delayed_node = TimerAction(period=3.0,  actions=[node_frame]) # 延迟 3 秒启动


    return LaunchDescription([
        pointcloud_to_scan_node,
        delayed_node,       
    ])
