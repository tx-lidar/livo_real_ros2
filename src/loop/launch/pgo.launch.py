from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():

    use_rviz = LaunchConfiguration('use_rviz')
    TARGET_PACKAGE = "loop"
        # 构建RViz配置文件的路径（基于功能包的share目录）
    rviz_config_path = os.path.join(
            get_package_share_directory(TARGET_PACKAGE),
            "rviz_cfg/pgo.rviz"
    ),

    return LaunchDescription([

        DeclareLaunchArgument(
            'use_rviz',
            default_value='false',
            description='Whether to launch RViz'
        ),

        Node(
            package='loop',
            executable='alaserPGO',
            name='alaserPGO',
            output='screen',
            parameters=[{
                'mapviz_filter_size': 0.05,
                'keyframe_meter_gap': 1.0,
                'sc_dist_thres': 0.2,
                'sc_max_radius': 60.0,
                'save_directory': '/home/tx/slam_ros2/test_fast_livo2/src/loop/data/',
                'historyKeyframeSearchRadius': 1.5,
                'historyKeyframeSearchTimeDiff': 50.0,
            }],
            remappings=[
                ('/aft_mapped_to_init', '/aft_mapped_to_init'),
                ('/velodyne_cloud_registered_local', '/cloud_registered'),
            ]
        ),

        Node(
            condition=IfCondition(use_rviz),
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=[
                '-d',
                rviz_config_path
            ],
            output='screen'
        ),
    ])
