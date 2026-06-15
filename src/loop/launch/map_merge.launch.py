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

        # DeclareLaunchArgument(
        #     'use_rviz',
        #     default_value='true',
        #     description='Whether to launch RViz'
        # ),

        Node(
            package='loop',
            executable='mergeMap',
            name='mergeMap',
            output='screen'
        ),
    ])
