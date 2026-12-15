"""ROS2 launch file for the A* example.

Loads config/astar_example.yaml, injects the PCD path that the ROS1 launch
file passed with $(find rog_map_example), and optionally starts RViz2.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share_dir = get_package_share_directory('rog_map_example')
    config_file = os.path.join(share_dir, 'config', 'astar_example.yaml')
    pcd_file = os.path.join(share_dir, 'PCD', 'small_forest_002.pcd')
    rviz_config = os.path.join(share_dir, 'config', 'viz_default.rviz')

    rviz_enable = LaunchConfiguration('rviz_enable')

    return LaunchDescription([
        DeclareLaunchArgument(
            'rviz_enable',
            default_value='true',
            description='Start RViz2 with the default ROG-Map visualization',
        ),
        Node(
            package='rog_map_example',
            executable='astar_example_node',
            name='astar_example_node',
            output='screen',
            parameters=[
                config_file,
                {'rog_map.pcd_name': pcd_file},
            ],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='viz_real',
            arguments=['-d', rviz_config],
            condition=IfCondition(rviz_enable),
            output='screen',
        ),
    ])
