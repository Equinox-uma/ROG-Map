"""ROS2 launch file for the "no raycasting" MARSIM example.

Starts the mapping example from config/no_raycast.yaml together with the
keyboard teleoperation node (Apps/keyboard_control.py).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    share_dir = get_package_share_directory('rog_map_example')
    config_file = os.path.join(share_dir, 'config', 'no_raycast.yaml')

    return LaunchDescription([
        Node(
            package='rog_map_example',
            executable='marsim_example_node',
            name='marsim_example_node',
            output='screen',
            parameters=[config_file],
        ),
        Node(
            package='rog_map_example',
            executable='keyboard_control.py',
            name='keyboard_control',
            output='screen',
        ),
    ])
