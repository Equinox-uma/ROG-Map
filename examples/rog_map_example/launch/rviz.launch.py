"""ROS2 launch file that only starts RViz2 with the default ROG-Map config."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    share_dir = get_package_share_directory('rog_map_example')
    rviz_config = os.path.join(share_dir, 'config', 'viz_default.rviz')

    return LaunchDescription([
        Node(
            package='rviz2',
            executable='rviz2',
            name='rvizvisualisation',
            arguments=['-d', rviz_config],
            output='screen',
        ),
    ])
