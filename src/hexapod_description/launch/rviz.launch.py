"""Opens RViz with the robot, map and lidar already set up."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(get_package_share_directory('hexapod_description'),
                          'rviz', 'hexapod.rviz')
    return LaunchDescription([
        Node(package='rviz2', executable='rviz2', arguments=['-d', config]),
    ])
