"""Publishes the robot model and its joint angles, so RViz can draw it."""
import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    urdf = xacro.process_file(os.path.join(
        get_package_share_directory('hexapod_description'), 'urdf', 'hexapod.urdf.xacro')).toxml()
    config = os.path.join(
        get_package_share_directory('hexapod_control'), 'config', 'servo_config.yaml')

    return LaunchDescription([
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': urdf}]),
        Node(package='hexapod_control', executable='joint_state_node',
             parameters=[{'config_path': config}], output='screen'),
    ])
