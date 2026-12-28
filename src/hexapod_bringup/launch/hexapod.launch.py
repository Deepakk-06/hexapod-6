"""Starts the whole robot in one go.

    ros2 launch hexapod_bringup hexapod.launch.py                         # just walk
    ros2 launch hexapod_bringup hexapod.launch.py mode:=demo              # walk in RViz, no robot
    ros2 launch hexapod_bringup hexapod.launch.py mode:=map               # walk + make a map
    ros2 launch hexapod_bringup hexapod.launch.py mode:=nav map:=/path/to/my_map.yaml
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from hexapod_control.calibration import is_calibrated


def include(package, filename, **args):
    path = os.path.join(get_package_share_directory(package), 'launch', filename)
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path),
                                    launch_arguments=args.items())


def start(context):
    mode = LaunchConfiguration('mode').perform(context)
    map_file = LaunchConfiguration('map').perform(context)
    config = os.path.join(
        get_package_share_directory('hexapod_control'), 'config', 'servo_config.yaml')
    if mode != 'demo' and not is_calibrated(config):
        raise RuntimeError('not calibrated yet. Run ./run.sh calibrate first')
    if mode == 'nav' and not os.path.isfile(map_file):
        raise RuntimeError(f"map file not found: '{map_file}'")

    parts = [
        include('hexapod_bringup', 'walk.launch.py', demo=str(mode == 'demo').lower()),
        include('hexapod_description', 'description.launch.py'),
    ]
    if mode == 'map':
        parts.append(include('hexapod_navigation', 'slam.launch.py'))
    elif mode == 'nav':
        parts.append(include('hexapod_navigation', 'navigation.launch.py', map=map_file))
    else:
        # no map here, so say it's the same place as odom. RViz needs it
        parts.append(Node(package='tf2_ros', executable='static_transform_publisher',
                          arguments=['0', '0', '0', '0', '0', '0', 'map', 'odom']))
    if mode == 'demo':
        parts.append(include('hexapod_description', 'rviz.launch.py'))
    return parts


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='walk', choices=['walk', 'demo', 'map', 'nav']),
        DeclareLaunchArgument('map', default_value=''),
        OpaqueFunction(function=start),
    ])
