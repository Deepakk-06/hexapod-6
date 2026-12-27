"""Drive to a goal on a saved map.

    ros2 launch hexapod_navigation navigation.launch.py map:=/path/to/my_map.yaml

walk.launch.py must be running too. Set goals in RViz with "2D Goal Pose".
"""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    nav_share = get_package_share_directory('hexapod_navigation')
    nav2_bringup_share = get_package_share_directory('nav2_bringup')

    map_arg = DeclareLaunchArgument('map', description='Full path to the saved map .yaml file')
    params_arg = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(nav_share, 'config', 'nav2_params.yaml'),
    )
    autostart_arg = DeclareLaunchArgument('autostart', default_value='true')

    sensors = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav_share, 'launch', 'sensors.launch.py')
        )
    )

    # nav2's own launch file starts all its nodes in the right order
    nav2_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_share, 'launch', 'bringup_launch.py')
        ),
        launch_arguments={
            'map': LaunchConfiguration('map'),
            'params_file': LaunchConfiguration('params_file'),
            'autostart': LaunchConfiguration('autostart'),
            'use_sim_time': 'false',
        }.items(),
    )

    return LaunchDescription([
        map_arg, params_arg, autostart_arg,
        sensors,
        nav2_bringup,
    ])
