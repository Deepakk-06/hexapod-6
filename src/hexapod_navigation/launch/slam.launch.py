"""Build a map. Drive the robot around, then save it with:

    ros2 run nav2_map_server map_saver_cli -f ~/my_map
"""
import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    nav_share = get_package_share_directory('hexapod_navigation')

    sensors = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav_share, 'launch', 'sensors.launch.py')
        )
    )

    # slam_toolbox's own launch file, because on Jazzy the node also has to be
    # activated after it starts
    slam_toolbox = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py')
        ),
        launch_arguments={
            'slam_params_file': os.path.join(nav_share, 'config', 'slam.yaml'),
            'use_sim_time': 'false',
        }.items(),
    )

    return LaunchDescription([
        sensors,
        slam_toolbox,
    ])
