"""Starts the RPLidar A1M8 and publishes where it sits on the robot.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    port_arg = DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0')
    frame_arg = DeclareLaunchArgument('laser_frame', default_value='laser')

    # lidar position on the robot (m, rad). It's mounted 90 degrees off, so
    # yaw corrects that
    x_arg = DeclareLaunchArgument('lidar_x', default_value='0.0')
    y_arg = DeclareLaunchArgument('lidar_y', default_value='0.0')
    z_arg = DeclareLaunchArgument('lidar_z', default_value='0.10')
    yaw_arg = DeclareLaunchArgument('lidar_yaw', default_value='-1.5708')

    laser_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_link_to_laser',
        arguments=[
            LaunchConfiguration('lidar_x'), LaunchConfiguration('lidar_y'), LaunchConfiguration('lidar_z'),
            LaunchConfiguration('lidar_yaw'), '0', '0',
            'base_link', LaunchConfiguration('laser_frame'),
        ],
    )

    rplidar_node = Node(
        package='rplidar_ros',
        executable='rplidar_node',
        name='rplidar_node',
        output='screen',
        parameters=[{
            'serial_port': LaunchConfiguration('lidar_port'),
            'serial_baudrate': 115200,
            'frame_id': LaunchConfiguration('laser_frame'),
            'inverted': False,
            'angle_compensate': True,
        }],
    )

    return LaunchDescription([
        port_arg, frame_arg, x_arg, y_arg, z_arg, yaw_arg,
        laser_tf,
        rplidar_node,
    ])
