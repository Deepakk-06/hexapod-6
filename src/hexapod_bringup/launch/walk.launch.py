"""Starts the servos and IMU, stands up slowly, then starts the gait node.

demo:=true skips the servos and IMU, so it runs without the robot.
"""
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, RegisterEventHandler
from launch.conditions import UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    config_path = PathJoinSubstitution([
        get_package_share_directory('hexapod_control'), 'config', 'servo_config.yaml'
    ])

    port_arg = DeclareLaunchArgument('port', default_value='/dev/ttyACM0')
    gait_arg = DeclareLaunchArgument('gait', default_value='tripod')
    period_arg = DeclareLaunchArgument('step_period_s', default_value='1.0')
    # which I2C bus the IMU is on, check with i2cdetect
    imu_bus_arg = DeclareLaunchArgument('i2c_bus', default_value='2')
    leveling_arg = DeclareLaunchArgument('leveling_enabled', default_value='true')

    demo_arg = DeclareLaunchArgument('demo', default_value='false')
    real_robot = UnlessCondition(LaunchConfiguration('demo'))

    driver_node = Node(
        package='sts3215_driver',
        executable='driver_node',
        name='sts3215_driver',
        condition=real_robot,
        output='screen',
        parameters=[{
            'port': LaunchConfiguration('port'),
            'baudrate': 1000000,
        }],
    )

    imu_node = Node(
        package='mpu6050_driver',
        executable='imu_node',
        name='mpu6050_imu',
        condition=real_robot,
        output='screen',
        parameters=[{
            'i2c_bus': LaunchConfiguration('i2c_bus'),
        }],
    )

    stand_up = Node(
        package='hexapod_control',
        executable='stand_up',
        name='stand_up_node',
        output='screen',
        parameters=[{
            'config_path': config_path,
            'demo': LaunchConfiguration('demo'),
        }],
    )

    odometry_node = Node(
        package='hexapod_control',
        executable='odometry_node',
        name='cmd_vel_odometry_node',
        output='screen',
    )

    # base_footprint is on the floor, right under the body
    base_footprint_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_link_to_base_footprint',
        arguments=['0', '0', '-0.0735', '0', '0', '0', 'base_link', 'base_footprint'],
    )

    gait_node = Node(
        package='hexapod_control',
        executable='gait_node',
        name='hexapod_gait_node',
        output='screen',
        parameters=[{
            'config_path': config_path,
            'gait': LaunchConfiguration('gait'),
            'step_period_s': LaunchConfiguration('step_period_s'),
            'leveling_enabled': LaunchConfiguration('leveling_enabled'),
        }],
    )

    # the gait node moves the legs straight away, so only start it once the
    # robot is standing
    def after_stand_up(event, context):
        if event.returncode == 0:
            return [gait_node, LogInfo(msg='READY. Drive with the keyboard now.')]
        return [LogInfo(msg='stand_up failed, so walking was not started')]

    return LaunchDescription([
        port_arg, gait_arg, period_arg, imu_bus_arg, leveling_arg, demo_arg,
        driver_node,
        imu_node,
        odometry_node,
        base_footprint_tf,
        stand_up,
        RegisterEventHandler(OnProcessExit(target_action=stand_up, on_exit=after_stand_up)),
    ])
