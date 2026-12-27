"""Slowly stand up. walk.launch.py runs this before it starts walking.

The servo driver has to be running, because that's what moves the servos.
"""
import sys
import time

import rclpy
from rclpy.node import Node

from hexapod_control.calibration import load_calibration
from hexapod_control.servo_msg import make_servo_msg, wait_for_driver
from hexapod_kinematics import geometry as geo
from hexapod_kinematics.ik import leg_ik
from hexapod_msgs.msg import ServosPosition


def main():
    rclpy.init()
    node = Node('stand_up_node')

    calib = load_calibration(node.declare_parameter('config_path', '').value)
    radius = node.declare_parameter('stance_radius_mm', geo.DEFAULT_STANCE_RADIUS).value
    height = node.declare_parameter('stance_height_mm', geo.DEFAULT_STANCE_HEIGHT).value
    demo = node.declare_parameter('demo', False).value
    ramp_time = node.declare_parameter('ramp_time_s', 4.0).value

    pub = node.create_publisher(ServosPosition, 'servo_controller', 10)

    if not wait_for_driver(node, pub, demo):
        node.get_logger().error('servo driver is not running, not standing up')
        sys.exit(1)

    # every leg has the same angles when standing
    angles = leg_ik(radius, 0.0, -height)
    pub.publish(make_servo_msg(calib, {leg: angles for leg in geo.LEG_NAMES}, ramp_time))

    node.get_logger().info(f'standing up over {ramp_time:.1f}s')
    time.sleep(ramp_time + 0.5)
    node.get_logger().info('done')

    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
