"""Move one joint to an angle. Used to find each servo's direction and offset.

    ros2 run hexapod_control joint_jog LF coxa 20 --raw
    ros2 run hexapod_control joint_jog LF coxa 20 --ros-args -p config_path:=<path>

--raw ignores servo_config.yaml. The driver has to be running, but not the gait
node, or it moves the joint straight back:

    ros2 run sts3215_driver driver_node

How to calibrate a joint:
  1. Try two angles with --raw (coxa -20/20, femur -10/30, tibia 10/60).
     Positive should lift the femur and bend the knee.
  2. Moves the wrong way? Set its direction to -1 in servo_config.yaml.
  3. Right way but slightly off at 0? Adjust offset_deg.
"""
import sys
import time
from math import radians

import rclpy

from hexapod_control.calibration import JointCalibration, load_calibration
from hexapod_control.servo_msg import wait_for_driver
from hexapod_kinematics import geometry as geo
from hexapod_msgs.msg import ServoPosition, ServosPosition


def main():
    args = sys.argv[1:]
    if len(args) < 3:
        sys.exit(__doc__)

    leg, joint, angle = args[0], args[1], float(args[2])
    if leg not in geo.LEG_NAMES:
        sys.exit(f'unknown leg {leg}, use one of {geo.LEG_NAMES}')
    if joint not in geo.JOINT_NAMES:
        sys.exit(f'unknown joint {joint}, use one of {geo.JOINT_NAMES}')

    rclpy.init()
    node = rclpy.create_node('joint_jog')
    config_path = node.declare_parameter('config_path', '').value

    if '--raw' in args:
        servo_id, cal = geo.SERVO_IDS[leg][joint], JointCalibration()
    else:
        servo_id, cal = load_calibration(config_path)[leg][joint]

    ticks = cal.angle_to_ticks(radians(angle))
    print(f'{leg} {joint} (servo {servo_id}): {angle} deg = {ticks} ticks '
          f'[direction {cal.direction}, offset {cal.offset_deg:.1f}, center {cal.center_ticks}]')

    servo = ServoPosition()
    servo.id = servo_id
    servo.position = float(ticks)
    msg = ServosPosition()
    msg.duration = 1.0
    msg.position = [servo]

    pub = node.create_publisher(ServosPosition, 'servo_controller', 10)
    if not wait_for_driver(node, pub):
        sys.exit('servo driver is not running, start driver_node first')
    pub.publish(msg)
    time.sleep(0.5)  # let the message go out before we exit

    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
