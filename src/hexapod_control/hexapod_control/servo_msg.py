"""Shared by everything that sends positions to the servo driver."""
import time

from hexapod_kinematics.geometry import JOINT_NAMES
from hexapod_msgs.msg import ServoPosition, ServosPosition


def make_servo_msg(calib, leg_angles, duration):
    """leg_angles = {leg: (coxa, femur, tibia)} in radians, duration in seconds."""
    msg = ServosPosition()
    msg.duration = duration

    servos = []
    for leg, angles in leg_angles.items():
        for joint, angle in zip(JOINT_NAMES, angles):
            servo_id, cal = calib[leg][joint]
            servo = ServoPosition()
            servo.id = servo_id
            servo.position = float(cal.angle_to_ticks(angle))
            servos.append(servo)

    msg.position = servos
    return msg


def wait_for_driver(node, pub, demo=False):
    """Messages sent before the driver connects are lost. True once it has.

    In demo mode there's no driver, only the RViz model.
    """
    deadline = time.time() + 15
    while time.time() < deadline:
        # only the driver publishes joint_raw_states
        driver = demo or node.count_publishers('joint_raw_states') > 0
        if driver and pub.get_subscription_count() > 0:
            time.sleep(0.5)  # let the other side see us too
            return True
        time.sleep(0.1)
    return False
