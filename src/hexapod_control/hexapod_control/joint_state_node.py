"""Turns the servo commands back into joint angles, so RViz can draw the legs.

It uses the commands and not the real positions, because reading 18 servos all
the time would slow down the walking.
"""
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState

from hexapod_control.calibration import load_calibration
from hexapod_msgs.msg import ServosPosition


class JointStateNode(Node):
    def __init__(self):
        super().__init__('joint_state_node')

        calib = load_calibration(self.declare_parameter('config_path', '').value)
        self.joints = {servo_id: (f'{leg}_{joint}', cal)
                       for leg, joints in calib.items()
                       for joint, (servo_id, cal) in joints.items()}

        self.angles = {name: 0.0 for name, _ in self.joints.values()}
        self.start = dict(self.angles)
        self.target = dict(self.angles)
        self.start_time = 0.0
        self.duration = 0.0

        self.create_subscription(ServosPosition, 'servo_controller', self.on_command, 10)
        self.pub = self.create_publisher(JointState, 'joint_states', 10)
        self.create_timer(1 / 30, self.update)

    def on_command(self, msg):
        self.move()
        self.start = dict(self.angles)
        self.start_time = time.time()
        self.duration = msg.duration
        for servo in msg.position:
            if servo.id in self.joints:
                name, cal = self.joints[servo.id]
                self.target[name] = cal.ticks_to_angle(servo.position)

    def move(self):
        """Move smoothly to the target, like the servos do."""
        t = 1.0
        if self.duration > 0:
            t = min(1.0, (time.time() - self.start_time) / self.duration)
        for name, start in self.start.items():
            self.angles[name] = start + (self.target[name] - start) * t

    def update(self):
        self.move()
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(self.angles)
        msg.position = list(self.angles.values())
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = JointStateNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
