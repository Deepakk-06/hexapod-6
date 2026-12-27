"""Guesses the robot's position by adding up cmd_vel over time.

There are no encoders, so this assumes the robot moves exactly as told. It
drifts, but it's enough for SLAM and Nav2 to work between lidar scans.
"""
from math import cos, sin

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


class OdometryNode(Node):
    def __init__(self):
        super().__init__('cmd_vel_odometry_node')

        self.odom_frame = self.declare_parameter('odom_frame', 'odom').value
        self.base_frame = self.declare_parameter('base_frame', 'base_link').value
        rate = self.declare_parameter('publish_rate_hz', 30.0).value
        self.body_height = self.declare_parameter('body_height', 0.0735).value  # m
        self.publish_tf = self.declare_parameter('publish_tf', True).value

        self.x = self.y = self.theta = 0.0
        self.cmd = Twist()
        self.last_time = self.get_clock().now()

        self.create_subscription(Twist, 'cmd_vel', self.on_cmd_vel, 10)
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.create_timer(1.0 / rate, self.update)

    def on_cmd_vel(self, msg):
        self.cmd = msg

    def update(self):
        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds / 1e9
        self.last_time = now
        if dt <= 0:
            return

        vx, vy, wz = self.cmd.linear.x, self.cmd.linear.y, self.cmd.angular.z
        self.x += (vx * cos(self.theta) - vy * sin(self.theta)) * dt
        self.y += (vx * sin(self.theta) + vy * cos(self.theta)) * dt
        self.theta += wz * dt

        qz, qw = sin(self.theta / 2), cos(self.theta / 2)

        odom = Odometry()
        odom.header.stamp = now.to_msg()
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.pose.covariance[0] = 0.05   # x
        odom.pose.covariance[7] = 0.05   # y
        odom.pose.covariance[35] = 0.1   # yaw
        odom.twist.twist.linear.x = vx
        odom.twist.twist.linear.y = vy
        odom.twist.twist.angular.z = wz
        self.odom_pub.publish(odom)

        if self.publish_tf:
            tf = TransformStamped()
            tf.header = odom.header
            tf.child_frame_id = self.base_frame
            tf.transform.translation.x = self.x
            tf.transform.translation.y = self.y
            tf.transform.translation.z = self.body_height
            tf.transform.rotation.z = qz
            tf.transform.rotation.w = qw
            self.tf_broadcaster.sendTransform(tf)


def main():
    rclpy.init()
    node = OdometryNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
