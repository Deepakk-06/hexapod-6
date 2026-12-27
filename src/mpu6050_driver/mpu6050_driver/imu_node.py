"""Reads the MPU6050 and publishes imu/data and imu/roll_pitch_yaw."""
import time
from math import atan2, hypot

import rclpy
from geometry_msgs.msg import Vector3Stamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Imu
from tf_transformations import quaternion_from_euler

from mpu6050_driver.mpu6050 import MPU6050

GRAVITY = 9.80665


class ImuNode(Node):
    def __init__(self):
        super().__init__('mpu6050_imu')

        bus = self.declare_parameter('i2c_bus', 1).value
        address = self.declare_parameter('i2c_address', 0x68).value
        rate = self.declare_parameter('publish_rate_hz', 50.0).value
        self.alpha = self.declare_parameter('complementary_alpha', 0.98).value
        self.frame_id = self.declare_parameter('frame_id', 'imu_link').value

        self.imu = MPU6050(bus, address)
        self.roll = self.pitch = self.yaw = 0.0
        self.last_time = time.time()

        self.imu_pub = self.create_publisher(Imu, 'imu/data', 10)
        self.rpy_pub = self.create_publisher(Vector3Stamped, 'imu/roll_pitch_yaw', 10)
        self.create_timer(1.0 / rate, self.update)

    def update(self):
        now = time.time()
        dt = max(0.001, now - self.last_time)
        self.last_time = now

        ax, ay, az = self.imu.read_accel()
        gx, gy, gz = self.imu.read_gyro()

        # complementary filter: the gyro is smooth but drifts, the
        # accelerometer is noisy but doesn't, so mix them
        a = self.alpha
        self.roll = a * (self.roll + gx * dt) + (1 - a) * atan2(ay, az)
        self.pitch = a * (self.pitch + gy * dt) + (1 - a) * atan2(-ax, hypot(ay, az))
        self.yaw += gz * dt  # gyro only, so this one drifts

        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        q = quaternion_from_euler(self.roll, self.pitch, self.yaw)
        msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w = q
        msg.angular_velocity.x = gx
        msg.angular_velocity.y = gy
        msg.angular_velocity.z = gz
        msg.linear_acceleration.x = ax * GRAVITY
        msg.linear_acceleration.y = ay * GRAVITY
        msg.linear_acceleration.z = az * GRAVITY
        self.imu_pub.publish(msg)

        rpy = Vector3Stamped()
        rpy.header = msg.header
        rpy.vector.x = self.roll
        rpy.vector.y = self.pitch
        rpy.vector.z = self.yaw
        self.rpy_pub.publish(rpy)


def main():
    rclpy.init()
    node = ImuNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
