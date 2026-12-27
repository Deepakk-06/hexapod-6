"""ROS node for the servos.

servo_controller (in):  target positions
joint_raw_states (out): current positions in ticks, named by servo id
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState

from hexapod_msgs.msg import ServosPosition
from sts3215_driver.scservo_protocol import SCServoBus


class ServoDriver(Node):
    def __init__(self):
        super().__init__('sts3215_driver')

        port = self.declare_parameter('port', '/dev/ttyACM0').value
        baud = self.declare_parameter('baudrate', 1000000).value
        self.servo_ids = self.declare_parameter('servo_ids', list(range(1, 19))).value
        rate = self.declare_parameter('publish_rate_hz', 20.0).value
        torque_on = self.declare_parameter('torque_on_startup', True).value

        self.bus = SCServoBus(port, baud)
        if torque_on:
            for servo_id in self.servo_ids:
                self.bus.enable_torque(servo_id)

        self.create_subscription(ServosPosition, 'servo_controller', self.on_command, 10)
        self.state_pub = self.create_publisher(JointState, 'joint_raw_states', 10)
        self.create_timer(1.0 / rate, self.publish_positions)
        self.get_logger().info(f'servo driver ready on {port}')

    def on_command(self, msg):
        time_ms = max(0.0, msg.duration) * 1000
        goals = [(s.id, round(s.position), time_ms, 0) for s in msg.position]
        if goals:
            self.bus.sync_set_positions(goals)

    def publish_positions(self):
        # reading 18 servos is slow and holds up the walking commands, so only
        # do it when something is listening
        if self.state_pub.get_subscription_count() == 0:
            return

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        for servo_id in self.servo_ids:
            ticks = self.bus.read_position(servo_id)
            if ticks is not None:
                msg.name.append(str(servo_id))
                msg.position.append(float(ticks))
        if msg.name:
            self.state_pub.publish(msg)


def main():
    rclpy.init()
    node = ServoDriver()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.bus.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
