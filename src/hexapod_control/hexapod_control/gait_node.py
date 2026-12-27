"""Main walking node: takes cmd_vel, moves the legs.

Each tick: work out the stride -> foot positions -> joint angles -> servos.
"""
from math import cos, hypot, radians, sin

import rclpy
from geometry_msgs.msg import Twist, Vector3Stamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSPresetProfiles

from hexapod_control.calibration import load_calibration
from hexapod_control.servo_msg import make_servo_msg
from hexapod_kinematics import geometry as geo
from hexapod_kinematics.gait import foot_offset, stride_for_speed
from hexapod_kinematics.ik import body_to_leg, clamp, leg_ik, leg_to_body
from hexapod_msgs.msg import ServosPosition


def tilt(point, roll, pitch):
    x, y, z = point
    y, z = y * cos(roll) - z * sin(roll), y * sin(roll) + z * cos(roll)
    x, z = x * cos(pitch) + z * sin(pitch), -x * sin(pitch) + z * cos(pitch)
    return x, y, z


def move_toward(current, target, step):
    return current + clamp(target - current, -step, step)


class GaitNode(Node):
    def __init__(self):
        super().__init__('hexapod_gait_node')

        def param(name, default):
            return self.declare_parameter(name, default).value

        self.calib = load_calibration(param('config_path', ''))
        self.gait = param('gait', 'tripod')
        self.period = param('step_period_s', 1.0)
        self.lift_height = param('lift_height_mm', 30.0)
        self.max_stride = param('max_stride_mm', 60.0)
        self.max_yaw = param('max_yaw_stride_rad', 0.35)
        radius = param('stance_radius_mm', geo.DEFAULT_STANCE_RADIUS)
        height = param('stance_height_mm', geo.DEFAULT_STANCE_HEIGHT)
        self.dt = 1.0 / param('control_rate_hz', 50.0)
        self.leveling = param('leveling_enabled', True)
        self.leveling_gain = param('leveling_gain', 0.6)
        self.leveling_max = param('leveling_max_rad', radians(15))
        self.duty_factor = param('duty_factor', 0.5)
        # time to reach full stride. Raise it if starts and stops feel jerky
        self.ramp_time = max(0.05, param('accel_ramp_s', 0.4))

        # where each foot sits when standing still
        self.neutral = {
            leg: leg_to_body((radius, 0.0, -height), geo.LEG_MOUNTS[leg])
            for leg in geo.LEG_NAMES
        }

        self.phase = 0.0
        self.cmd = Twist()
        self.roll = self.pitch = 0.0
        self.stride_x = self.stride_y = self.stride_yaw = 0.0

        self.create_subscription(Twist, 'cmd_vel', self.on_cmd_vel, 10)
        self.create_subscription(Vector3Stamped, 'imu/roll_pitch_yaw', self.on_imu,
                                 QoSPresetProfiles.SENSOR_DATA.value)
        self.servo_pub = self.create_publisher(ServosPosition, 'servo_controller', 10)
        self.create_timer(self.dt, self.step)

        self.get_logger().info(f'gait node ready ({self.gait}, {self.period}s per cycle)')

    def on_cmd_vel(self, msg):
        self.cmd = msg

    def on_imu(self, msg):
        self.roll = msg.vector.x
        self.pitch = msg.vector.y

    def update_stride(self):
        """Ease the stride toward cmd_vel instead of jumping to it."""
        def stride(speed, limit):
            return clamp(stride_for_speed(self.gait, speed, self.period, self.duty_factor),
                         -limit, limit)

        x = stride(self.cmd.linear.x * 1000, self.max_stride)  # m to mm
        y = stride(self.cmd.linear.y * 1000, self.max_stride)
        yaw = stride(self.cmd.angular.z, self.max_yaw)

        step = self.max_stride / self.ramp_time * self.dt
        yaw_step = self.max_yaw / self.ramp_time * self.dt
        self.stride_x = move_toward(self.stride_x, x, step)
        self.stride_y = move_toward(self.stride_y, y, step)
        self.stride_yaw = move_toward(self.stride_yaw, yaw, yaw_step)

    def current_lift(self):
        """Lift less at small strides, so it doesn't march on the spot."""
        if self.max_stride <= 0 or self.max_yaw <= 0:
            return 0.0
        amount = hypot(self.stride_x / self.max_stride,
                       self.stride_y / self.max_stride,
                       self.stride_yaw / self.max_yaw)
        return self.lift_height * min(1.0, amount)

    def level_correction(self):
        """Lean against the measured tilt to keep the body flat."""
        if not self.leveling:
            return 0.0, 0.0
        limit = self.leveling_max
        return (clamp(-self.leveling_gain * self.roll, -limit, limit),
                clamp(-self.leveling_gain * self.pitch, -limit, limit))

    def step(self):
        self.update_stride()
        self.phase = (self.phase + self.dt / self.period) % 1.0
        lift = self.current_lift()
        roll, pitch = self.level_correction()

        angles = {}
        for leg in geo.LEG_NAMES:
            neutral = self.neutral[leg]
            offset = foot_offset(self.gait, leg, self.phase,
                                 self.stride_x, self.stride_y, self.stride_yaw,
                                 lift, neutral, self.duty_factor)
            foot = [n + o for n, o in zip(neutral, offset)]
            foot = tilt(foot, roll, pitch)
            angles[leg] = leg_ik(*body_to_leg(foot, geo.LEG_MOUNTS[leg]))

        # a bit longer than one tick, so the servos never stop in between
        self.servo_pub.publish(make_servo_msg(self.calib, angles, self.dt * 1.5))


def main():
    rclpy.init()
    node = GaitNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
