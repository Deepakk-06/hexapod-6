"""Watch the real joint angles, read back from the servos.

Table of all 18 joints:
    ros2 run hexapod_control leg_angle_monitor --ros-args -p config_path:=<path>

Live graph of a few joints:
    ... -p mode:=plot -p compare:="LM:tibia,RM:tibia"
"""
import threading
import time
from collections import defaultdict, deque
from math import degrees

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

from hexapod_control.calibration import load_calibration
from hexapod_kinematics.geometry import JOINT_NAMES, LEG_NAMES


class LegAngleMonitor(Node):
    def __init__(self):
        super().__init__('leg_angle_monitor')

        calib = load_calibration(self.declare_parameter('config_path', '').value)
        self.mode = self.declare_parameter('mode', 'table').value
        self.compare = self.declare_parameter('compare', 'LM:tibia,RM:tibia').value
        self.window = self.declare_parameter('window_s', 15.0).value

        # servo id -> which joint it is
        self.joints = {}
        for leg in LEG_NAMES:
            for joint in JOINT_NAMES:
                servo_id, cal = calib[leg][joint]
                self.joints[servo_id] = (leg, joint, cal)

        self.start = time.time()
        self.lock = threading.Lock()
        self.history = defaultdict(deque)  # (leg, joint) -> (time, degrees)
        self.create_subscription(JointState, 'joint_raw_states', self.on_state, 10)

    def on_state(self, msg):
        now = time.time() - self.start
        with self.lock:
            for name, ticks in zip(msg.name, msg.position):
                if int(name) not in self.joints:
                    continue
                leg, joint, cal = self.joints[int(name)]
                points = self.history[leg, joint]
                points.append((now, degrees(cal.ticks_to_angle(ticks))))
                while now - points[0][0] > self.window:
                    points.popleft()

    def get(self, leg, joint):
        with self.lock:
            return list(self.history[leg, joint])


def show_table(node):
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.1)
        print('\033[H\033[J' + 'leg      coxa     femur     tibia')
        for leg in LEG_NAMES:
            row = leg + ' '
            for joint in JOINT_NAMES:
                points = node.get(leg, joint)
                row += f'{points[-1][1]:10.1f}' if points else f'{"--":>10}'
            print(row)
        time.sleep(0.1)


def show_plot(node):
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation

    fig, ax = plt.subplots(figsize=(10, 5))
    lines = {}
    for item in node.compare.split(','):
        leg, joint = item.strip().split(':')
        leg, joint = leg.upper(), joint.lower()
        if leg not in LEG_NAMES or joint not in JOINT_NAMES:
            raise SystemExit(f'bad compare entry "{item}", expected something like LM:tibia')
        lines[leg, joint], = ax.plot([], [], label=f'{leg} {joint}')

    ax.set_xlabel('time (s)')
    ax.set_ylabel('angle (deg)')
    ax.legend(loc='upper right')
    ax.grid(alpha=0.3)

    def update(_):
        latest = 0
        for (leg, joint), line in lines.items():
            points = node.get(leg, joint)
            if points:
                line.set_data(*zip(*points))
                latest = max(latest, points[-1][0])
        ax.set_xlim(max(0, latest - node.window), latest + 0.5)
        ax.relim()
        ax.autoscale_view(scalex=False)

    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    animation = FuncAnimation(fig, update, interval=100, cache_frame_data=False)  # noqa: F841
    plt.show()


def main():
    rclpy.init()
    node = LegAngleMonitor()
    try:
        show_plot(node) if node.mode == 'plot' else show_table(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
