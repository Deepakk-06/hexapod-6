"""Drive the robot from the keyboard.

  w/s    forward / back
  a/d    left / right
  q/e    turn left / right
  space  stop
  +/-    faster / slower
  ctrl-c quit
"""
import select
import sys
import termios
import tty

import rclpy
from geometry_msgs.msg import Twist

# key: (forward, left, turn)
KEYS = {
    'w': (1, 0, 0),
    's': (-1, 0, 0),
    'a': (0, 1, 0),
    'd': (0, -1, 0),
    'q': (0, 0, 1),
    'e': (0, 0, -1),
    ' ': (0, 0, 0),
}


def read_key(settings):
    tty.setraw(sys.stdin.fileno())
    ready, _, _ = select.select([sys.stdin], [], [], 0.1)
    key = sys.stdin.read(1) if ready else ''
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return key


def main():
    rclpy.init()
    node = rclpy.create_node('keyboard_teleop')
    speed = node.declare_parameter('linear_speed', 0.06).value       # m/s
    turn_speed = node.declare_parameter('angular_speed', 0.35).value  # rad/s
    pub = node.create_publisher(Twist, 'cmd_vel', 10)

    settings = termios.tcgetattr(sys.stdin)
    print(__doc__)
    try:
        while rclpy.ok():
            key = read_key(settings)
            if key in KEYS:
                forward, left, turn = KEYS[key]
                msg = Twist()
                msg.linear.x = forward * speed
                msg.linear.y = left * speed
                msg.angular.z = turn * turn_speed
                pub.publish(msg)
            elif key == '+':
                speed += 0.01
            elif key == '-':
                speed = max(0.01, speed - 0.01)
            elif key == '\x03':  # ctrl-c
                break
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        pub.publish(Twist())  # always stop the robot on exit
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
