"""Walk the hexapod in MuJoCo. Uses the same gait and IK code as the real robot.

    python3 hexapod_sim.py                   (on a Mac: mjpython hexapod_sim.py)
    python3 hexapod_sim.py --gait wave --speed 0.03
    python3 hexapod_sim.py --headless        (no window, just prints the result)
"""
import argparse
import sys
import time
from pathlib import Path

import mujoco

sys.path.insert(0, str(Path(__file__).parents[1] / 'src' / 'hexapod_kinematics'))

from hexapod_kinematics import geometry as geo  # noqa: E402
from hexapod_kinematics.gait import foot_offset, stride_for_speed  # noqa: E402
from hexapod_kinematics.ik import body_to_leg, leg_ik, leg_to_body  # noqa: E402
from robot_model import build_model  # noqa: E402

LIFT_HEIGHT = 30.0   # mm
CONTROL_DT = 0.02    # 50 Hz, same as gait_node


class Hexapod:
    def __init__(self, args):
        self.args = args
        self.phase = 0.0
        self.model = build_model(geo.DEFAULT_STANCE_HEIGHT)
        self.data = mujoco.MjData(self.model)
        self.neutral = {
            leg: leg_to_body((geo.DEFAULT_STANCE_RADIUS, 0.0, -geo.DEFAULT_STANCE_HEIGHT),
                             geo.LEG_MOUNTS[leg])
            for leg in geo.LEG_NAMES
        }

        # start in the standing pose
        self.set_legs(walking=False)
        for i in range(self.model.nu):
            joint = self.model.actuator_trnid[i, 0]
            self.data.qpos[self.model.jnt_qposadr[joint]] = self.data.ctrl[i]
        mujoco.mj_forward(self.model, self.data)

    def set_legs(self, walking=True):
        a = self.args
        # forward and sideways in mm, turning in radians
        strides = [stride_for_speed(a.gait, speed, a.period)
                   for speed in (a.speed * 1000, a.strafe * 1000, a.turn)]
        targets = []
        for leg in geo.LEG_NAMES:
            foot = neutral = self.neutral[leg]
            if walking:
                offset = foot_offset(a.gait, leg, self.phase, *strides, LIFT_HEIGHT, neutral)
                foot = [n + o for n, o in zip(neutral, offset)]
            targets += leg_ik(*body_to_leg(foot, geo.LEG_MOUNTS[leg]))
        self.data.ctrl[:] = targets

    def step(self):
        """One control tick. Stands for the first second, then walks."""
        if self.data.time > 1.0:
            self.phase = (self.phase + CONTROL_DT / self.args.period) % 1.0
            self.set_legs()
        for _ in range(round(CONTROL_DT / self.model.opt.timestep)):
            mujoco.mj_step(self.model, self.data)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--gait', choices=['tripod', 'wave'], default='tripod')
    parser.add_argument('--speed', type=float, default=0.05, help='forward, m/s')
    parser.add_argument('--strafe', type=float, default=0.0, help='left, m/s')
    parser.add_argument('--turn', type=float, default=0.0, help='left, rad/s')
    parser.add_argument('--period', type=float, default=1.0, help='seconds per gait cycle')
    parser.add_argument('--headless', action='store_true', help='10 s without a window')
    args = parser.parse_args()

    robot = Hexapod(args)

    if args.headless:
        while robot.data.time < 11.0:  # 1 s standing + 10 s walking
            robot.step()
        x, y, z = robot.data.body('body').xpos
        print(f'after 10 s: x = {x:.2f} m, y = {y:.2f} m, body height = {z * 1000:.0f} mm')
        return

    import mujoco.viewer
    with mujoco.viewer.launch_passive(robot.model, robot.data) as viewer:
        while viewer.is_running():
            start = time.time()
            robot.step()
            viewer.sync()
            time.sleep(max(0, CONTROL_DT - (time.time() - start)))


if __name__ == '__main__':
    main()
