"""Calibrate by hand: pose the robot, and this works out every offset_deg.

Talks to the servos directly, so stop driver_node first.

    python3 -m hexapod_control.capture_pose /dev/ttyACM0 \\
        --config servo_config.yaml --out new_config.yaml \\
        --stance-radius 150 --stance-height 90

Then run stand_up with the new config and the same radius and height.
"""
import argparse
from math import degrees

import yaml

from hexapod_control.calibration import TICKS_PER_RAD, load_calibration
from hexapod_kinematics import geometry as geo
from hexapod_kinematics.ik import leg_ik
from sts3215_driver.scservo_protocol import SCServoBus


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('port')
    parser.add_argument('--config', required=True)
    parser.add_argument('--out', required=True)
    parser.add_argument('--stance-radius', type=float, default=geo.DEFAULT_STANCE_RADIUS)
    parser.add_argument('--stance-height', type=float, default=geo.DEFAULT_STANCE_HEIGHT)
    args = parser.parse_args()

    # what the angles should be in this pose (same for every leg)
    target = dict(zip(geo.JOINT_NAMES, leg_ik(args.stance_radius, 0.0, -args.stance_height)))

    joints = [(leg, joint, *cal)
              for leg, leg_joints in load_calibration(args.config).items()
              for joint, cal in leg_joints.items()]

    bus = SCServoBus(args.port)
    for _, _, servo_id, _ in joints:
        bus.enable_torque(servo_id, False)

    input('Servos are off, so hold the robot up.\n'
          'Pose it how you want it to stand, then press Enter... ')

    ticks = {servo_id: bus.read_position(servo_id) for _, _, servo_id, _ in joints}
    missing = [servo_id for servo_id, t in ticks.items() if t is None]
    if missing:
        bus.close()
        raise SystemExit(f'could not read servos {missing}. Nothing saved, try again.')

    # hold the pose
    for servo_id, t in ticks.items():
        bus.set_position(servo_id, t, time_ms=200)
    bus.close()

    legs = {}
    for leg, joint, servo_id, cal in joints:
        measured = cal.direction * (ticks[servo_id] - cal.center_ticks) / TICKS_PER_RAD
        offset = degrees(measured - target[joint])
        warning = '  <-- large, check this joint' if abs(offset) > 40 else ''
        print(f'{leg} {joint}: {offset:.2f}{warning}')
        legs.setdefault(leg, {})[joint] = {
            'id': servo_id,
            'direction': cal.direction,
            'offset_deg': round(offset, 2),
            'center_ticks': cal.center_ticks,
        }

    with open(args.out, 'w') as f:
        yaml.safe_dump({'legs': legs}, f, sort_keys=False, default_flow_style=None)
    print(f'saved {args.out}')


if __name__ == '__main__':
    main()
