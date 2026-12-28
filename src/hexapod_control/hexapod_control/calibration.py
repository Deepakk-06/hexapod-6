"""Joint angles <-> servo ticks, using servo_config.yaml."""
from math import degrees, pi, radians

import yaml

TICKS_PER_RAD = 4096 / (2 * pi)


class JointCalibration:
    def __init__(self, direction=1, offset_rad=0.0, center_ticks=2048):
        self.direction = direction  # -1 if the servo is mounted mirrored
        self.offset_rad = offset_rad
        self.center_ticks = center_ticks

    @property
    def offset_deg(self):
        return degrees(self.offset_rad)

    def angle_to_ticks(self, angle):
        ticks = self.center_ticks + self.direction * (angle + self.offset_rad) * TICKS_PER_RAD
        return max(0, min(4095, round(ticks)))

    def ticks_to_angle(self, ticks):
        return self.direction * (ticks - self.center_ticks) / TICKS_PER_RAD - self.offset_rad


def load_calibration(path):
    """Returns calib[leg][joint] = (servo_id, JointCalibration)."""
    if not path:
        raise SystemExit('config_path is required (path to servo_config.yaml)')

    with open(path) as f:
        legs = yaml.safe_load(f)['legs']

    calib = {}
    for leg, joints in legs.items():
        calib[leg] = {}
        for joint, cfg in joints.items():
            calib[leg][joint] = (int(cfg['id']), JointCalibration(
                int(cfg.get('direction', 1)),
                radians(float(cfg.get('offset_deg', 0.0))),
                int(cfg.get('center_ticks', 2048)),
            ))
    return calib


HEADER = """\
# Written by ./run.sh calibrate. You can also change it by hand.
#
# calibrated:   the robot only walks when this is true
# id:           servo id on the bus
# direction:    1 or -1. Flip it if the joint moves the wrong way
# offset_deg:   small correction if the horn isn't exactly at zero
# center_ticks: middle position of the servo
"""


def save_calibration(path, calib):
    lines = [HEADER, 'calibrated: true', '', 'legs:']
    for leg, joints in calib.items():
        lines.append(f'  {leg}:')
        for joint, (servo_id, cal) in joints.items():
            lines.append(f'    {joint}: {{id: {servo_id}, direction: {cal.direction}, '
                         f'offset_deg: {cal.offset_deg:.2f}, center_ticks: {cal.center_ticks}}}')
    with open(path, 'w') as f:
        f.write('\n'.join(lines) + '\n')


def is_calibrated(path):
    with open(path) as f:
        return yaml.safe_load(f).get('calibrated') is True
