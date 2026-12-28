"""Calibrate the robot by hand. Do this once before walking.

    ./run.sh calibrate
    ros2 run hexapod_control calibrate                  (without Docker)

You put the robot in its standing pose with the servos off. This reads where every
servo is and saves the corrections in servo_config.yaml. Stop the robot first,
because this talks to the servos directly.
"""
import argparse
import os
import shutil
import sys

import serial
from ament_index_python.packages import get_package_share_directory

from hexapod_control.calibration import TICKS_PER_RAD, load_calibration, save_calibration
from hexapod_kinematics import geometry as geo
from hexapod_kinematics.ik import leg_ik
from sts3215_driver.scservo_protocol import SCServoBus

RADIUS = geo.DEFAULT_STANCE_RADIUS
HEIGHT = geo.DEFAULT_STANCE_HEIGHT
BODY_HEIGHT = HEIGHT - geo.LEG_MOUNTS['LF'][2]  # floor to bottom plate

MIN_MOVE = 100    # ticks, about 9 degrees
LARGE_OFFSET = 40  # degrees

# moving a joint like this should make its angle go up
POSITIVE_MOVE = {
    'coxa': 'swing the leg anticlockwise (seen from above)',
    'femur': 'lift the upper leg',
    'tibia': 'bend the knee more',
}


def yes(question):
    return input(question + ' [y/N] ').strip().lower() == 'y'


def read_position(bus, servo_id):
    for _ in range(3):
        ticks = bus.read_position(servo_id)
        if ticks is not None:
            return ticks
    sys.exit(f'servo {servo_id} stopped answering. Nothing saved, try again.')


def find_directions(bus, calib):
    """Move each joint by hand to see which way its servo counts."""
    print('\nFor each joint: move it by about 20 degrees, keep it there and press Enter.')
    for leg in geo.LEG_NAMES:
        for joint in geo.JOINT_NAMES:
            servo_id, cal = calib[leg][joint]
            while True:
                before = read_position(bus, servo_id)
                input(f'{leg} {joint}: {POSITIVE_MOVE[joint]}... ')
                moved = read_position(bus, servo_id) - before
                if abs(moved) >= MIN_MOVE:
                    break
                print('  that was too small, try again')
            direction = 1 if moved > 0 else -1
            if direction != cal.direction:
                print(f'  direction changed from {cal.direction} to {direction}')
            cal.direction = direction


def find_offsets(bus, calib):
    """Compare the pose the robot is in with what the angles should be."""
    target = dict(zip(geo.JOINT_NAMES, leg_ik(RADIUS, 0.0, -HEIGHT)))  # same for every leg

    print(f'''
Now put the robot in its standing pose:
  - body on a box, with the bottom plate {BODY_HEIGHT:.0f} mm above the floor
  - every leg pointing straight out
  - every foot on the floor, {RADIUS:.0f} mm out from the leg's first joint''')
    input('Press Enter when it looks right... ')

    positions = {}
    large = False
    print('\nleg  joint   offset')
    for leg in geo.LEG_NAMES:
        for joint in geo.JOINT_NAMES:
            servo_id, cal = calib[leg][joint]
            positions[servo_id] = read_position(bus, servo_id)
            measured = cal.direction * (positions[servo_id] - cal.center_ticks) / TICKS_PER_RAD
            cal.offset_rad = measured - target[joint]

            is_large = abs(cal.offset_deg) > LARGE_OFFSET
            large = large or is_large
            print(f'{leg:4} {joint:6} {cal.offset_deg:7.1f}' + ('  <-- large' if is_large else ''))
    return positions, large


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--port', default='/dev/ttyACM0')
    parser.add_argument('--config', help='servo_config.yaml to update')
    args = parser.parse_args()

    config = args.config or os.path.join(
        get_package_share_directory('hexapod_control'), 'config', 'servo_config.yaml')
    calib = load_calibration(config)

    try:
        bus = SCServoBus(args.port)
    except serial.SerialException as e:
        sys.exit(f"can't open the servo board, is the robot still running?\n{e}")

    try:
        servo_ids = [servo_id for joints in calib.values() for servo_id, _ in joints.values()]
        missing = [servo_id for servo_id in servo_ids if not bus.ping(servo_id)]
        if missing:
            sys.exit(f'servos {missing} are not answering. Fix the power or wiring first.')
        print('All 18 servos answer.')

        input('\nThe servos will turn off and the legs will go loose.\n'
              'Put the body on a box, then press Enter... ')
        for servo_id in servo_ids:
            bus.enable_torque(servo_id, False)

        if yes('\nCheck the directions too? Say yes the first time, or after swapping a servo.'):
            find_directions(bus, calib)
        positions, large = find_offsets(bus, calib)

        if large:
            print('\nLarge offsets usually mean the pose was off or a direction is wrong.')
        if not yes('\nSave this?'):
            sys.exit('Nothing saved.')

        shutil.copy(config, config + '.bak')
        save_calibration(config, calib)

        # hold this pose
        for servo_id, ticks in positions.items():
            bus.set_position(servo_id, ticks, time_ms=200)
    except (KeyboardInterrupt, EOFError):
        sys.exit('\nStopped. Nothing saved.')
    finally:
        bus.close()

    print(f'\nSaved. The old one is in {os.path.basename(config)}.bak\n'
          'The robot is calibrated and can walk now.')


if __name__ == '__main__':
    main()
