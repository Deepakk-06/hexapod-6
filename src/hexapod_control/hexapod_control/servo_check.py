"""Check all 18 servos: wiring, IDs, voltage and temperature. Run this first.

    ros2 run hexapod_control servo_check /dev/ttyACM0
"""
import sys

import serial

from sts3215_driver.scservo_protocol import SCServoBus


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else '/dev/ttyACM0'
    try:
        bus = SCServoBus(port)
    except serial.SerialException as e:
        sys.exit(f"can't open the servo board, is the robot still running?\n{e}")

    missing = []
    for servo_id in range(1, 19):
        status = bus.read_voltage_temp(servo_id)
        if status:
            volts, celsius = status
            print(f'servo {servo_id:2d}: ok, {volts:.1f} V, {celsius} C')
        else:
            print(f'servo {servo_id:2d}: no response')
            missing.append(servo_id)
    bus.close()

    print(f'\n{18 - len(missing)}/18 responding')
    if missing:
        print(f'missing: {missing} (check power, wiring and IDs)')


if __name__ == '__main__':
    main()
