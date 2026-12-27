"""MPU6050 accelerometer + gyro over I2C."""
import struct
import time
from math import radians

import smbus2

# registers
SAMPLE_RATE = 0x19
CONFIG = 0x1A
GYRO_CONFIG = 0x1B
ACCEL_CONFIG = 0x1C
ACCEL_DATA = 0x3B
GYRO_DATA = 0x43
POWER = 0x6B


class MPU6050:
    def __init__(self, bus_num=1, address=0x68):
        self.address = address
        self.bus = smbus2.SMBus(bus_num)

        self._write(POWER, 0x00)  # it starts asleep
        time.sleep(0.05)
        self._write(SAMPLE_RATE, 0x07)   # 125 Hz
        self._write(CONFIG, 0x03)        # 44 Hz low-pass filter
        self._write(GYRO_CONFIG, 0x00)   # +-250 deg/s
        self._write(ACCEL_CONFIG, 0x00)  # +-2 g

    def _write(self, register, value):
        self.bus.write_byte_data(self.address, register, value)

    def _read_xyz(self, register):
        # all 6 bytes at once, so x, y and z are from the same moment
        data = self.bus.read_i2c_block_data(self.address, register, 6)
        return struct.unpack('>hhh', bytes(data))

    def read_accel(self):
        """x, y, z in g."""
        return [v / 16384 for v in self._read_xyz(ACCEL_DATA)]

    def read_gyro(self):
        """x, y, z in rad/s."""
        return [radians(v / 131) for v in self._read_xyz(GYRO_DATA)]
