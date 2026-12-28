"""Talks to Feetech STS3215 servos over serial.

Packet: FF FF | id | length | instruction | params... | checksum
"""
import struct
import threading

import serial

PING = 0x01
READ = 0x02
WRITE = 0x03
SYNC_WRITE = 0x83
BROADCAST = 0xFE

# register addresses
TORQUE_ENABLE = 40
GOAL_POSITION = 42     # followed by goal time and goal speed, 2 bytes each
PRESENT_POSITION = 56
PRESENT_VOLTAGE = 62   # followed by temperature

MAX_TICKS = 4095


def build_packet(servo_id, instruction, params=b''):
    body = bytes([servo_id, len(params) + 2, instruction]) + bytes(params)
    checksum = ~sum(body) & 0xFF
    return b'\xff\xff' + body + bytes([checksum])


def goal_bytes(ticks, time_ms, speed):
    ticks = max(0, min(MAX_TICKS, int(ticks)))
    return struct.pack('<HHH', ticks, int(time_ms), int(speed))


class SCServoBus:
    def __init__(self, port='/dev/ttyACM0', baudrate=1000000, timeout=0.05):
        # all servos share one wire, so only one message at a time
        self.lock = threading.Lock()
        # exclusive, so two programs can't talk to the servos at once
        self.ser = serial.Serial(port=port, baudrate=baudrate, timeout=timeout, exclusive=True)

    def close(self):
        with self.lock:
            if self.ser.is_open:
                self.ser.close()

    def _send(self, servo_id, instruction, params=b'', reply=True):
        """Send a packet. Returns the reply data, or None if it failed."""
        with self.lock:
            self.ser.reset_input_buffer()
            self.ser.write(build_packet(servo_id, instruction, params))
            if not reply:
                return None

            header = self.ser.read(4)
            if len(header) < 4 or header[:2] != b'\xff\xff':
                return None
            length = header[3]
            data = self.ser.read(length)
            if len(data) < length or data[0] != 0:  # data[0] is the error byte
                return None
            return data[1:-1]  # drop error byte and checksum

    def ping(self, servo_id):
        return self._send(servo_id, PING) is not None

    def read(self, servo_id, address, length):
        return self._send(servo_id, READ, [address, length])

    def write(self, servo_id, address, data):
        self._send(servo_id, WRITE, bytes([address]) + bytes(data),
                   reply=servo_id != BROADCAST)

    def enable_torque(self, servo_id, on=True):
        self.write(servo_id, TORQUE_ENABLE, [1 if on else 0])

    def set_position(self, servo_id, ticks, time_ms=0, speed=0):
        self.write(servo_id, GOAL_POSITION, goal_bytes(ticks, time_ms, speed))

    def sync_set_positions(self, goals):
        """Move many servos at once. goals = [(id, ticks, time_ms, speed), ...]"""
        params = bytes([GOAL_POSITION, 6])
        for servo_id, ticks, time_ms, speed in goals:
            params += bytes([servo_id]) + goal_bytes(ticks, time_ms, speed)
        self._send(BROADCAST, SYNC_WRITE, params, reply=False)

    def read_position(self, servo_id):
        data = self.read(servo_id, PRESENT_POSITION, 2)
        return struct.unpack('<H', data)[0] if data else None

    def read_voltage_temp(self, servo_id):
        """Returns (volts, celsius)."""
        data = self.read(servo_id, PRESENT_VOLTAGE, 2)
        return (data[0] / 10, data[1]) if data else None
