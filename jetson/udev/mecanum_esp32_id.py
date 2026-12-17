#!/usr/bin/env python3
# Copyright 2026 Aryan Hegde
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
Tell the robot's three ESP32 boards apart by asking each one who it is.

The drive board and the rear sensor board both use a CH340 USB bridge, which has no serial
number, so their USB names are identical. Each firmware answers a HELLO request: the drive's
HELLO (0x01, docs/hardware_drive_test.md) or the sensor board's (0x41, with its role,
firmware/mecanum_sensor_esp32/README.md). This script sends both requests and prints the
board's name: drive, front or rear.

udev (99-mecanum-esp32.rules) runs it when a board is plugged in and makes the symlink
/dev/mecanum_<name>. By hand:

    mecanum_esp32_id.py /dev/ttyUSB0      # prints drive, front or rear; exit 1 if unknown
    mecanum_esp32_id.py --list            # every /dev/ttyUSB* and /dev/ttyACM*

Standard library only (udev runs it outside any ROS or Python environment). Do not run it on
a port that ROS has open: opening the port can reset the board.
"""

import glob
import os
import select
import struct
import sys
import termios
import time

BAUD = termios.B921600
TIMEOUT_S = 2.5
DRIVE_HELLO, DRIVE_HELLO_REQ, DRIVE_HELLO_LEN = 0x01, 0x02, 13
SENSOR_HELLO, SENSOR_HELLO_REQ, SENSOR_HELLO_LEN = 0x41, 0x42, 7
ROLES = {0: 'front', 1: 'rear'}


def crc16(data):
    """CRC-16/CCITT-FALSE, as both firmwares."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def cobs_encode(data):
    """COBS-encode a short payload (under 254 bytes), without the delimiter."""
    out, block = bytearray(), bytearray()
    for byte in data:
        if byte == 0:
            out += bytes([len(block) + 1]) + block
            block = bytearray()
        else:
            block.append(byte)
    return bytes(out + bytes([len(block) + 1]) + block)


def cobs_decode(data):
    """COBS-decode a frame; None if malformed."""
    out, i = bytearray(), 0
    while i < len(data):
        code = data[i]
        if code == 0 or i + code > len(data):
            return None
        out += data[i + 1:i + code]
        i += code
        if code < 0xFF and i < len(data):
            out.append(0)
    return bytes(out)


def request(msg_type):
    """Build a body-less request frame."""
    payload = bytes([msg_type])
    return cobs_encode(payload + struct.pack('<H', crc16(payload))) + b'\x00'


def classify(payload):
    """Return the board name for a valid HELLO payload, else None."""
    if len(payload) < 3 or crc16(payload[:-2]) != struct.unpack('<H', payload[-2:])[0]:
        return None
    kind, body = payload[0], payload[1:-2]
    if kind == DRIVE_HELLO and len(body) == DRIVE_HELLO_LEN:
        return 'drive'
    if kind == SENSOR_HELLO and len(body) == SENSOR_HELLO_LEN:
        return ROLES.get(body[4])
    return None


def open_raw(path):
    """Open a serial port raw at 921600 baud, without dropping DTR/RTS on close."""
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    attrs = termios.tcgetattr(fd)
    attrs[0] = 0                                                    # iflag
    attrs[1] = 0                                                    # oflag
    attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL         # cflag, no HUPCL
    attrs[3] = 0                                                    # lflag
    attrs[4] = attrs[5] = BAUD
    attrs[6][termios.VMIN], attrs[6][termios.VTIME] = 0, 0
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    return fd


def identify(path, timeout=TIMEOUT_S):
    """Return 'drive', 'front', 'rear' or None for the board on `path`."""
    fd = open_raw(path)
    try:
        buf = bytearray()
        start = last_req = 0.0
        start = time.monotonic()
        while time.monotonic() - start < timeout:
            now = time.monotonic()
            if now - last_req > 0.25:   # a board that just reset needs a moment to listen
                last_req = now
                try:
                    os.write(fd, request(DRIVE_HELLO_REQ) + request(SENSOR_HELLO_REQ))
                except OSError:
                    pass
            if select.select([fd], [], [], 0.05)[0]:
                try:
                    buf += os.read(fd, 4096)
                except OSError:
                    continue
            while b'\x00' in buf:
                raw, _, rest = bytes(buf).partition(b'\x00')
                buf = bytearray(rest)
                payload = cobs_decode(raw) if raw else None
                name = classify(payload) if payload else None
                if name:
                    return name
        return None
    finally:
        os.close(fd)


def main(argv):
    """Identify one port (udev) or list every port."""
    if len(argv) == 2 and argv[1] != '--list':
        path = argv[1] if argv[1].startswith('/') else '/dev/' + argv[1]
        name = identify(path)
        if not name:
            return 1
        print(name)
        return 0
    if len(argv) == 2:
        for path in sorted(glob.glob('/dev/ttyUSB*') + glob.glob('/dev/ttyACM*')):
            try:
                name = identify(path) or 'unknown'
            except OSError as err:
                name = f'error: {err}'
            print(f'{path}: {name}')
        return 0
    print(__doc__.strip().split('\n\n')[2], file=sys.stderr)
    return 2


if __name__ == '__main__':
    sys.exit(main(sys.argv))
