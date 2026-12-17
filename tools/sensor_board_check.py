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
Bench check of a sensor board (firmware/mecanum_sensor_esp32), without ROS.

Reads the board's serial stream and prints its HELLO, then one line per second: the four
ranges with their status, the rate of new measurements per sensor, and the error counters.

    python3 tools/sensor_board_check.py --port /dev/ttyUSB0            # live, Ctrl-C to stop
    python3 tools/sensor_board_check.py --port /dev/ttyUSB0 --seconds 10

Close any serial monitor first: only one program can hold the port.
"""

import argparse
import struct
import sys
import time

import serial

MSG_HELLO, MSG_HELLO_REQ, MSG_RANGES = 0x41, 0x42, 0x50
STATUS = {0: 'ok', 1: 'no target', 2: 'stale', 3: 'FAULT'}
NAMES = ('us_left', 'us_right', 'cliff_left', 'cliff_right')
RANGES = struct.Struct('<II' + 'HBB' * 4 + 'HHH')
HELLO = struct.Struct('<HBBBBB')


def crc16(data):
    """CRC-16/CCITT-FALSE, as the firmware."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def cobs_encode(data):
    """COBS-encode a payload (no delimiter)."""
    out, block = bytearray(), bytearray()
    for byte in data:
        if byte == 0:
            out += bytes([len(block) + 1]) + block
            block = bytearray()
        else:
            block.append(byte)
            if len(block) == 254:
                out += b'\xff' + block
                block = bytearray()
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


def frame(msg_type, body=b''):
    """Build a complete frame with its CRC and 0x00 delimiter."""
    payload = bytes([msg_type]) + body
    return cobs_encode(payload + struct.pack('<H', crc16(payload))) + b'\x00'


def main():
    """Read the board and print its state once a second."""
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    ap.add_argument('--port', default='/dev/ttyUSB0')
    ap.add_argument('--baud', type=int, default=921600)
    ap.add_argument('--seconds', type=float, default=0.0, help='0 = until Ctrl-C')
    args = ap.parse_args()

    port = serial.Serial(args.port, args.baud, timeout=0.05)
    port.write(frame(MSG_HELLO_REQ))
    buf = bytearray()
    start = last_print = time.monotonic()
    last_counts, new = None, [0] * 4
    frames = bad = 0
    latest = None
    try:
        while not args.seconds or time.monotonic() - start < args.seconds:
            buf += port.read(512)
            while b'\x00' in buf:
                raw, _, rest = bytes(buf).partition(b'\x00')
                buf = bytearray(rest)
                payload = cobs_decode(raw) if raw else None
                if not payload or len(payload) < 3 or \
                        crc16(payload[:-2]) != struct.unpack('<H', payload[-2:])[0]:
                    bad += raw != b''
                    continue
                kind, body = payload[0], payload[1:-2]
                if kind == MSG_HELLO and len(body) == HELLO.size:
                    v, ma, mi, role, nu, nc = HELLO.unpack(body)
                    print(f'HELLO protocol {v} firmware {ma}.{mi} role '
                          f'{"front" if role == 0 else "rear" if role == 1 else role} '
                          f'ultrasonics {nu} cliffs {nc}')
                elif kind == MSG_RANGES and len(body) == RANGES.size:
                    frames += 1
                    latest = RANGES.unpack(body)
                    counts = latest[4:14:3]
                    if last_counts is not None:
                        new = [n + ((c - p) & 0xFF) for n, c, p in zip(new, counts, last_counts)]
                    last_counts = counts
                else:
                    bad += 1
            now = time.monotonic()
            if now - last_print >= 1.0 and latest:
                dt = now - last_print
                cells = []
                for k, name in enumerate(NAMES):
                    mm, st = latest[2 + 3 * k], latest[3 + 3 * k]
                    state = STATUS.get(st, st)
                    cells.append(f'{name} {mm:5d} mm {state:9s} {new[k] / dt:4.1f} Hz')
                print(' | '.join(cells) + f' | frames {frames / dt:4.1f} Hz bad {bad} '
                      f'us_csum {latest[14]} i2c {latest[15]} rx {latest[16]}')
                sys.stdout.flush()
                last_print, frames, new = now, 0, [0] * 4
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
