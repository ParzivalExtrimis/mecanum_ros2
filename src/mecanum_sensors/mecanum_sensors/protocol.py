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
The sensor board protocol, version 1 (firmware/mecanum_sensor_esp32/README.md, "Protocol").

A frame is COBS(type, body, crc16) 0x00, with CRC-16/CCITT-FALSE over type and body sent
little-endian: the drive board's framing, with the sensor board's own message codes.
"""

from dataclasses import dataclass
import struct

PROTOCOL_VERSION = 1
BAUD = 921600

MSG_HELLO = 0x41
MSG_HELLO_REQ = 0x42
MSG_RANGES = 0x50

ST_OK, ST_NO_TARGET, ST_STALE, ST_FAULT = 0, 1, 2, 3
STATUS_NAMES = {ST_OK: 'ok', ST_NO_TARGET: 'no target', ST_STALE: 'stale', ST_FAULT: 'fault'}

ROLES = {0: 'front', 1: 'rear'}
# The order of the readings in RANGES.
SLOTS = (('ultrasonic', 'left'), ('ultrasonic', 'right'), ('cliff', 'left'), ('cliff', 'right'))

HELLO = struct.Struct('<HBBBBB')
RANGES = struct.Struct('<II' + 'HBB' * 4 + 'HHH')


def crc16(data):
    """Return the CRC-16/CCITT-FALSE of `data` (check value: b'123456789' -> 0x29B1)."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def cobs_encode(data):
    """COBS-encode `data`, without the 0x00 delimiter."""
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
    """COBS-decode one frame (without its delimiter); None if malformed."""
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


def encode_frame(msg_type, body=b''):
    """Return a complete frame, delimiter included."""
    payload = bytes([msg_type]) + body
    return cobs_encode(payload + struct.pack('<H', crc16(payload))) + b'\x00'


@dataclass(frozen=True)
class Hello:
    """A board's HELLO."""

    version: int
    firmware: str
    role: str
    ultrasonics: int
    cliffs: int


@dataclass(frozen=True)
class Reading:
    """One sensor's latest measurement, as the board reports it."""

    mm: int
    status: int
    count: int


@dataclass(frozen=True)
class Ranges:
    """One RANGES message."""

    seq: int
    millis: int
    readings: tuple
    us_checksum_errors: int
    i2c_errors: int
    rx_errors: int


def parse_payload(payload):
    """Return a Hello, a Ranges or None for a decoded payload (type, body, crc)."""
    if payload is None or len(payload) < 3:
        return None
    if crc16(payload[:-2]) != struct.unpack('<H', payload[-2:])[0]:
        return None
    kind, body = payload[0], payload[1:-2]
    if kind == MSG_HELLO and len(body) == HELLO.size:
        version, major, minor, role, ultrasonics, cliffs = HELLO.unpack(body)
        return Hello(version, f'{major}.{minor}', ROLES.get(role, f'unknown ({role})'),
                     ultrasonics, cliffs)
    if kind == MSG_RANGES and len(body) == RANGES.size:
        v = RANGES.unpack(body)
        readings = tuple(Reading(v[2 + 3 * k], v[3 + 3 * k], v[4 + 3 * k]) for k in range(4))
        return Ranges(v[0], v[1], readings, v[14], v[15], v[16])
    return None


def encode_hello(role, version=PROTOCOL_VERSION, firmware=(1, 0)):
    """Build a HELLO frame (for the fake board and the tests)."""
    code = {name: code for code, name in ROLES.items()}[role]
    return encode_frame(MSG_HELLO, HELLO.pack(version, firmware[0], firmware[1], code, 2, 2))


def encode_ranges(seq, millis, readings, errors=(0, 0, 0)):
    """Build a RANGES frame from four (mm, status, count) tuples."""
    flat = [x for reading in readings for x in reading]
    return encode_frame(MSG_RANGES, RANGES.pack(seq, millis, *flat, *errors))


class FrameReader:
    """Split a byte stream into messages; counts the frames that fail to decode."""

    def __init__(self):
        self._buf = bytearray()
        self.bad_frames = 0

    def feed(self, data):
        """Add bytes; return the messages completed by them."""
        self._buf += data
        messages = []
        while True:
            end = self._buf.find(b'\x00')
            if end < 0:
                break
            raw = bytes(self._buf[:end])
            del self._buf[:end + 1]
            if not raw:
                continue
            message = parse_payload(cobs_decode(raw))
            if message is None:
                self.bad_frames += 1
            else:
                messages.append(message)
        if len(self._buf) > 4096:   # no delimiter for far too long: resynchronize
            self._buf.clear()
            self.bad_frames += 1
        return messages
