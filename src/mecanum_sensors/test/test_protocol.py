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

"""The sensor board protocol against the firmware README's table."""

from mecanum_sensors import protocol


def test_crc_check_value():
    assert protocol.crc16(b'123456789') == 0x29B1


def test_cobs_round_trip_with_zeros_and_long_runs():
    for data in (b'', b'\x00', b'\x00\x00', b'\x01\x00\x02', bytes(range(1, 255)) * 2,
                 bytes(300)):
        encoded = protocol.cobs_encode(data)
        assert b'\x00' not in encoded
        assert protocol.cobs_decode(encoded) == data


def test_sizes_match_the_readme():
    assert protocol.HELLO.size == 7
    assert protocol.RANGES.size == 30


def test_hello_request_bytes():
    # The same bytes jetson/udev/mecanum_esp32_id.py sends.
    assert protocol.encode_frame(protocol.MSG_HELLO_REQ) == bytes.fromhex('04427689 00')


def test_hello_and_ranges_round_trip_through_the_reader():
    readings = ((1000, protocol.ST_OK, 1), (0, protocol.ST_NO_TARGET, 2),
                (120, protocol.ST_OK, 3), (0, protocol.ST_FAULT, 0))
    stream = protocol.encode_hello('rear') + protocol.encode_ranges(7, 1234, readings, (1, 2, 3))
    reader = protocol.FrameReader()
    hello, ranges = reader.feed(stream[:5]) + reader.feed(stream[5:])
    assert hello.role == 'rear' and hello.version == 1 and hello.firmware == '1.0'
    assert ranges.seq == 7 and ranges.millis == 1234
    assert [(r.mm, r.status, r.count) for r in ranges.readings] == list(readings)
    assert (ranges.us_checksum_errors, ranges.i2c_errors, ranges.rx_errors) == (1, 2, 3)
    assert reader.bad_frames == 0


def test_a_corrupt_frame_is_counted_and_the_next_one_still_reads():
    good = protocol.encode_hello('front')
    bad = bytearray(good)
    bad[2] ^= 0xFF
    reader = protocol.FrameReader()
    messages = reader.feed(b'\x13\x37' + bytes(bad) + good)
    assert [m.role for m in messages] == ['front']
    assert reader.bad_frames == 1   # the noise runs into the corrupt frame: one bad frame
