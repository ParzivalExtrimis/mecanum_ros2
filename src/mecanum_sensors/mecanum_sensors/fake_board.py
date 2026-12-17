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
A fake sensor board on a pseudo-terminal, for tests and dry runs without the hardware.

It speaks protocol version 1 as firmware/mecanum_sensor_esp32 does: HELLO at start, every
second and on request, then RANGES at 20 Hz. The ultrasonics report a new value at 10 Hz and
the cliff sensors at 20 Hz. The ranges are fixed: ultrasonics 1.0 m, cliffs 0.12 m.

    ros2 run mecanum_sensors fake_sensor_board --link /tmp/fake_front --role front
    ros2 run mecanum_sensors sensor_hub --ros-args -p role:=front -p port:=/tmp/fake_front

SIGUSR1 toggles a faulted left cliff sensor (it stops being published). SIGUSR2 toggles a mute
link (nothing sent), as a pulled cable.
"""

import argparse
import os
import pty
import select
import signal
import sys
import time
import tty

from mecanum_sensors import protocol


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--link', required=True, help='Symlink to create to the pty')
    parser.add_argument('--role', choices=('front', 'rear'), default='front')
    parser.add_argument('--ultrasonic-mm', type=int, default=1000)
    parser.add_argument('--cliff-mm', type=int, default=120)
    args = parser.parse_args(argv)

    master, slave = pty.openpty()
    tty.setraw(slave)
    # Never block on a full pty (nobody reading): drop the frame, as the firmware does.
    os.set_blocking(master, False)
    if os.path.lexists(args.link):
        os.unlink(args.link)
    os.symlink(os.ttyname(slave), args.link)
    flags = {'fault': False, 'mute': False, 'stop': False}

    def toggle(name):
        def handler(*_):
            flags[name] = not flags[name]
            print(f'fake_sensor_board: {name} {"on" if flags[name] else "off"}', flush=True)
        return handler

    signal.signal(signal.SIGUSR1, toggle('fault'))
    signal.signal(signal.SIGUSR2, toggle('mute'))
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: flags.update(stop=True))
    print(f'fake_sensor_board: {args.role} board on {args.link} -> {os.ttyname(slave)}',
          flush=True)

    counts = [0, 0, 0, 0]
    seq = 0
    start = time.monotonic()
    next_ranges = next_hello = start

    def send(frame):
        if not flags['mute']:
            try:
                os.write(master, frame)
            except OSError:
                pass

    send(protocol.encode_hello(args.role))
    try:
        while not flags['stop']:
            ready = select.select([master], [], [], 0.01)[0]
            if ready:
                try:
                    data = os.read(master, 4096)
                except OSError:
                    data = b''
                # The host only ever sends HELLO_REQ: answer any complete frame with a HELLO.
                if b'\x00' in data:
                    send(protocol.encode_hello(args.role))
            now = time.monotonic()
            if now >= next_hello:
                next_hello += 1.0
                send(protocol.encode_hello(args.role))
            if now >= next_ranges:
                next_ranges += 0.05
                if seq % 2 == 0:
                    counts[0] = (counts[0] + 1) & 0xFF
                    counts[1] = (counts[1] + 1) & 0xFF
                counts[2] = (counts[2] + 1) & 0xFF
                counts[3] = (counts[3] + 1) & 0xFF
                cliff_left = (0, protocol.ST_FAULT, 0) if flags['fault'] else \
                    (args.cliff_mm, protocol.ST_OK, counts[2])
                readings = ((args.ultrasonic_mm, protocol.ST_OK, counts[0]),
                            (args.ultrasonic_mm, protocol.ST_OK, counts[1]),
                            cliff_left,
                            (args.cliff_mm, protocol.ST_OK, counts[3]))
                send(protocol.encode_ranges(seq, int((now - start) * 1000), readings))
                seq += 1
    finally:
        if os.path.islink(args.link):
            os.unlink(args.link)
    return 0


if __name__ == '__main__':
    sys.exit(main())
