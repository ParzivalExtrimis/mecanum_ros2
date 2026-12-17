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
Host side of one sensor board (firmware/mecanum_sensor_esp32): its ranges on ROS topics.

One node per board, parameter `role` front or rear. It publishes, on the sensor contract of
docs/plan.md, with the frames of mecanum_description:
  /ultrasonic/<role>_left, /ultrasonic/<role>_right   sensor_msgs/Range, ULTRASOUND
  /cliff/<role>_left, /cliff/<role>_right             sensor_msgs/Range, INFRARED

Each topic carries one message per new measurement (about 10 Hz for the ultrasonics, 20 Hz for
the cliff sensors), stamped on receipt. "No target" is published as +inf (REP 117), which the
safety gate reads as a drop for a cliff sensor. A stale or faulted sensor is not published, so
the gate's lost-sensor watchdogs stop the robot; this node has no safety logic of its own.

The board must answer HELLO with the expected role and protocol version before anything is
published, so a swapped cable fails loudly instead of swapping front and rear. A port that
fails, or a link that stays silent for `reconnect_after` seconds, is closed and reopened every
second: the board survives a USB hub reset or a replug.

    ros2 run mecanum_sensors sensor_hub --ros-args -p role:=front -p port:=/dev/mecanum_front
"""

import math
import time

from mecanum_sensors import protocol
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Range
import serial

KINDS = {
    # kind: (topic prefix, frame prefix, radiation type, parameter prefix, defaults)
    'ultrasonic': ('/ultrasonic', 'ultrasonic_', Range.ULTRASOUND,
                   (1.047198, 0.03, 4.5)),       # DFRobot A02YYUW: 60 deg, 3 cm .. 4.5 m
    'cliff': ('/cliff', 'cliff_tof_', Range.INFRARED,
              (0.436332, 0.03, 2.0)),            # VL53L0X: 25 deg, 3 cm .. 2 m
}


class SensorHub(Node):
    """Read one sensor board and publish its four ranges."""

    def __init__(self):
        super().__init__('sensor_hub')
        p = self.declare_parameter
        self.role = p('role', 'front').value
        if self.role not in protocol.ROLES.values():
            raise ValueError(f"role must be 'front' or 'rear', not '{self.role}'")
        self.port_name = p('port', f'/dev/mecanum_{self.role}').value
        self.baud = int(p('baud', protocol.BAUD).value)
        self.reconnect_after = float(p('reconnect_after', 2.0).value)
        self.stats_period = float(p('stats_period', 30.0).value)

        limits = {kind: tuple(float(p(f'{kind}_{name}', value).value) for name, value in
                              zip(('field_of_view', 'min_range', 'max_range'), defaults))
                  for kind, (_, _, _, defaults) in KINDS.items()}
        self.outputs = []
        for kind, side in protocol.SLOTS:
            topic_prefix, frame_prefix, radiation, _ = KINDS[kind]
            position = f'{self.role}_{side}'
            msg = Range()
            msg.header.frame_id = f'{frame_prefix}{position}_link'
            msg.radiation_type = radiation
            msg.field_of_view, msg.min_range, msg.max_range = limits[kind]
            self.outputs.append(
                (self.create_publisher(Range, f'{topic_prefix}/{position}', 10), msg))

        self.port = None
        self.reader = protocol.FrameReader()
        self.hello = None
        self.last_counts = None
        self.last_rx = 0.0
        self.next_open = 0.0
        self.next_hello_req = 0.0
        self.published = [0] * 4
        self.last_stats = time.monotonic()
        self.last_ranges = None
        self.create_timer(0.01, self._poll)

    # -- link ------------------------------------------------------------------------------

    def _open(self, now):
        self.next_open = now + 1.0
        try:
            self.port = serial.Serial(self.port_name, self.baud, timeout=0)
        except (serial.SerialException, OSError) as err:
            self.get_logger().warn(f'{self.port_name}: {err}; retrying every second',
                                   throttle_duration_sec=10.0)
            self.port = None
            return
        self.reader = protocol.FrameReader()
        self.hello = None
        self.last_counts = None
        self.last_rx = now
        self.next_hello_req = 0.0
        self.get_logger().info(f'{self.port_name} open, waiting for the {self.role} board')

    def _close(self, reason):
        self.get_logger().warn(f'{self.port_name}: {reason}; reconnecting')
        try:
            self.port.close()
        except (serial.SerialException, OSError):
            pass
        self.port = None
        self.hello = None

    def _poll(self):
        now = time.monotonic()
        if self.port is None:
            if now >= self.next_open:
                self._open(now)
            return
        try:
            if self.hello is None and now >= self.next_hello_req:
                self.next_hello_req = now + 0.25
                self.port.write(protocol.encode_frame(protocol.MSG_HELLO_REQ))
            data = self.port.read(4096)
        except (serial.SerialException, OSError) as err:
            self._close(str(err))
            return
        if data:
            self.last_rx = now
            for message in self.reader.feed(data):
                self._handle(message, now)
        elif now - self.last_rx > self.reconnect_after:
            self._close(f'silent for {self.reconnect_after:.1f} s')
        if now - self.last_stats >= self.stats_period:
            self._log_stats(now)

    # -- messages --------------------------------------------------------------------------

    def _handle(self, message, now):
        if isinstance(message, protocol.Hello):
            if message.version != protocol.PROTOCOL_VERSION or message.role != self.role:
                self.get_logger().error(
                    f'{self.port_name} is the {message.role} board (protocol '
                    f'{message.version}), expected the {self.role} board (protocol '
                    f'{protocol.PROTOCOL_VERSION}): nothing is published from it',
                    throttle_duration_sec=5.0)
                self.hello = None
                return
            if self.hello is None:
                self.get_logger().info(
                    f'{self.role} board on {self.port_name}: firmware {message.firmware}, '
                    f'protocol {message.version}')
            self.hello = message
            return
        if self.hello is None:
            return
        self.last_ranges = message
        counts = [r.count for r in message.readings]
        if self.last_counts is not None:
            stamp = self.get_clock().now().to_msg()
            for k, reading in enumerate(message.readings):
                if counts[k] == self.last_counts[k]:
                    continue
                if reading.status == protocol.ST_OK:
                    value = reading.mm / 1000.0
                elif reading.status == protocol.ST_NO_TARGET:
                    value = math.inf
                else:
                    continue    # stale or faulted: not published, the gate's watchdog acts
                publisher, msg = self.outputs[k]
                msg.header.stamp = stamp
                msg.range = value
                publisher.publish(msg)
                self.published[k] += 1
        self.last_counts = counts

    def _log_stats(self, now):
        dt = now - self.last_stats
        rates = ', '.join(f'{kind}_{side} {n / dt:.1f} Hz'
                          for (kind, side), n in zip(protocol.SLOTS, self.published))
        last = self.last_ranges
        errors = (f'board errors: ultrasonic checksum {last.us_checksum_errors}, '
                  f'i2c {last.i2c_errors}, rx {last.rx_errors}' if last else 'no data')
        self.get_logger().info(f'{rates}; bad frames {self.reader.bad_frames}; {errors}')
        self.published = [0] * 4
        self.last_stats = now


def main(args=None):
    rclpy.init(args=args)
    node = SensorHub()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
