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
Confirm every sensor, motor and application of the real robot, one stage at a time (no L2).

Run it beside the hardware bringup, on the same ROS_DOMAIN_ID. Each stage prints PASS or FAIL
per item and ends with a summary; the exit code is the number of failures.

topics   (passive, beside hardware.launch.py) every sensor topic arrives at its rate, in its
         frame, with plausible values; the drive reports without faults; the safety gate
         is not blocking for a lost sensor.
sensors  (interactive, beside hardware.launch.py) the operator holds a hand in front of each
         ultrasonic, and under each cliff sensor, in turn; the tool checks that exactly the
         named sensor responded. Catches swapped left/right or front/rear.
lidar    (interactive, beside hardware.launch.py) a box about 1 m straight ahead must show
         straight ahead in /scan; the scan must cover only the front slot.
motors   (interactive, ROBOT ON BLOCKS, beside drive_test.launch.py, which gates on the drive
         only: on blocks the cliff sensors see a drop and hardware.launch.py's gate would
         block) drives forward, strafe left and rotate counter-clockwise slowly, checks each
         wheel's measured speed against the commanded one, then checks that all wheels stop.
apps     (passive, beside hardware.launch.py and hardware_apps.launch.py mode:=<mode>) the
         EKF's /odom and TF odom -> base_footprint; for mapping and the Nav2 modes, /map and TF
         map -> odom; every lifecycle node of the mode active; the mode's plain nodes running.
         Sends nothing: --mode names the mode that was started, --teleop ps5 if it was.

    python3 tools/hardware_check.py topics
    python3 tools/hardware_check.py sensors
    python3 tools/hardware_check.py lidar
    python3 tools/hardware_check.py motors
    python3 tools/hardware_check.py apps --mode navigation

Tolerances are STAND-INs (named constants below).
"""

import argparse
import math
import sys
import time

from geometry_msgs.msg import TwistStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from mecanum_interfaces.msg import DriveState, SafetyState
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import JointState, LaserScan, Range
import tf2_ros

POSITIONS = ('front_left', 'front_right', 'rear_left', 'rear_right')
RANGE_TOPICS = {f'/ultrasonic/{p}': ('ultrasonic', p) for p in POSITIONS}
RANGE_TOPICS.update({f'/cliff/{p}': ('cliff', p) for p in POSITIONS})

# STAND-IN tolerances.
RATE_BANDS = {'ultrasonic': (7.0, 13.0), 'cliff': (15.0, 25.0), 'scan': (7.0, 13.0),
              'joint_states': (40.0, 60.0), 'odom': (40.0, 60.0)}
CLIFF_FLOOR_BAND = (0.06, 0.169)     # floor seen by a cliff sensor at rest; 0.169 = gate's drop
ULTRASONIC_NEAR = 0.25               # a hand at about 10 cm reads below this
CLIFF_NEAR = 0.07                    # a hand 3-5 cm under the sensor reads below this
SCAN_HALF_ANGLE = 1.745              # config/scan_bounds.yaml
BOX_RANGE = (0.6, 1.4)
BOX_MAX_BEARING = math.radians(10.0)
WHEEL_SPEED_RATIO = (0.7, 1.3)
WHEEL_RADIUS = 0.1025                # mecanum_controllers config/controllers.yaml
LXLY = 0.451                         # sum_of_robot_center_projection_on_X_Y_axis
WHEELS = ('front_left_wheel_joint', 'front_right_wheel_joint', 'rear_left_wheel_joint',
          'rear_right_wheel_joint')
# Wheel speed signs per pattern (vx, vy, wz), as tools/drive_monitor.py.
SIGNS = {'front_left_wheel_joint': (1, -1, -1), 'front_right_wheel_joint': (1, 1, 1),
         'rear_left_wheel_joint': (1, 1, -1), 'rear_right_wheel_joint': (1, -1, 1)}
PATTERNS = (('forward', (0.08, 0.0, 0.0)), ('strafe left', (0.0, 0.08, 0.0)),
            ('rotate counter-clockwise', (0.0, 0.0, 0.25)))

# The apps stage: what each mode of hardware_apps.launch.py runs (lifecycle nodes must be
# active; plain nodes must exist), and whether it publishes /map and map -> odom.
NAV2_LIFECYCLE = ['controller_server', 'smoother_server', 'planner_server', 'behavior_server',
                  'velocity_smoother', 'collision_monitor', 'bt_navigator', 'waypoint_follower']
LOCALIZATION_LIFECYCLE = ['map_server', 'amcl']
APPS = {
    'mapping': {'lifecycle': ['slam_toolbox'], 'nodes': [], 'map': True},
    'navigation': {'lifecycle': LOCALIZATION_LIFECYCLE + NAV2_LIFECYCLE,
                   'nodes': ['range_relay'], 'map': True},
    'washroom': {'lifecycle': LOCALIZATION_LIFECYCLE + NAV2_LIFECYCLE + ['docking_server'],
                 'nodes': ['range_relay'], 'map': True},
    'booth': {'lifecycle': LOCALIZATION_LIFECYCLE,
              'nodes': ['demo_supervisor', 'segment_driver', 'health_monitor',
                        'rosbridge_websocket', 'panel_server'], 'map': True},
    'none': {'lifecycle': [], 'nodes': [], 'map': False},
}
TELEOP_NODES = {'ps5': ['game_controller_node', 'teleop_twist_joy_node'], 'none': []}


class Recorder:
    """Subscribe to every topic the checks need and keep counts and the latest messages."""

    def __init__(self, node):
        self.node = node
        self.count = {}
        self.last = {}
        for topic in RANGE_TOPICS:
            self._sub(Range, topic, qos_profile_sensor_data)
        self._sub(LaserScan, '/scan', qos_profile_sensor_data)
        self._sub(JointState, '/joint_states', qos_profile_sensor_data)
        self._sub(SafetyState, '/safety/state', 10)
        self._sub(DriveState, '/drive/state', 50)
        self._sub(Odometry, '/odom', 50)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._sub(OccupancyGrid, '/map', latched)

    def _sub(self, msg_type, topic, qos):
        self.count[topic] = 0

        def callback(msg, t=topic):
            self.count[t] += 1
            self.last[t] = msg
        self.node.create_subscription(msg_type, topic, callback, qos)

    def spin_for(self, seconds, until=None):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.02)
            if until and until():
                return True
        return False

    def reset_counts(self):
        for topic in self.count:
            self.count[topic] = 0


class Report:
    """Collect PASS/FAIL lines."""

    def __init__(self):
        self.failures = 0

    def item(self, ok, name, detail):
        self.failures += 0 if ok else 1
        print(f'  {"PASS" if ok else "FAIL"}  {name}: {detail}', flush=True)

    def summary(self):
        print(f'\n{"ALL PASS" if not self.failures else f"{self.failures} FAILED"}', flush=True)
        return self.failures


def fmt_range(value):
    return 'inf' if math.isinf(value) else f'{value:.3f} m'


def stage_topics(rec, report, args):
    print(f'Listening for {args.seconds:.0f} s ...', flush=True)
    rec.spin_for(1.0)
    rec.reset_counts()
    rec.spin_for(args.seconds)
    for topic, (kind, pos) in RANGE_TOPICS.items():
        if not args.include_rear and pos.startswith('rear') or \
                not args.include_front and pos.startswith('front'):
            continue
        rate = rec.count[topic] / args.seconds
        lo, hi = RATE_BANDS[kind]
        msg = rec.last.get(topic)
        if msg is None:
            report.item(False, topic, 'no messages')
            continue
        frame = ('ultrasonic_' if kind == 'ultrasonic' else 'cliff_tof_') + pos + '_link'
        detail = f'{rate:.1f} Hz, frame {msg.header.frame_id}, last {fmt_range(msg.range)}'
        ok = lo <= rate <= hi and msg.header.frame_id == frame
        if kind == 'cliff':
            ok = ok and CLIFF_FLOOR_BAND[0] <= msg.range <= CLIFF_FLOOR_BAND[1]
            detail += f' (floor expected {CLIFF_FLOOR_BAND[0]}..{CLIFF_FLOOR_BAND[1]} m)'
        report.item(ok, topic, detail)
    if args.include_lidar:
        scan = rec.last.get('/scan')
        rate = rec.count['/scan'] / args.seconds
        if scan is None:
            report.item(False, '/scan', 'no messages')
        else:
            finite = sum(1 for r in scan.ranges if math.isfinite(r) and r > 0.0)
            ok = (RATE_BANDS['scan'][0] <= rate <= RATE_BANDS['scan'][1]
                  and scan.header.frame_id == 'lidar_2d_link' and finite > 0.3 * len(scan.ranges)
                  and abs(scan.angle_min + SCAN_HALF_ANGLE) < 0.05
                  and abs(scan.angle_max - SCAN_HALF_ANGLE) < 0.05)
            report.item(ok, '/scan', f'{rate:.1f} Hz, frame {scan.header.frame_id}, '
                        f'{math.degrees(scan.angle_min):.0f}..{math.degrees(scan.angle_max):.0f}'
                        f' deg, {finite}/{len(scan.ranges)} returns')
    js = rec.last.get('/joint_states')
    rate = rec.count['/joint_states'] / args.seconds
    lo, hi = RATE_BANDS['joint_states']
    names_ok = js is not None and all(w in js.name for w in WHEELS)
    report.item(js is not None and lo <= rate <= hi and names_ok, '/joint_states',
                f'{rate:.1f} Hz, wheels {"all present" if names_ok else "MISSING"}')
    drive = rec.last.get('/drive/state')
    if drive is None:
        report.item(False, '/drive/state', 'no messages')
    else:
        report.item(drive.faults == 0, '/drive/state',
                    f'mode {drive.mode}, faults 0x{drive.faults:x}, host rx errors '
                    f'{drive.host_rx_errors}, mcu rx errors {drive.mcu_rx_errors}')
    safety = rec.last.get('/safety/state')
    if safety is None:
        report.item(False, '/safety/state', 'no messages')
    else:
        lost = [r for r in safety.reasons if 'lost' in r]
        report.item(not lost, '/safety/state',
                    f'stopped {safety.stopped}, reasons {list(safety.reasons) or "none"}')


def stage_sensors(rec, report, args):
    rec.spin_for(1.0)
    for topic, (kind, pos) in RANGE_TOPICS.items():
        if not args.include_rear and pos.startswith('rear') or \
                not args.include_front and pos.startswith('front'):
            continue
        side = pos.replace('_', ' ')
        if kind == 'ultrasonic':
            action = f'Hold a flat hand about 10 cm in front of the {side} ULTRASONIC'
            near = ULTRASONIC_NEAR
        else:
            action = (f'Hold a hand 3 to 5 cm under the {side} CLIFF sensor '
                      '(or a card, from below)')
            near = CLIFF_NEAR
        input(f'\n{action}, then press Enter and keep it there ... ')
        responded = {}

        def check():
            for t, (k, _) in RANGE_TOPICS.items():
                m = rec.last.get(t)
                limit = ULTRASONIC_NEAR if k == 'ultrasonic' else CLIFF_NEAR
                if m is not None and math.isfinite(m.range) and m.range < limit:
                    responded[t] = m.range
            return topic in responded
        rec.last.clear()
        found = rec.spin_for(10.0, until=check)
        rec.spin_for(0.5, until=lambda: check() and False)
        others = sorted(t for t in responded
                        if t != topic and RANGE_TOPICS[t][0] == kind)
        if found and not others:
            report.item(True, topic, f'responded ({fmt_range(responded[topic])} < {near} m)')
        elif found:
            report.item(False, topic,
                        f'responded, but so did {others}: beams overlap or crosstalk')
        else:
            report.item(False, topic, f'did not respond within 10 s; responded instead: '
                        f'{sorted(responded) or "nothing"} (swapped wiring?)')
        input('Remove your hand, then press Enter ... ')


def stage_lidar(rec, report, args):
    input('\nClear the area in front of the robot. Put a box (at least 20 cm wide) about 1 m '
          'straight ahead of the front face, then press Enter ... ')
    rec.last.pop('/scan', None)
    if not rec.spin_for(3.0, until=lambda: '/scan' in rec.last):
        report.item(False, '/scan', 'no scan')
        return
    scan = rec.last['/scan']
    best = None
    for i, r in enumerate(scan.ranges):
        bearing = scan.angle_min + i * scan.angle_increment
        if math.isfinite(r) and BOX_RANGE[0] <= r <= BOX_RANGE[1] and abs(bearing) < math.pi / 2:
            if best is None or abs(bearing) < abs(best[1]):
                best = (r, bearing)
    if best is None:
        report.item(False, 'box ahead', f'no return between {BOX_RANGE} m within +-90 deg')
    else:
        r, bearing = best
        report.item(abs(bearing) <= BOX_MAX_BEARING, 'box ahead',
                    f'nearest-to-ahead return {r:.2f} m at {math.degrees(bearing):+.1f} deg '
                    f'(must be within +-{math.degrees(BOX_MAX_BEARING):.0f} deg; about 180 deg '
                    'or a mirror image means the C1 is mounted rotated or inverted)')
    input("Move the box about 1 m to the robot's LEFT front (about 45 deg left), then press "
          'Enter ... ')
    rec.last.pop('/scan', None)
    rec.spin_for(3.0, until=lambda: '/scan' in rec.last)
    scan = rec.last.get('/scan')
    hits = [scan.angle_min + i * scan.angle_increment for i, r in enumerate(scan.ranges)
            if scan and math.isfinite(r) and BOX_RANGE[0] <= r <= BOX_RANGE[1]] if scan else []
    left = [b for b in hits if math.radians(20) < b < math.radians(70)]
    report.item(bool(left), 'box to the left',
                f'{len(left)} returns at +20..+70 deg (left is positive; none means mirrored)')


def stage_motors(rec, report, args):
    print('\nThe robot MUST be on blocks with every wheel off the ground.')
    if input('Type "blocks" to confirm: ').strip() != 'blocks':
        print('Not confirmed; nothing driven.')
        report.item(False, 'motors', 'not run (blocks not confirmed)')
        return
    pub = rec.node.create_publisher(TwistStamped, '/cmd_vel', 10)
    rec.spin_for(1.0)

    def send(vx, vy, wz):
        msg = TwistStamped()
        msg.header.stamp = rec.node.get_clock().now().to_msg()
        msg.header.frame_id = 'base_footprint'
        msg.twist.linear.x, msg.twist.linear.y, msg.twist.angular.z = vx, vy, wz
        pub.publish(msg)

    def drive(cmd, seconds):
        samples = {w: [] for w in WHEELS}
        end = time.monotonic() + seconds
        next_send = 0.0
        while time.monotonic() < end:
            now = time.monotonic()
            if now >= next_send:
                next_send = now + 0.05
                send(*cmd)
            rclpy.spin_once(rec.node, timeout_sec=0.01)
            js = rec.last.get('/joint_states')
            if js and end - now < seconds / 2:
                for w in WHEELS:
                    if w in js.name and js.velocity:
                        samples[w].append(js.velocity[js.name.index(w)])
        return {w: sum(v) / len(v) if v else float('nan') for w, v in samples.items()}

    try:
        for name, (vx, vy, wz) in PATTERNS:
            input(f'\nNext: {name} for 3 s, slowly. Press Enter to start ... ')
            speeds = drive((vx, vy, wz), 3.0)
            send(0.0, 0.0, 0.0)
            for wheel in WHEELS:
                sx, sy, sz = SIGNS[wheel]
                expected = (sx * vx + sy * vy + sz * wz * LXLY) / WHEEL_RADIUS
                got = speeds[wheel]
                ratio = got / expected if expected else float('nan')
                ok = math.isfinite(ratio) and WHEEL_SPEED_RATIO[0] <= ratio <= WHEEL_SPEED_RATIO[1]
                report.item(ok, f'{name}: {wheel}',
                            f'measured {got:+.2f} rad/s, expected {expected:+.2f} (ratio '
                            f'{ratio:.2f})')
            seen = input('Did every wheel turn the way that motion needs (y/n)? ').strip()
            report.item(seen.lower().startswith('y'), f'{name}: operator', f'answered {seen!r}')
            drive_state = rec.last.get('/drive/state')
            if drive_state is not None:
                report.item(drive_state.faults == 0, f'{name}: drive faults',
                            f'0x{drive_state.faults:x}')
        # Stop: no more commands; the controller's reference timeout (0.25 s) zeroes the wheels.
        drive((0.08, 0.0, 0.0), 2.0)
        stop_start = time.monotonic()

        def stopped():
            js = rec.last.get('/joint_states')
            return bool(js and js.velocity and all(abs(v) < 0.05 for v in js.velocity))
        rec.spin_for(0.1)
        ok = rec.spin_for(2.0, until=stopped)
        report.item(ok, 'stop on command loss',
                    f'all wheels below 0.05 rad/s after {time.monotonic() - stop_start:.2f} s'
                    if ok else 'wheels still turning 2 s after the commands stopped')
    finally:
        for _ in range(5):
            send(0.0, 0.0, 0.0)
            time.sleep(0.02)


def lifecycle_state(node, name, timeout=3.0):
    """Return the lifecycle state label of /<name>, or why there is none."""
    client = node.create_client(GetState, f'/{name}/get_state')
    try:
        if not client.wait_for_service(timeout_sec=timeout):
            return None, 'no get_state service'
        future = client.call_async(GetState.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
        if not future.done() or future.result() is None:
            return None, 'get_state did not answer'
        state = future.result().current_state
        return state.id, state.label
    finally:
        node.destroy_client(client)


def stage_apps(rec, report, args):
    app = APPS[args.mode]
    buffer = tf2_ros.Buffer()
    tf2_ros.TransformListener(buffer, rec.node)
    print(f'Listening for {args.seconds:.0f} s ...', flush=True)
    rec.spin_for(1.0)
    rec.reset_counts()
    rec.spin_for(args.seconds)

    odom = rec.last.get('/odom')
    rate = rec.count['/odom'] / args.seconds
    lo, hi = RATE_BANDS['odom']
    if odom is None:
        report.item(False, '/odom', 'no messages (is the base running with ekf:=true?)')
    else:
        report.item(lo <= rate <= hi and odom.header.frame_id == 'odom'
                    and odom.child_frame_id == 'base_footprint', '/odom',
                    f'{rate:.1f} Hz, {odom.header.frame_id} -> {odom.child_frame_id}')
    frames = [('odom', 'base_footprint')] + ([('map', 'odom')] if app['map'] else [])
    for parent, child in frames:
        ok = buffer.can_transform(parent, child, Time(), Duration(seconds=0.5))
        report.item(ok, f'TF {parent} -> {child}', 'available' if ok else 'missing')
    if app['map']:
        grid = rec.last.get('/map')
        report.item(grid is not None, '/map',
                    f'{grid.info.width} x {grid.info.height} cells at '
                    f'{grid.info.resolution:.3f} m' if grid else 'no map received')

    for name in app['lifecycle']:
        state, label = lifecycle_state(rec.node, name)
        report.item(state == State.PRIMARY_STATE_ACTIVE, name, label)
    running = set(rec.node.get_node_names())
    for name in app['nodes'] + TELEOP_NODES[args.teleop]:
        report.item(name in running, name, 'running' if name in running else 'not found')


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('stage', choices=('topics', 'sensors', 'lidar', 'motors', 'apps'))
    parser.add_argument('--seconds', type=float, default=10.0,
                        help='topics, apps: listening time')
    parser.add_argument('--mode', choices=tuple(APPS), default='none',
                        help='apps: the mode hardware_apps.launch.py was started with')
    parser.add_argument('--teleop', choices=tuple(TELEOP_NODES), default='none',
                        help='apps: the teleop it was started with')
    parser.add_argument('--no-front', dest='include_front', action='store_false')
    parser.add_argument('--no-rear', dest='include_rear', action='store_false')
    parser.add_argument('--no-lidar', dest='include_lidar', action='store_false')
    args = parser.parse_args()

    rclpy.init()
    node = rclpy.create_node('hardware_check')
    rec = Recorder(node)
    report = Report()
    print(f'== hardware_check {args.stage}')
    try:
        {'topics': stage_topics, 'sensors': stage_sensors, 'lidar': stage_lidar,
         'motors': stage_motors, 'apps': stage_apps}[args.stage](rec, report, args)
    except (KeyboardInterrupt, EOFError):
        report.item(False, args.stage, 'interrupted')
    failures = report.summary()
    node.destroy_node()
    rclpy.shutdown()
    return failures


if __name__ == '__main__':
    sys.exit(main())
