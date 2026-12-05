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
washroom_mission: runs the washroom demo's sequence once on Nav2's docking server.

Sets AMCL's start pose on the station, waits for AMCL, bt_navigator and docking_server to be
active, then runs mecanum_washroom_demo.sequence.Sequence: station -> urinals -> station.
Parameters come from config/sequence.yaml. After each dock it logs the docked pose's error
against Gazebo's ground truth (/sim/ground_truth/odom, whose frame is the world, which is the
map frame here): evaluation only, never used for control. Exits 0 if every step succeeded.
"""

import math
import os
import sys

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from mecanum_washroom_demo.sequence import Sequence
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import Odometry
import rclpy
from rclpy.duration import Duration
import yaml

ACCURACY = (0.05, math.radians(3.0))   # owner, 2026-12-05: within 5 cm and 3 degrees


def yaw_of(q):
    """Return the yaw of a quaternion message."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def pose_stamped(x, y, yaw, stamp):
    """Return a map-frame PoseStamped."""
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = stamp
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    return pose


class WashroomMission(BasicNavigator):
    """BasicNavigator with the sequence's dock/undock interface and a ground-truth check."""

    def __init__(self):
        super().__init__(node_name='washroom_mission')
        for name, default in (('station', 'station'), ('dock_type', 'front_dock'),
                              ('start_wait', 5.0), ('dwell', 5.0), ('retries', 1)):
            self.declare_parameter(name, default)
        self.declare_parameter('urinals', ['urinal_1', 'urinal_2', 'urinal_3', 'urinal_4'])
        self.declare_parameter('dock_database', os.path.join(
            get_package_share_directory('mecanum_washroom_demo'), 'config', 'docks.yaml'))
        with open(self.get_parameter('dock_database').value) as f:
            self.docks = yaml.safe_load(f)['docks']
        self.truth = None
        self.errors = {}
        self.create_subscription(Odometry, '/sim/ground_truth/odom', self._on_truth, 10)

    def _on_truth(self, msg):
        self.truth = msg.pose.pose

    def _wait_task(self):
        while not self.isTaskComplete():
            pass        # isTaskComplete spins the node for up to 0.1 s
        return self.getResult() == TaskResult.SUCCEEDED

    def dock(self, dock_id):
        """Dock at ``dock_id`` (navigating to its staging pose first); True on success."""
        if not self.dockRobotByID(dock_id, nav_to_dock=True):
            return False
        ok = self._wait_task()
        if ok:
            self._check_truth(dock_id)
        return ok

    def undock(self, dock_type):
        """Back out of the current dock to its staging pose; True on success."""
        if not self.undockRobot(dock_type):
            return False
        return self._wait_task()

    def sleep(self, seconds):
        """Wait ``seconds`` of simulation time, spinning."""
        end = self.get_clock().now() + Duration(seconds=seconds)
        while rclpy.ok() and self.get_clock().now() < end:
            rclpy.spin_once(self, timeout_sec=0.1)

    def _check_truth(self, dock_id):
        rclpy.spin_once(self, timeout_sec=0.2)
        if self.truth is None:
            return
        x, y, yaw = self.docks[dock_id]['pose']
        p = self.truth.position
        dist = math.hypot(p.x - x, p.y - y)
        dyaw = abs(math.atan2(math.sin(yaw_of(self.truth.orientation) - yaw),
                              math.cos(yaw_of(self.truth.orientation) - yaw)))
        self.errors[dock_id] = (dist, dyaw)
        within = dist <= ACCURACY[0] and dyaw <= ACCURACY[1]
        self.info(f'{dock_id}: docked {dist * 100:.1f} cm, {math.degrees(dyaw):.1f} deg from '
                  f"the dock pose (ground truth) {'OK' if within else 'OUTSIDE 5 cm / 3 deg'}")

    def run(self):
        """Run the sequence once; return True if every step succeeded."""
        p = {name: self.get_parameter(name).value for name in
             ('station', 'urinals', 'dock_type', 'start_wait', 'dwell', 'retries')}
        x, y, yaw = self.docks[p['station']]['pose']
        self.setInitialPose(pose_stamped(x, y, yaw, self.get_clock().now().to_msg()))
        self.waitUntilNav2Active(navigator='bt_navigator', localizer='amcl')
        self._waitForNodeToActivate('docking_server')
        results = Sequence(self, self.sleep, self.info).run(**p)
        self.info('--- washroom demo summary ---')
        for r in results:
            line = f"{r.name:<18} {'ok' if r.ok else 'FAILED':<7} {r.attempts} attempt(s) " \
                   f'{r.seconds:6.1f} s'
            dock_id = r.name.split(' ', 1)[1]
            if r.name.startswith('dock') and dock_id in self.errors:
                dist, dyaw = self.errors[dock_id]
                line += f'   error {dist * 100:.1f} cm {math.degrees(dyaw):.1f} deg'
            self.info(line)
        return all(r.ok for r in results)


def main(args=None):
    rclpy.init(args=args)
    node = WashroomMission()
    try:
        ok = node.run()
    except KeyboardInterrupt:
        ok = False
    node.destroy_node()
    rclpy.try_shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
