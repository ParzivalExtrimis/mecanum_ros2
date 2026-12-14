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
Launch test of joy_teleop.launch.py's PS5 mapping, with no pad.

The launch runs with device_id 99, so game_controller_node finds no pad and stays quiet; the
test publishes synthetic /joy messages in SDL's standard layout and checks the TwistStamped on
/cmd_vel. CMakeLists.txt runs it on ROS_DOMAIN_ID 94.
"""

import os
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TwistStamped
import launch
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing  # noqa: F401
import launch_testing.actions
import pytest
import rclpy
from sensor_msgs.msg import Joy

TIMEOUT = 5.0
# SDL GameController layout (config/ps5_teleop.yaml)
LEFT_X, LEFT_Y, RIGHT_X = 0, 1, 2
R1 = 10
N_AXES, N_BUTTONS = 6, 15


@pytest.mark.launch_test
def generate_test_description():
    launch_file = os.path.join(get_package_share_directory('mecanum_bringup'), 'launch',
                               'joy_teleop.launch.py')
    return launch.LaunchDescription([
        launch.actions.IncludeLaunchDescription(
            PythonLaunchDescriptionSource(launch_file),
            launch_arguments={'device_id': '99'}.items()),
        launch_testing.actions.ReadyToTest(),
    ])


class TestPs5Teleop(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('test_ps5_teleop')
        cls.twist = None
        cls.node.create_subscription(TwistStamped, '/cmd_vel', cls._on_twist, 10)
        cls.joy_pub = cls.node.create_publisher(Joy, '/joy', 10)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    @classmethod
    def _on_twist(cls, msg):
        cls.twist = msg

    def drive(self, axes=None, buttons=()):
        """Publish the pad state; return the twist of a second round (no stale reply)."""
        self._round(axes, buttons)
        return self._round(axes, buttons)

    def _round(self, axes, buttons):
        """Publish the pad state until a twist comes back; return that twist."""
        joy = Joy()
        joy.axes = [0.0] * N_AXES
        joy.buttons = [0] * N_BUTTONS
        for index, value in (axes or {}).items():
            joy.axes[index] = value
        for index in buttons:
            joy.buttons[index] = 1
        end = time.monotonic() + TIMEOUT
        while time.monotonic() < end:
            type(self).twist = None
            joy.header.stamp = self.node.get_clock().now().to_msg()
            self.joy_pub.publish(joy)
            stop = time.monotonic() + 0.2
            while time.monotonic() < stop and self.twist is None:
                rclpy.spin_once(self.node, timeout_sec=0.05)
            if self.twist is not None:
                return self.twist
        self.fail('no twist on /cmd_vel')

    def assertTwist(self, twist, x=0.0, y=0.0, yaw=0.0):
        self.assertEqual(twist.header.frame_id, 'base_footprint')
        t = twist.twist
        self.assertAlmostEqual(t.linear.x, x, places=3)
        self.assertAlmostEqual(t.linear.y, y, places=3)
        self.assertAlmostEqual(t.angular.z, yaw, places=3)

    def test_forward(self):
        self.assertTwist(self.drive({LEFT_Y: 1.0}), x=0.15)

    def test_back(self):
        self.assertTwist(self.drive({LEFT_Y: -1.0}), x=-0.15)

    def test_strafe_left(self):
        self.assertTwist(self.drive({LEFT_X: 1.0}), y=0.15)

    def test_turn_left(self):
        self.assertTwist(self.drive({RIGHT_X: 1.0}), yaw=0.5)

    def test_half_stick(self):
        self.assertTwist(self.drive({LEFT_Y: 0.5, RIGHT_X: -0.5}), x=0.075, yaw=-0.25)

    def test_turbo(self):
        self.assertTwist(self.drive({LEFT_Y: 1.0, LEFT_X: -1.0, RIGHT_X: 1.0}, buttons=[R1]),
                         x=0.3, y=-0.3, yaw=0.8)

    def test_rest_is_zero(self):
        self.assertTwist(self.drive({LEFT_Y: 1.0}), x=0.15)
        self.assertTwist(self.drive())
