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
PS5 (DualSense) teleop: stamped twists in base_footprint on /cmd_vel.

joy's game_controller_node reads the pad (USB or Bluetooth) and teleop_twist_joy turns /joy into
TwistStamped, with the mapping of config/ps5_teleop.yaml: left stick drives (x, y), right stick
turns, R1 held is turbo. No deadman: the sticks always drive, and zeros are published at rest,
so do not run it beside Nav2 or the docking server on the same topic.

    ros2 launch mecanum_bringup joy_teleop.launch.py use_sim_time:=true   # with robot.launch.py
    ros2 launch mecanum_bringup joy_teleop.launch.py                      # hardware

The twists go to /cmd_vel, which the safety gate passes on to /cmd_vel_safe, the reference of
mecanum_drive_controller.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = LaunchConfiguration('config')
    sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='true with the simulation'),
        DeclareLaunchArgument('cmd_vel_topic', default_value='/cmd_vel',
                              description='Twist topic (the safety gate input)'),
        DeclareLaunchArgument(
            'config', default_value=os.path.join(
                get_package_share_directory('mecanum_bringup'), 'config', 'ps5_teleop.yaml'),
            description='Pad and mapping parameters'),
        DeclareLaunchArgument('device_id', default_value='0',
                              description='SDL index of the pad (0: the first one)'),
        Node(package='joy', executable='game_controller_node', name='game_controller_node',
             output='screen',
             parameters=[config, {
                 'use_sim_time': sim_time,
                 'device_id': ParameterValue(LaunchConfiguration('device_id'), value_type=int),
             }]),
        Node(package='teleop_twist_joy', executable='teleop_node', name='teleop_twist_joy_node',
             output='screen',
             parameters=[config, {'use_sim_time': sim_time}],
             remappings=[('cmd_vel', LaunchConfiguration('cmd_vel_topic'))]),
    ])
