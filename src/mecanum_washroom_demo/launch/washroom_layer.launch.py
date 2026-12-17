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
The washroom demo's own layer: the docking server and the sequence, on a running navigation.

    ros2 launch mecanum_washroom_demo washroom_layer.launch.py use_sim_time:=true   # sim
    ros2 launch mecanum_washroom_demo washroom_layer.launch.py docks:=/data/docks.yaml start:=false

Expects localization and Nav2 to run already (TF map -> odom -> base_footprint, the local
costmap, /cmd_vel_nav -> velocity_smoother -> collision_monitor -> /cmd_vel). Starts
opennav_docking's docking_server (config/docking.yaml, dock database docks:=, publishing on
/cmd_vel_nav like the controller) with its own lifecycle manager, and with start:=true the
washroom_mission node, which runs the sequence (sequence:=) once.

washroom_demo.launch.py includes it on the simulation; mecanum_bringup hardware_apps.launch.py
mode:=washroom on the robot. The default docks.yaml holds the simulated world's poses: on the
robot they are stand-ins until recorded on the real map (hardware shortcut H3).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = os.path.join(get_package_share_directory('mecanum_washroom_demo'), 'config')
    sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)

    docking = GroupAction(scoped=True, actions=[
        SetParameter('use_sim_time', LaunchConfiguration('use_sim_time')),
        Node(package='opennav_docking', executable='opennav_docking', name='docking_server',
             output='screen',
             parameters=[os.path.join(config, 'docking.yaml'),
                         {'dock_database': LaunchConfiguration('docks')}],
             remappings=[('cmd_vel', 'cmd_vel_nav')]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_docking', output='screen',
             parameters=[{'autostart': True, 'node_names': ['docking_server']}]),
    ])

    mission = Node(package='mecanum_washroom_demo', executable='washroom_mission',
                   name='washroom_mission', output='screen',
                   parameters=[LaunchConfiguration('sequence'), {'use_sim_time': sim_time}],
                   condition=IfCondition(LaunchConfiguration('start')))

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='Use the simulation clock'),
        DeclareLaunchArgument('docks', default_value=os.path.join(config, 'docks.yaml'),
                              description='Dock database (poses in the map frame)'),
        DeclareLaunchArgument('sequence', default_value=os.path.join(config, 'sequence.yaml'),
                              description='The mission: dock order'),
        DeclareLaunchArgument('start', default_value='true',
                              description='Run the sequence once (station, urinals 1-4, '
                                          'station)'),
        docking,
        mission,
    ])
