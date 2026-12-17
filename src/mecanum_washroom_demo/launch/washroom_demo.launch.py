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
The washroom Nav2 docking demo, in one launch.

    ros2 launch mecanum_washroom_demo washroom_demo.launch.py
    ros2 launch mecanum_washroom_demo washroom_demo.launch.py start:=false   # no sequence
    ros2 launch mecanum_washroom_demo washroom_demo.launch.py gui:=false rviz:=false

Starts mecanum_bringup/navigation.launch.py (Gazebo with washroom.sdf, the robot spawned on its
station, the controllers, the EKF, the safety gate, AMCL on the washroom map, Nav2 and RViz),
plus washroom_layer.launch.py on sim time: opennav_docking's docking_server with its own
lifecycle manager and, with start:=true, the washroom_mission node, which runs the sequence
once: station -> urinals 1..4 -> station. On the robot the same layer runs with
mecanum_bringup hardware_apps.launch.py mode:=washroom.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

# The robot starts docked at the station (config/docks.yaml).
STATION = {'x': '0.821', 'y': '1.3', 'yaw': '3.14159265'}


def generate_launch_description():
    share = get_package_share_directory('mecanum_washroom_demo')
    bringup = get_package_share_directory('mecanum_bringup')
    world = os.path.join(get_package_share_directory('mecanum_simulation'), 'worlds',
                         'washroom.sdf')
    washroom_map = os.path.join(get_package_share_directory('mecanum_navigation'), 'maps',
                                'washroom.yaml')

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', 'navigation.launch.py')),
        launch_arguments={
            'world': world,
            'map': washroom_map,
            'keepout': 'false',
            'gui': LaunchConfiguration('gui'),
            'rviz': LaunchConfiguration('rviz'),
            **STATION,
            'initial_x': STATION['x'],
            'initial_y': STATION['y'],
            'initial_yaw': STATION['yaw'],
        }.items())

    washroom = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'washroom_layer.launch.py')),
        launch_arguments={'use_sim_time': 'true',
                          'start': LaunchConfiguration('start')}.items())

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Start the Gazebo GUI'),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz'),
        DeclareLaunchArgument('start', default_value='true',
                              description='Run the sequence (station, urinals 1-4, station)'),
        navigation,
        washroom,
    ])
