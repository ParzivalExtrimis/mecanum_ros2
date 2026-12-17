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

r"""
The real robot's base layer on the Jetson: drive, sensors, EKF and gate, on the wall clock.

The container starts it at boot (jetson/compose.yaml); the applications (mapping, navigation,
docking, the booth demo, teleop) start beside it with hardware_apps.launch.py.

The hardware counterpart of the simulation's sensor suite. Everything downstream (safety, EKF,
localization, the demo) sees the same topics and frames as in Gazebo. Starts:
  - the drive: mecanum_controllers controllers.launch.py hardware:=esp32 on
    port:=/dev/mecanum_drive (robot_state_publisher, ros2_control_node with
    mecanum_hardware/Esp32System, joint_state_broadcaster, mecanum_drive_controller, which
    listens to /cmd_vel_safe and publishes /wheel/odometry);
  - ekf:=true: the EKF (mecanum_localization ekf.launch.py, config/ekf_hardware.yaml: wheel
    odometry only, the L2's gyro being off the robot), which owns /odom and
    odom -> base_footprint as in simulation. ekf:=false leaves that TF to the drive controller;
  - front:=true / rear:=true: a mecanum_sensors sensor_hub per sensor board, on
    /dev/mecanum_front and /dev/mecanum_rear: /ultrasonic/<pos>, /cliff/<pos>;
  - lidar_2d:=true: the RPLIDAR C1 (rplidar_ros, config/rplidar_c1.yaml) on
    /dev/mecanum_lidar_2d, cut to the front slot (laser_filters, config/scan_bounds.yaml): /scan;
  - the safety gate, /cmd_vel -> /cmd_vel_safe, on the steady clock. It watches /joint_states,
    the scan when lidar_2d is on, the ultrasonics and cliff sensors when both boards are on,
    and /odom when the EKF runs. Not watched: the L2 (off the robot in this phase), the D435i and
    the bumpers (not fitted).

The /dev/mecanum_* names come from jetson/udev. The robot has no bumpers and no camera; the
e-stop cuts the power. Every esp32 argument of controllers.launch.py passes through, as in
drive_test.launch.py. Examples:

    ros2 launch mecanum_bringup hardware.launch.py
    ros2 launch mecanum_bringup hardware.launch.py lidar_2d:=false rear:=false
    ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true \
        -p frame_id:=base_footprint -p speed:=0.1 -p turn:=0.3
"""

import importlib.util
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def esp32_args():
    """Read the esp32 argument names and help from controllers.launch.py."""
    path = os.path.join(get_package_share_directory('mecanum_controllers'), 'launch',
                        'controllers.launch.py')
    spec = importlib.util.spec_from_file_location('mecanum_controllers_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.ESP32_ARGS, module.ESP32_ARG_HELP


def generate_launch_description():
    controllers_share = get_package_share_directory('mecanum_controllers')
    loc_share = get_package_share_directory('mecanum_localization')
    ekf = LaunchConfiguration('ekf')
    no_ekf = PythonExpression(["'false' if '", ekf, "'.lower() == 'true' else 'true'"])
    safety_share = get_package_share_directory('mecanum_safety')
    bringup_share = get_package_share_directory('mecanum_bringup')
    args, arg_help = esp32_args()
    defaults = {'port': '/dev/mecanum_drive'}
    lidar_2d = LaunchConfiguration('lidar_2d')
    boards = PythonExpression(["'true' if '", LaunchConfiguration('front'), "' == 'true' and '",
                               LaunchConfiguration('rear'), "' == 'true' else 'false'"])

    def board(role):
        return Node(
            package='mecanum_sensors',
            executable='sensor_hub',
            name=f'sensor_hub_{role}',
            output='screen',
            parameters=[{'role': role, 'port': LaunchConfiguration(f'{role}_port')}],
            condition=IfCondition(LaunchConfiguration(role)))

    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value=defaults.get(name, ''),
                                description=text + ('' if name in defaults else arg_help))
          for name, text in args.items()],
        DeclareLaunchArgument('front', default_value='true',
                              description='Start the front sensor board'),
        DeclareLaunchArgument('rear', default_value='true',
                              description='Start the rear sensor board'),
        DeclareLaunchArgument('lidar_2d', default_value='true',
                              description='Start the RPLIDAR C1'),
        DeclareLaunchArgument('front_port', default_value='/dev/mecanum_front'),
        DeclareLaunchArgument('rear_port', default_value='/dev/mecanum_rear'),
        DeclareLaunchArgument('lidar_2d_port', default_value='/dev/mecanum_lidar_2d'),
        DeclareLaunchArgument('ekf', default_value='true',
                              description='Run the EKF, which owns odom -> base_footprint. '
                              'false: the drive controller owns it'),
        DeclareLaunchArgument('rviz', default_value='false', description='Start RViz'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(controllers_share, 'launch', 'controllers.launch.py')),
            launch_arguments={
                'hardware': 'esp32',
                'reference_topic': '/cmd_vel_safe',
                'odom_tf': no_ekf,
                **{name: LaunchConfiguration(name) for name in args},
            }.items()),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(loc_share, 'launch', 'ekf.launch.py')),
            launch_arguments={
                'config': os.path.join(loc_share, 'config', 'ekf_hardware.yaml')}.items(),
            condition=IfCondition(ekf)),

        board('front'),
        board('rear'),

        Node(
            package='rplidar_ros',
            executable='rplidar_node',
            name='rplidar_node',
            output='screen',
            parameters=[os.path.join(bringup_share, 'config', 'rplidar_c1.yaml'),
                        {'serial_port': LaunchConfiguration('lidar_2d_port')}],
            remappings=[('scan', '/scan_raw')],
            # The driver does not reconnect by itself: restart it after a USB hub reset.
            respawn=True,
            respawn_delay=2.0,
            condition=IfCondition(lidar_2d)),
        Node(
            package='laser_filters',
            executable='scan_to_scan_filter_chain',
            name='scan_to_scan_filter_chain',
            output='screen',
            parameters=[os.path.join(bringup_share, 'config', 'scan_bounds.yaml')],
            remappings=[('scan', '/scan_raw'), ('scan_filtered', '/scan')],
            condition=IfCondition(lidar_2d)),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(safety_share, 'launch', 'safety.launch.py')),
            launch_arguments={
                'watch_joint_states': 'true',
                'watch_lidar_2d': lidar_2d,
                'watch_ultrasonics': boards,
                'watch_cliff_tof': boards,
                'watch_odom': ekf,
                **{f'watch_{name}': 'false' for name in ('l2', 'd435i', 'bumpers')},
                'watchdog_clock': 'steady',
            }.items()),

        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', os.path.join(bringup_share, 'rviz', 'drive_test.rviz')],
            output='log',
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ])
