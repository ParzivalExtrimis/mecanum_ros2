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
The robot's applications, beside the running base (hardware.launch.py), all on the wall clock.

The base runs from boot in the container (jetson/compose.yaml); start one mode beside it:

    docker compose -f jetson/compose.yaml exec robot \
        ros2 launch mecanum_bringup hardware_apps.launch.py mode:=<mode> [args]

mode:=mapping     slam_toolbox on /scan (mecanum_localization slam_mapping.launch.py). Push the
                  robot, or drive it with teleop:=ps5, then save into the data volume:
                      python3 /ws/tools/save_map.py <name> --dir /data/maps
mode:=navigation  Localization on a saved map (mecanum_navigation localization.launch.py: AMCL
                  on map:=/data/maps/<name>.yaml, or localization:=slam_toolbox on
                  posegraph:=/data/maps/<name>) and Nav2 (nav2.launch.py with
                  config/nav2_hardware.yaml over nav2.yaml: no D435i or L2 sources, H2). The
                  keepout mask is off unless keepout:=true keepout_mask:=<yaml>.
mode:=washroom    navigation, plus mecanum_washroom_demo washroom_layer.launch.py: the docking
                  server, and with start:=true the station-urinals-station sequence. start is
                  false by default here. docks:= the dock database on the real map (the default
                  holds the simulated world's poses, stand-ins: H3).
mode:=booth       The booth demo: AMCL on the booth map (map:=, default maps/booth.yaml, a
                  stand-in rasterized from the world, S11) with config/booth_amcl.yaml, started
                  at the booth's home pose, and mecanum_demo demo.launch.py (supervisor, segment
                  driver, health monitor, rosbridge on ws_port, the pages on http_port). The
                  booth's own controller: joy:=true.
mode:=none        Nothing but teleop.

teleop:=ps5       The PS5 pad (joy_teleop.launch.py; paired with the Jetson over Bluetooth or on
                  USB). It has no deadman and publishes zeros at rest, so it is refused with
                  navigation, washroom and booth, where it would fight Nav2 and the docking
                  server on /cmd_vel.

Nothing here drives by itself except the washroom sequence with start:=true. Every command
reaches the wheels through the base's safety gate. RViz runs on the laptop (same
ROS_DOMAIN_ID), not here.
"""

import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
import yaml

MODES = ('mapping', 'navigation', 'washroom', 'booth', 'none')
NAV2_MODES = ('navigation', 'washroom', 'booth')


def include(package, launch_file, **arguments):
    path = os.path.join(get_package_share_directory(package), 'launch', launch_file)
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path),
                                    launch_arguments=arguments.items())


def arg(context, name):
    return LaunchConfiguration(name).perform(context)


def localization(context, **extra):
    return include('mecanum_navigation', 'localization.launch.py',
                   use_sim_time='false',
                   localization=arg(context, 'localization'),
                   map=arg(context, 'map'),
                   posegraph=arg(context, 'posegraph'),
                   initial_x=arg(context, 'initial_x'),
                   initial_y=arg(context, 'initial_y'),
                   initial_yaw=arg(context, 'initial_yaw'),
                   **extra)


def nav2(context):
    nav = get_package_share_directory('mecanum_navigation')
    if arg(context, 'keepout').lower() == 'true' and not os.path.isfile(
            arg(context, 'keepout_mask')):
        raise RuntimeError('keepout:=true needs keepout_mask:=<map_server YAML> on the real '
                           'map (tools/make_keepout_mask.py); not found: '
                           f'{arg(context, "keepout_mask") or "(empty)"}')
    return include('mecanum_navigation', 'nav2.launch.py',
                   use_sim_time='false',
                   params_overlay=os.path.join(nav, 'config', 'nav2_hardware.yaml'),
                   keepout=arg(context, 'keepout'),
                   keepout_mask=arg(context, 'keepout_mask'))


def need_map(context, mode):
    if arg(context, 'localization') == 'slam_toolbox':
        if not os.path.exists(arg(context, 'posegraph') + '.posegraph'):
            raise RuntimeError(f'mode:={mode} localization:=slam_toolbox needs '
                               'posegraph:=<pose graph without .posegraph>, e.g. '
                               '/data/maps/<name>; not found: ' + arg(context, 'posegraph'))
    elif not os.path.isfile(arg(context, 'map')):
        raise RuntimeError(f'mode:={mode} needs map:=<map_server YAML>, e.g. '
                           '/data/maps/<name>.yaml (save one in mode:=mapping); not found: '
                           f'{arg(context, "map") or "(empty)"}')


def booth(context):
    demo = get_package_share_directory('mecanum_demo')
    nav = get_package_share_directory('mecanum_navigation')
    config = arg(context, 'booth_config') or os.path.join(demo, 'config', 'booth_demo.yaml')
    with open(config) as f:
        site = yaml.safe_load(f)
    home_x, home_y = site['poses']['home']
    home_yaw = math.remainder(site['headings']['W'], 2 * math.pi)
    booth_map = arg(context, 'map') or os.path.join(nav, 'maps', 'booth.yaml')
    if not os.path.isfile(booth_map):
        raise RuntimeError(f'mode:=booth: map not found: {booth_map}')
    return [
        include('mecanum_navigation', 'localization.launch.py',
                use_sim_time='false',
                map=booth_map,
                amcl_params=os.path.join(demo, 'config', 'booth_amcl.yaml'),
                initial_x=str(home_x), initial_y=str(home_y), initial_yaw=f'{home_yaw:.6f}'),
        include('mecanum_demo', 'demo.launch.py',
                use_sim_time='false', config=config,
                joy=arg(context, 'joy'),
                http_port=arg(context, 'http_port'),
                ws_port=arg(context, 'ws_port')),
    ]


def applications(context):
    mode = arg(context, 'mode')
    teleop = arg(context, 'teleop')
    if mode not in MODES:
        raise RuntimeError(f'mode:={mode}: choose one of {", ".join(MODES)}')
    if teleop == 'ps5' and mode in NAV2_MODES:
        raise RuntimeError(f'teleop:=ps5 cannot run with mode:={mode}: the pad has no deadman '
                           'and publishes zeros on /cmd_vel at rest, which fights Nav2 and the '
                           'docking server. Use it with mode:=mapping or mode:=none.')

    actions = []
    if mode == 'mapping':
        actions.append(include('mecanum_localization', 'slam_mapping.launch.py',
                               use_sim_time='false'))
    elif mode in ('navigation', 'washroom'):
        need_map(context, mode)
        actions += [localization(context), nav2(context)]
        if mode == 'washroom':
            # Looked up here, not declared in package.xml: mecanum_washroom_demo depends on
            # mecanum_bringup, and a dependency back would be a cycle.
            config = os.path.join(get_package_share_directory('mecanum_washroom_demo'),
                                  'config')
            # Every argument explicitly: an include sees this file's launch configurations,
            # so an empty docks:= here would replace the layer's own default.
            washroom = {'use_sim_time': 'false', 'start': arg(context, 'start'),
                        'docks': arg(context, 'docks') or os.path.join(config, 'docks.yaml'),
                        'sequence': (arg(context, 'sequence')
                                     or os.path.join(config, 'sequence.yaml'))}
            actions.append(include('mecanum_washroom_demo', 'washroom_layer.launch.py',
                                   **washroom))
    elif mode == 'booth':
        actions += booth(context)

    if teleop == 'ps5':
        actions.append(include('mecanum_bringup', 'joy_teleop.launch.py', use_sim_time='false'))
    elif teleop != 'none':
        raise RuntimeError(f'teleop:={teleop}: choose ps5 or none')
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', description=' | '.join(MODES)),
        DeclareLaunchArgument('teleop', default_value='none',
                              description='ps5 (mapping and none only) or none'),
        DeclareLaunchArgument('map', default_value='',
                              description='navigation, washroom: map_server YAML, e.g. '
                                          '/data/maps/<name>.yaml. booth: default '
                                          'mecanum_navigation maps/booth.yaml'),
        DeclareLaunchArgument('localization', default_value='amcl',
                              choices=['amcl', 'slam_toolbox'],
                              description='navigation, washroom: who publishes map -> odom'),
        DeclareLaunchArgument('posegraph', default_value='',
                              description='localization:=slam_toolbox: the pose graph '
                                          'without .posegraph'),
        DeclareLaunchArgument('initial_x', default_value='0.0',
                              description='navigation, washroom: AMCL start pose, x (m)'),
        DeclareLaunchArgument('initial_y', default_value='0.0',
                              description='navigation, washroom: AMCL start pose, y (m)'),
        DeclareLaunchArgument('initial_yaw', default_value='0.0',
                              description='navigation, washroom: AMCL start pose, yaw (rad)'),
        DeclareLaunchArgument('keepout', default_value='false',
                              description='navigation, washroom: use a keepout mask'),
        DeclareLaunchArgument('keepout_mask', default_value='',
                              description='keepout:=true: the mask (map_server YAML), made '
                                          'by tools/make_keepout_mask.py on the real map'),
        DeclareLaunchArgument('docks', default_value='',
                              description='washroom: dock database (default: the '
                                          'simulated poses, stand-ins)'),
        DeclareLaunchArgument('sequence', default_value='',
                              description='washroom: the dock order (default: the package '
                                          'sequence.yaml)'),
        DeclareLaunchArgument('start', default_value='false',
                              description='washroom: run the sequence once. Drives the robot'),
        DeclareLaunchArgument('booth_config', default_value='',
                              description='booth: poses, features and modes (default: '
                                          'mecanum_demo config/booth_demo.yaml)'),
        DeclareLaunchArgument('joy', default_value='false',
                              description='booth: the booth controller (STOP, Manual)'),
        DeclareLaunchArgument('http_port', default_value='8080',
                              description='booth: web page port'),
        DeclareLaunchArgument('ws_port', default_value='9090',
                              description='booth: rosbridge port'),
        OpaqueFunction(function=applications),
    ])
