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
The washroom demo's dock database, docking parameters and launch.

The dock poses are the robot's base_footprint pose when docked (opennav_docking 1.3.14 with
use_external_detection_pose false). They must sit 0.25 m (front edge) from the urinal faces
and the station tower in washroom.sdf (owner, 2026-12-05).
"""

import ast
import math
import os

from mecanum_localization import map_compare as mc
import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.join(HERE, '..')
WORLD = os.path.join(PKG, '..', 'mecanum_simulation', 'worlds', 'washroom.sdf')
FRONT = 0.421
STAND_OFF = 0.25
EXPECTED = {
    'station': (0.821, 1.3, math.pi),
    'urinal_1': (5.6, 7.929, math.pi / 2),
    'urinal_2': (6.8, 7.929, math.pi / 2),
    'urinal_3': (8.0, 7.929, math.pi / 2),
    'urinal_4': (9.2, 7.929, math.pi / 2),
}


def load(name):
    with open(os.path.join(PKG, 'config', name)) as f:
        return yaml.safe_load(f)


@pytest.fixture(scope='module')
def docks():
    return load('docks.yaml')['docks']


@pytest.fixture(scope='module')
def docking():
    return load('docking.yaml')['docking_server']['ros__parameters']


@pytest.fixture(scope='module')
def shapes():
    return {s.name: s for s in mc.load_world_shapes(WORLD)}


def test_dock_database_matches_spec(docks):
    assert set(docks) == set(EXPECTED)
    for name, (x, y, yaw) in EXPECTED.items():
        dock = docks[name]
        assert dock['type'] == 'front_dock'
        assert dock['frame'] == 'map'
        assert dock['pose'][0] == pytest.approx(x, abs=1e-3)
        assert dock['pose'][1] == pytest.approx(y, abs=1e-3)
        assert math.cos(dock['pose'][2] - yaw) == pytest.approx(1.0, abs=1e-6)


def test_dock_stand_off(docks, shapes):
    for i in range(1, 5):
        urinal = shapes[f'building/urinal_{i}']
        face = urinal.y - urinal.size[1] / 2
        _, y, _ = docks[f'urinal_{i}']['pose']
        assert face - (y + FRONT) == pytest.approx(STAND_OFF, abs=1e-3)
    tower = shapes['building/station_tower']
    face = tower.x + tower.size[0] / 2
    x, _, _ = docks['station']['pose']
    assert (x - FRONT) - face == pytest.approx(STAND_OFF, abs=1e-3)


def test_docking_params(docking):
    assert docking['base_frame'] == 'base_footprint'
    assert docking['fixed_frame'] == 'odom'
    assert docking['dock_backwards'] is False
    # Nav2's chain is stamped; 1.3.14's TwistPublisher sends plain Twist unless told
    assert docking['enable_stamped_cmd_vel'] is True
    assert docking['dock_plugins'] == ['front_dock']
    dock = docking['front_dock']
    assert dock['plugin'] == 'opennav_docking::SimpleNonChargingDock'
    assert dock['use_external_detection_pose'] is False
    assert dock['staging_x_offset'] == pytest.approx(-1.0)
    assert dock['docking_threshold'] <= 0.05
    assert docking['controller']['v_linear_max'] <= 0.3


def test_sequence_params():
    p = load('sequence.yaml')['washroom_mission']['ros__parameters']
    assert p['station'] == 'station'
    assert p['urinals'] == ['urinal_1', 'urinal_2', 'urinal_3', 'urinal_4']
    assert p['dock_type'] == 'front_dock'
    assert p['start_wait'] == pytest.approx(5.0)
    assert p['dwell'] == pytest.approx(5.0)
    assert p['retries'] == 1


def test_launch_routes_docking_velocity():
    """The docking server's velocity goes into Nav2's chain (smoother, collision monitor)."""
    with open(os.path.join(PKG, 'launch', 'washroom_layer.launch.py')) as f:
        tree = ast.parse(f.read())
    found = False
    for node in ast.walk(tree):
        if not (isinstance(node, ast.Call) and getattr(node.func, 'id', '') == 'Node'):
            continue
        kwargs = {k.arg: k.value for k in node.keywords}
        if 'name' in kwargs and ast.literal_eval(kwargs['name']) == 'docking_server':
            assert ('cmd_vel', 'cmd_vel_nav') in ast.literal_eval(kwargs['remappings'])
            found = True
    assert found, 'no docking_server Node in the launch file'
