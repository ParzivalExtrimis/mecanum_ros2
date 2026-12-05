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
The washroom demo world (docs/superpowers/specs/2026-12-05-washroom-nav2-demo-design.md).

Checks the geometry the demo's docks and map rest on: the urinals and the station tower where
the dock poses expect them, every visual that the sensors can see inside the collision the map
is made from, the demo's routes clear of everything by 5 cm, and the light budget.
"""

import math
import os
import xml.etree.ElementTree as ET

from mecanum_localization import map_compare as mc
import numpy as np
import pytest

WORLD = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'worlds',
                     'washroom.sdf')
FRONT, REAR, HALF = 0.421, 0.405, 0.258
BAND = (0.04, 0.90)      # the costmaps' obstacle band
ROBOT_TOP = 0.75
CLEARANCE = 0.05
URINAL_X = (5.6, 6.8, 8.0, 9.2)
URINAL_FACE_Y = 8.60
TOWER_FACE_X = 0.15
STATION = (0.821, 1.3, math.pi)
STATION_STAGING = (1.821, 1.3, math.pi)
URINAL_DOCK_Y = 7.929
URINAL_STAGING_Y = 6.929


@pytest.fixture(scope='module')
def shapes():
    return {s.name: s for s in mc.load_world_shapes(WORLD)}


@pytest.fixture(scope='module')
def root():
    return ET.parse(WORLD).getroot()


def box_extent(shape):
    """Return (x0, x1, y0, y1, z0, z1) of an unrotated box Shape."""
    assert abs(math.sin(shape.yaw)) < 1e-9, f'{shape.name} is rotated'
    sx, sy, _ = shape.size
    z0, z1 = shape.z_range
    return (shape.x - sx / 2, shape.x + sx / 2, shape.y - sy / 2, shape.y + sy / 2, z0, z1)


def test_urinals_where_the_docks_expect(shapes):
    for i, x in enumerate(URINAL_X, start=1):
        x0, x1, y0, _, z0, _ = box_extent(shapes[f'building/urinal_{i}'])
        assert (x0 + x1) / 2 == pytest.approx(x, abs=1e-3)
        assert y0 == pytest.approx(URINAL_FACE_Y, abs=1e-3)
        assert z0 == pytest.approx(0.0, abs=1e-3)


def test_station_tower_face(shapes):
    tower = shapes['building/station_tower']
    _, x1, _, _, _, _ = box_extent(tower)
    assert x1 == pytest.approx(TOWER_FACE_X, abs=1e-3)
    assert tower.crosses(0.13)


# --- visuals against collisions -------------------------------------------------------------

def _matrix(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _pose(element):
    node = element.find('pose')
    values = [float(v) for v in node.text.split()] if node is not None else []
    values += [0.0] * (6 - len(values))
    return np.array(values[:3]), _matrix(*values[3:])


def _local_points(geometry):
    """Return points whose hull bounds the geometry, in its own frame (None: not a solid)."""
    box = geometry.find('box')
    if box is not None:
        h = np.array([float(v) for v in box.find('size').text.split()]) / 2
        return np.array([[sx * h[0], sy * h[1], sz * h[2]]
                         for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
    for tag in ('cylinder', 'capsule'):
        node = geometry.find(tag)
        if node is not None:
            r = float(node.find('radius').text)
            half = float(node.find('length').text) / 2 + (r if tag == 'capsule' else 0.0)
            a = np.linspace(0, 2 * math.pi, 24, endpoint=False)
            ring = np.column_stack([r * np.cos(a), r * np.sin(a)]) / math.cos(math.pi / 24)
            return np.vstack([np.column_stack([ring, np.full(24, z)]) for z in (-half, half)])
    radii = None
    sphere = geometry.find('sphere')
    if sphere is not None:
        radii = np.full(3, float(sphere.find('radius').text))
    ellipsoid = geometry.find('ellipsoid')
    if ellipsoid is not None:
        radii = np.array([float(v) for v in ellipsoid.find('radii').text.split()])
    if radii is not None:
        # a latitude-longitude grid, pushed out so that its hull contains the surface
        lat, lon = np.meshgrid(np.linspace(-math.pi / 2, math.pi / 2, 13),
                               np.linspace(0, 2 * math.pi, 24, endpoint=False))
        unit = np.column_stack([(np.cos(lat) * np.cos(lon)).ravel(),
                                (np.cos(lat) * np.sin(lon)).ravel(), np.sin(lat).ravel()])
        return unit * radii / math.cos(math.pi / 24) ** 2
    return None


def visuals_in_band(root):
    """Yield (name, Nx3 world points) of every solid visual reaching into the band."""
    for model in root.find('world').findall('model'):
        mp, mr = _pose(model)
        for link in model.findall('link'):
            lp, lr = _pose(link)
            for visual in link.findall('visual'):
                vp, vr = _pose(visual)
                local = _local_points(visual.find('geometry'))
                if local is None:
                    continue
                r = mr @ lr @ vr
                p = mp + mr @ (lp + lr @ vp)
                points = local @ r.T + p
                if points[:, 2].max() > BAND[0] and points[:, 2].min() < BAND[1]:
                    yield f"{model.get('name')}/{link.get('name')}/{visual.get('name')}", points


def test_visuals_inside_collisions_in_band(root, shapes):
    """Every visual the sensors see in the band lies within 1.2 cm of one collision."""
    collisions = [s for s in shapes.values() if s.z_range[1] > BAND[0]]
    bad = []
    for name, points in visuals_in_band(root):
        model = name.split('/')[0]
        corners = points[:, :2]
        if not any(s.signed_distance(corners).max() <= 0.012
                   for s in collisions if s.name.startswith(model + '/')):
            bad.append(name)
    assert not bad, f'visuals outside every collision in the band: {bad}'


# --- routes ---------------------------------------------------------------------------------

def _footprint_outline(pose, spacing=0.02):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    corners = [(FRONT, HALF), (FRONT, -HALF), (-REAR, -HALF), (-REAR, HALF)]
    points = []
    for (ax, ay), (bx, by) in zip(corners, corners[1:] + corners[:1]):
        n = max(2, int(math.hypot(bx - ax, by - ay) / spacing))
        for t in np.linspace(0, 1, n, endpoint=False):
            px, py = ax + (bx - ax) * t, ay + (by - ay) * t
            points.append((x + c * px - s * py, y + s * px + c * py))
    return np.array(points)


def _sweep(start, end, step=0.02, angle_step=0.035):
    distance = math.hypot(end[0] - start[0], end[1] - start[1])
    count = max(1, int(math.ceil(max(distance / step, abs(end[2] - start[2]) / angle_step))))
    return [tuple(start[k] + (end[k] - start[k]) * i / count for k in range(3))
            for i in range(count + 1)]


def demo_moves():
    """Return the demo's moves as straight segments (Nav2's own paths stay near these)."""
    up = math.pi / 2
    junction = (6.8, 1.3, 0.0)
    moves = [(STATION, STATION_STAGING),
             (STATION_STAGING, (STATION_STAGING[0], 1.3, 0.0)),
             ((STATION_STAGING[0], 1.3, 0.0), junction),
             (junction, (6.8, 1.3, up)),
             ((6.8, 1.3, up), (6.8, URINAL_STAGING_Y, up))]
    for x in URINAL_X:
        staging, dock = (x, URINAL_STAGING_Y, up), (x, URINAL_DOCK_Y, up)
        moves += [((6.8, URINAL_STAGING_Y, up), staging), (staging, dock)]
    return moves


def test_routes_clear(shapes):
    low = [s for s in shapes.values() if s.z_range[0] < ROBOT_TOP and s.z_range[1] > BAND[0]]
    worst = (np.inf, None)
    for start, end in demo_moves():
        for pose in _sweep(start, end):
            outline = _footprint_outline(pose)
            for s in low:
                d = float(s.signed_distance(outline).min())
                if d < worst[0]:
                    worst = (d, (s.name, pose))
    assert worst[0] >= CLEARANCE, f'closest approach {worst[0]:.3f} m: {worst[1]}'


def test_one_shadowed_light(root):
    lights = root.find('world').findall('light')
    shadowed = [lt for lt in lights
                if (lt.findtext('cast_shadows') or 'false').strip() == 'true']
    assert len(shadowed) == 1
    assert len(lights) <= 3
