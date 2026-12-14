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
Write the washroom demo world, mecanum_simulation/worlds/washroom.sdf.

    tools/make_washroom_world.py            # writes the world file
    tools/make_washroom_world.py --out F    # somewhere else

The world is generated so that its many decorative visuals stay consistent with the few
collisions the map and the docks rest on. Edit this script, not the world file. The rules it
keeps (and src/mecanum_simulation/test/test_washroom_world.py checks):

- Collisions are boxes (and one cylinder, the plant), solid from the floor, so the 2D
  lidar's 0.13 m plane sees every fixture and tools/make_booth_map.py can draw the map.
- Between 0.04 and 0.90 m (the costmaps' obstacle band) every visual stays within 1.2 cm of a
  collision: the simulated lidars and camera render visuals, the map is made of collisions.
  Floor markings are 2 mm decals, below the band.
- Primitives only, one static model for the building, one shadowed light.

Design: docs/superpowers/specs/2026-12-05-washroom-nav2-demo-design.md.
"""

import argparse
import math
import os

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(REPO, 'src', 'mecanum_simulation', 'worlds', 'washroom.sdf')

H = 2.4            # wall height
T = 0.1            # wall thickness
URINAL_X = (5.6, 6.8, 8.0, 9.2)
URINAL_DOCK_Y = 7.929
FRONT, REAR, HALF = 0.421, 0.405, 0.258
STATION = (0.821, 1.3)

# name: (rgb, specular, emissive rgb or None)
MATERIALS = {
    'wall': ((0.93, 0.92, 0.89), 0.1, None),
    'wall_glass': ((0.62, 0.78, 0.86), 0.1, None),
    'wainscot': ((0.78, 0.86, 0.88), 0.4, None),
    'wainscot_wash': ((0.86, 0.90, 0.93), 0.5, None),
    'accent': ((0.10, 0.45, 0.55), 0.2, None),
    'urinal_tile': ((0.20, 0.30, 0.40), 0.5, None),
    'ceramic': ((0.98, 0.98, 0.98), 0.8, None),
    'ceramic_shade': ((0.80, 0.84, 0.88), 0.6, None),
    'bowl': ((0.55, 0.62, 0.68), 0.8, None),
    'chrome': ((0.75, 0.77, 0.80), 1.0, None),
    'black': ((0.06, 0.06, 0.07), 0.6, None),
    'sensor_red': ((0.9, 0.1, 0.1), 0.5, (0.6, 0.0, 0.0)),
    'wood': ((0.55, 0.38, 0.24), 0.2, None),
    'wood_dark': ((0.38, 0.26, 0.16), 0.2, None),
    'stone': ((0.20, 0.21, 0.23), 0.7, None),
    'mirror': ((0.70, 0.80, 0.88), 1.0, None),
    'lamp_warm': ((1.0, 0.95, 0.80), 0.2, (1.0, 0.92, 0.75)),
    'door': ((0.36, 0.55, 0.60), 0.3, None),
    'pilaster': ((0.22, 0.30, 0.34), 0.3, None),
    'free_green': ((0.2, 0.8, 0.3), 0.3, (0.1, 0.6, 0.2)),
    'floor_corridor': ((0.80, 0.78, 0.74), 0.2, None),
    'floor_light': ((0.90, 0.91, 0.92), 0.3, None),
    'floor_dark': ((0.70, 0.74, 0.78), 0.3, None),
    'guide_yellow': ((0.98, 0.78, 0.10), 0.2, None),
    'spot_blue': ((0.15, 0.55, 0.90), 0.2, None),
    'pad': ((0.05, 0.62, 0.62), 0.3, None),
    'pad_border': ((0.03, 0.32, 0.36), 0.3, None),
    'white_line': ((0.97, 0.97, 0.97), 0.2, None),
    'tower': ((0.17, 0.19, 0.22), 0.6, None),
    'tower_panel': ((0.85, 0.87, 0.90), 0.5, None),
    'glow_green': ((0.2, 1.0, 0.45), 0.2, (0.1, 1.0, 0.4)),
    'copper': ((0.80, 0.50, 0.25), 0.9, None),
    'bolt': ((1.0, 0.80, 0.10), 0.3, (0.5, 0.4, 0.0)),
    'sign_blue': ((0.10, 0.30, 0.70), 0.3, None),
    'art_1': ((0.92, 0.55, 0.30), 0.2, None),
    'art_2': ((0.30, 0.60, 0.65), 0.2, None),
    'art_3': ((0.95, 0.85, 0.55), 0.2, None),
    'pot': ((0.30, 0.30, 0.32), 0.3, None),
    'leaf': ((0.20, 0.50, 0.22), 0.2, None),
    'leaf_light': ((0.35, 0.62, 0.28), 0.2, None),
    'dryer': ((0.85, 0.86, 0.88), 0.9, None),
    'ground': ((0.55, 0.57, 0.58), 0.1, None),
}


def f(*values):
    return ' '.join(f'{v:.4f}'.rstrip('0').rstrip('.') if v != 0 else '0' for v in values)


def material(name):
    rgb, spec, emissive = MATERIALS[name]
    out = (f'<material><ambient>{f(*rgb)} 1</ambient><diffuse>{f(*rgb)} 1</diffuse>'
           f'<specular>{f(spec, spec, spec)} 1</specular>')
    if emissive:
        out += f'<emissive>{f(*emissive)} 1</emissive>'
    return out + '</material>'


def box(sx, sy, sz):
    return f'<box><size>{f(sx, sy, sz)}</size></box>'


def cyl(r, length):
    return f'<cylinder><radius>{f(r)}</radius><length>{f(length)}</length></cylinder>'


def sphere(r):
    return f'<sphere><radius>{f(r)}</radius></sphere>'


def ellipsoid(rx, ry, rz):
    return f'<ellipsoid><radii>{f(rx, ry, rz)}</radii></ellipsoid>'


class Link:
    """One link of the building: collisions and visuals in the world frame."""

    def __init__(self, name):
        self.name = name
        self.parts = []

    def collide(self, pose, geometry):
        n = sum(1 for p in self.parts if p.startswith('<collision'))
        self.parts.append(f'<collision name="c{n}"><pose>{f(*pose)}</pose>'
                          f'<geometry>{geometry}</geometry></collision>')
        return self

    def show(self, pose, geometry, mat, transparency=None):
        n = sum(1 for p in self.parts if p.startswith('<visual'))
        extra = f'<transparency>{transparency}</transparency>' if transparency else ''
        if len(pose) == 3:
            pose = (*pose, 0, 0, 0)
        self.parts.append(f'<visual name="v{n}"><pose>{f(*pose)}</pose>'
                          f'<geometry>{geometry}</geometry>{material(mat)}{extra}</visual>')
        return self

    def solid(self, centre, size, mat, transparency=None):
        """Add a box that is both collision and visual."""
        self.collide((*centre, 0, 0, 0), box(*size))
        return self.show(centre, box(*size), mat, transparency)

    def sdf(self):
        body = '\n        '.join(self.parts)
        return f'      <link name="{self.name}">\n        {body}\n      </link>'


def extent_box(x0, x1, y0, y1, z0, z1):
    """Return (centre, size) of an axis-aligned box from its extents."""
    return (((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2), (x1 - x0, y1 - y0, z1 - z0))


def decal(link, x0, x1, y0, y1, mat, layer=0):
    """Add a floor marking, 2 mm thick; higher layers sit on lower ones."""
    z = 0.001 + 0.002 * layer
    c, s = extent_box(x0, x1, y0, y1, z - 0.001, z + 0.001)
    link.show(c, box(*s), mat)


def strip(link, a, b, width, mat, layer=1):
    """Add a straight floor line from a to b."""
    (ax, ay), (bx, by) = a, b
    length = math.hypot(bx - ax, by - ay)
    yaw = math.atan2(by - ay, bx - ax)
    z = 0.001 + 0.002 * layer
    link.show(((ax + bx) / 2, (ay + by) / 2, z, 0, 0, yaw), box(length, width, 0.002), mat)


def outline(link, x0, x1, y0, y1, width, mat, layer=1):
    w = width / 2
    strip(link, (x0 - w, y0), (x1 + w, y0), width, mat, layer)
    strip(link, (x0 - w, y1), (x1 + w, y1), width, mat, layer)
    strip(link, (x0, y0), (x0, y1), width, mat, layer)
    strip(link, (x1, y0), (x1, y1), width, mat, layer)


def walls():
    links = []

    def wall(name, x0, x1, y0, y1, mat='wall', transparency=None, z0=0.0, z1=H):
        c, s = extent_box(x0, x1, y0, y1, z0, z1)
        links.append(Link(name).solid(c, s, mat, transparency))
        return links[-1]

    # corridor x 0..13, y 0..2.6; washroom x 3.5..11.5, y 2.7..8.95
    wall('corridor_wall_south', -T, 13 + T, -T, 0, 'wall_glass', 0.6)
    wall('corridor_wall_west', -T, 0, 0, 2.6)
    wall('corridor_wall_east', 13, 13 + T, 0, 2.6, 'wall_glass', 0.6)
    wall('corridor_wall_north_a', -T, 6.0, 2.6, 2.6 + T)
    wall('corridor_wall_north_b', 7.6, 13 + T, 2.6, 2.6 + T)
    wall('opening_header', 6.0, 7.6, 2.6, 2.6 + T, z0=2.1)
    wall('washroom_wall_west', 3.5 - T, 3.5, 2.6 + T, 8.95 + T)
    wall('washroom_wall_east', 11.5, 11.5 + T, 2.6 + T, 8.95 + T, 'wall_glass', 0.6)
    wall('washroom_wall_north', 3.5 - T, 11.5 + T, 8.95, 8.95 + T)

    # wall finish, 1 cm proud, 1.1 m high, with an accent line above (no collision)
    finish = Link('wall_finish')

    def panel(x0, x1, y0, y1, z0, z1, mat):
        c, s = extent_box(x0, x1, y0, y1, z0, z1)
        finish.show(c, box(*s), mat)

    for x0, x1 in ((0.0, 6.0), (7.6, 13.0)):        # corridor side of the north wall
        panel(x0, x1, 2.59, 2.6, 0.0, 1.1, 'wainscot')
        panel(x0, x1, 2.59, 2.6, 1.1, 1.14, 'accent')
    for x0, x1 in ((3.5, 6.0), (7.6, 11.5)):        # washroom side of the south wall
        panel(x0, x1, 2.7, 2.71, 0.0, 1.1, 'wainscot_wash')
        panel(x0, x1, 2.7, 2.71, 1.1, 1.14, 'accent')
    panel(3.5, 11.5, 8.94, 8.95, 0.0, 1.1, 'wainscot_wash')    # north wall, behind urinals
    panel(3.5, 11.5, 8.94, 8.95, 1.1, 1.14, 'accent')
    panel(0.0, 0.01, 0.4, 2.2, 0.0, 2.2, 'accent')             # dock's wall, behind the tower
    # door frame trims at the opening's jambs
    # door frame trims round the opening's jambs: 8 mm into the opening, 8 mm proud
    panel(5.94, 6.008, 2.592, 2.708, 0.0, 2.1, 'pilaster')
    panel(7.592, 7.66, 2.592, 2.708, 0.0, 2.1, 'pilaster')
    panel(5.96, 7.64, 2.59, 2.71, 2.08, 2.14, 'pilaster')
    links.append(finish)
    return links


def urinal(i, x):
    link = Link(f'urinal_{i}')
    face, wall = 8.60, 8.95
    c, s = extent_box(x - 0.2, x + 0.2, face, wall, 0.0, 1.1)
    link.collide((*c, 0, 0, 0), box(*s))
    link.show((x, 8.80, 0.175), box(0.36, 0.30, 0.35), 'ceramic_shade')    # pedestal
    link.show((x, 8.775, 0.725), box(0.40, 0.35, 0.75), 'ceramic')         # body
    link.show((x, 8.775, 1.10), ellipsoid(0.2, 0.175, 0.03), 'ceramic')    # rounded top
    link.show((x, 8.596, 0.70), box(0.26, 0.012, 0.42), 'bowl')            # bowl opening
    link.show((x, 8.65, 0.40, math.pi / 2, 0, math.pi / 2), cyl(0.05, 0.40), 'ceramic')
    # flush valve, pipe and sensor, above the band
    link.show((x, 8.90, 1.30), cyl(0.02, 0.36), 'chrome')
    link.show((x, 8.90, 1.50), sphere(0.045), 'chrome')
    link.show((x, 8.925, 1.50, math.pi / 2, 0, 0), cyl(0.025, 0.05), 'chrome')
    link.show((x, 8.92, 1.20), box(0.09, 0.05, 0.06), 'black')
    link.show((x, 8.894, 1.20), box(0.02, 0.003, 0.02), 'sensor_red')
    # tile panel behind, 1.5 mm in front of the wainscot
    link.show((x, 8.9435, 1.0), box(0.70, 0.01, 1.9), 'urinal_tile')
    return link


def vanity():
    link = Link('vanity')
    x0, x1, y0, y1 = 10.95, 11.5, 4.2, 7.0
    c, s = extent_box(x0, x1, y0, y1, 0.0, 0.85)
    link.collide((*c, 0, 0, 0), box(*s))
    link.show((11.235, 5.6, 0.40), box(0.53, 2.8, 0.80), 'wood')
    for k in range(1, 6):                      # cabinet door lines
        link.show((10.955, y0 + k * 2.8 / 6, 0.42), box(0.012, 0.02, 0.7), 'wood_dark')
    link.show((11.225, 5.6, 0.0325), box(0.55, 2.8, 0.065), 'wood_dark')  # plinth
    link.show((11.225, 5.6, 0.825), box(0.55, 2.8, 0.05), 'stone')
    for y in (4.7, 5.6, 6.5):
        link.show((11.2, y, 0.86), ellipsoid(0.17, 0.22, 0.05), 'ceramic')
        link.show((11.2, y, 0.866), ellipsoid(0.13, 0.17, 0.045), 'ceramic_shade')
        link.show((11.43, y, 0.95), cyl(0.018, 0.2), 'chrome')
        link.show((11.36, y, 1.04, 0, math.pi / 2, 0), cyl(0.015, 0.16), 'chrome')
        link.show((11.48, y + 0.3, 1.15), box(0.04, 0.08, 0.14), 'chrome')   # soap
    link.show((11.494, 5.6, 1.55), box(0.012, 2.6, 0.95), 'mirror')
    link.show((11.49, 5.6, 2.06), box(0.02, 2.64, 0.06), 'black')
    link.show((11.47, 5.6, 2.12), box(0.05, 2.4, 0.04), 'lamp_warm')
    link.show((11.37, 7.8, 1.2), box(0.25, 0.3, 0.32), 'dryer')               # hand dryer
    link.show((11.27, 7.8, 1.05), box(0.04, 0.12, 0.03), 'black')
    return link


def stall_doors():
    """Return the stall doors on the west wall: flush panels, no partitions, no floor gap."""
    link = Link('stall_doors')
    face = 3.5
    for k, y in enumerate((4.0, 5.1, 6.2, 7.3)):
        if k < 3:
            yc = y + 0.55
            link.show((face + 0.006, yc, 1.05), box(0.012, 0.9, 2.0), 'door')
            link.show((face + 0.03, yc - 0.33, 1.05), box(0.05, 0.03, 0.12), 'chrome')
            link.show((face + 0.02, yc - 0.33, 1.25), box(0.03, 0.06, 0.03), 'free_green')
        link.show((face + 0.005, y, 1.1), box(0.01, 0.2, 2.2), 'pilaster')
    link.show((face + 0.005, 5.65, 2.25), box(0.01, 3.5, 0.08), 'pilaster')
    return link


def station():
    tower = Link('station_tower')
    c, s = extent_box(0.0, 0.15, 1.0, 1.6, 0.0, 1.2)
    tower.collide((*c, 0, 0, 0), box(*s))
    tower.show(c, box(0.14, 0.6, 1.2), 'tower')
    tower.show((0.075, 1.3, 1.2), ellipsoid(0.075, 0.3, 0.04), 'tower')
    tower.show((0.15, 1.3, 0.62), box(0.01, 0.5, 0.9), 'tower_panel')
    tower.show((0.155, 1.3, 1.0), box(0.012, 0.42, 0.05), 'glow_green')
    tower.show((0.155, 1.3, 1.12), sphere(0.03), 'glow_green')
    for y in (1.18, 1.42):                                    # charging contacts
        tower.show((0.152, y, 0.22), box(0.012, 0.06, 0.12), 'copper')
    # lightning bolt
    tower.show((0.156, 1.33, 0.72, 0.5, 0, 0), box(0.006, 0.05, 0.2), 'bolt')
    tower.show((0.156, 1.27, 0.56, 0.5, 0, 0), box(0.006, 0.05, 0.2), 'bolt')
    tower.show((0.156, 1.30, 0.64), box(0.006, 0.12, 0.04), 'bolt')
    return tower


def floor():
    link = Link('floor_markings')
    decal(link, 0.0, 13.0, 0.0, 2.6, 'floor_corridor')
    decal(link, 6.0, 7.6, 2.6, 2.7, 'floor_corridor')
    decal(link, 3.5, 11.5, 2.7, 8.95, 'floor_light')
    # big checker squares in the washroom (1 m), dark ones only
    for i in range(8):
        for j in range(7):
            if (i + j) % 2 == 0:
                y0, y1 = 2.7 + j, min(2.7 + j + 1, 8.95)
                decal(link, 3.5 + i, 3.5 + i + 1, y0, y1, 'floor_dark', layer=1)
    # docking station pad, the docked footprint and chevrons pointing in
    sx, sy = STATION
    decal(link, 0.15, 1.55, 0.75, 1.85, 'pad_border', layer=2)
    decal(link, 0.20, 1.50, 0.80, 1.80, 'pad', layer=3)
    outline(link, sx - FRONT, sx + REAR, sy - HALF, sy + HALF, 0.03, 'white_line', layer=4)
    for k in range(3):
        x = 1.75 + 0.25 * k
        strip(link, (x, sy), (x + 0.18, sy + 0.2), 0.05, 'pad', layer=2)
        strip(link, (x, sy), (x + 0.18, sy - 0.2), 0.05, 'pad', layer=2)
    # guide line from the station into the washroom and along the urinals
    strip(link, (2.6, sy), (6.8, sy), 0.06, 'guide_yellow', layer=2)
    strip(link, (6.8, sy - 0.03), (6.8, 6.6), 0.06, 'guide_yellow', layer=2)
    strip(link, (5.0, 6.6), (9.8, 6.6), 0.06, 'guide_yellow', layer=2)
    # a parking spot in front of each urinal, with 1 to 4 dots
    for i, x in enumerate(URINAL_X, start=1):
        outline(link, x - HALF, x + HALF, URINAL_DOCK_Y - REAR, URINAL_DOCK_Y + FRONT, 0.03,
                'spot_blue', layer=2)
        for k in range(i):
            cx = x + (k - (i - 1) / 2) * 0.09
            link.show((cx, URINAL_DOCK_Y - 0.15, 0.006), cyl(0.03, 0.002), 'spot_blue')
    return link


def decor():
    link = Link('decor')
    # sign by the opening, corridor side: a person from a circle and a body
    link.show((5.55, 2.594, 1.6), box(0.36, 0.012, 0.36), 'sign_blue')
    link.show((5.55, 2.587, 1.69, math.pi / 2, 0, 0), cyl(0.04, 0.004), 'white_line')
    link.show((5.55, 2.587, 1.55), box(0.09, 0.004, 0.16), 'white_line')
    # wall art in the corridor, above the band
    for x, mat in ((2.2, 'art_1'), (3.4, 'art_2'), (9.2, 'art_3'), (10.6, 'art_1'),
                   (12.0, 'art_2')):
        link.show((x, 2.59, 1.65), box(0.9, 0.02, 0.6), 'black')
        link.show((x, 2.578, 1.65), box(0.82, 0.006, 0.52), mat)
    return link


def plant():
    link = Link('plant')
    x, y = 12.55, 0.45
    link.collide((x, y, 0.6, 0, 0, 0), cyl(0.3, 1.2))
    link.show((x, y, 0.225), cyl(0.22, 0.45), 'pot')
    leaves = ((0, 0, 0.7, 0.24, 'leaf'), (0.08, 0.06, 0.95, 0.2, 'leaf_light'),
              (-0.07, -0.05, 1.1, 0.17, 'leaf'), (0.0, 0.05, 1.25, 0.12, 'leaf_light'))
    for dx, dy, z, r, mat in leaves:
        link.show((x + dx, y + dy, z), sphere(r), mat)
    return link


HEADER = """<?xml version="1.0" ?>
<!--
  washroom.sdf: the washroom Nav2 docking demo (GENERATED by tools/make_washroom_world.py; edit
  the script, not this file).

  STAND-IN site, made to look good and to be easy for the sensors: wide open floor, every
  fixture solid down to the floor, no glass, no partitions with a floor gap, no sills.

  Layout (metres, world frame = map frame, z up):
    corridor        x 0..13,   y 0..2.6
    docking station at the corridor's west end: charger tower x 0..0.15, y 1.0..1.6; floor pad;
                    the robot docks facing the tower at (0.821, 1.3, yaw pi)
    opening         x 6.0..7.6 in the corridor's north wall (1.6 m, no door)
    washroom        x 3.5..11.5, y 2.7..8.95
    urinals 1..4    floor-standing, x 5.6 / 6.8 / 8.0 / 9.2, front face y = 8.60
    vanity          x 10.95..11.5, y 4.2..7.0, 0.85 m, mirror above
    stall doors     flush panels on the washroom's west wall (decoration)
    plant           corridor, x 12.55, y 0.45
  The south walls and the east walls are translucent in the GUI (visual transparency, which
  only the GUI camera honours); the world is open on top, with an invisible ceiling the
  sensors still see, as in restroom.sdf.
-->
<sdf version="1.9">
  <world name="washroom">

    <physics name="2ms" type="ignored">
      <max_step_size>0.002</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system"
            name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>

    <scene>
      <ambient>0.55 0.55 0.58 1</ambient>
      <background>0.86 0.90 0.94 1</background>
      <grid>false</grid>
    </scene>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>6 4 10 0 0 0</pose>
      <diffuse>0.85 0.85 0.82 1</diffuse>
      <specular>0.25 0.25 0.25 1</specular>
      <direction>-0.35 0.45 -0.85</direction>
    </light>
    <light type="point" name="washroom_lamp">
      <cast_shadows>false</cast_shadows>
      <pose>7.5 5.8 2.3 0 0 0</pose>
      <diffuse>0.55 0.55 0.52 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <attenuation><range>9</range><constant>0.5</constant><linear>0.08</linear><quadratic>0.01</quadratic></attenuation>
    </light>
    <light type="point" name="corridor_lamp">
      <cast_shadows>false</cast_shadows>
      <pose>3.0 1.3 2.3 0 0 0</pose>
      <diffuse>0.45 0.45 0.42 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <attenuation><range>8</range><constant>0.5</constant><linear>0.08</linear><quadratic>0.01</quadratic></attenuation>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>50 50</size></plane></geometry>
          <surface>
            <friction>
              <!-- STAND-IN, as in restroom.sdf -->
              <ode><mu>50</mu></ode>
            </friction>
          </surface>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>50 50</size></plane></geometry>
          {ground}
        </visual>
      </link>
    </model>

    <model name="building">
      <static>true</static>
"""

FOOTER = """    </model>

    <!-- Invisible in the GUI (transparency 1), still seen by the simulated sensors. -->
    <model name="ceiling">
      <static>true</static>
      <pose>6.5 4.5 2.45 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry><box><size>13.2 9.2 0.1</size></box></geometry>
        </collision>
        <visual name="visual">
          <geometry><box><size>13.2 9.2 0.1</size></box></geometry>
          {ceiling}
          <transparency>1.0</transparency>
        </visual>
      </link>
    </model>

  </world>
</sdf>
"""


def world():
    links = walls()
    links += [urinal(i, x) for i, x in enumerate(URINAL_X, start=1)]
    links += [vanity(), stall_doors(), station(), floor(), decor(), plant()]
    return (HEADER.replace('{ground}', material('ground'))
            + '\n'.join(link.sdf() for link in links) + '\n'
            + FOOTER.replace('{ceiling}', material('wall')))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--out', default=OUT)
    args = parser.parse_args(argv)
    with open(args.out, 'w') as fh:
        fh.write(world())
    print(f'wrote {args.out}')


if __name__ == '__main__':
    main()
