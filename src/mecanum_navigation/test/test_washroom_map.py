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
The washroom demo map, written from washroom.sdf by tools/make_booth_map.py.

It must match the world (AMCL localizes on it) and leave every dock and staging pose of the
demo free, so that Nav2 accepts the staging goals and the docking server's approach.
"""

import math
import os

from mecanum_localization import map_compare as mc
import numpy as np
import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
MAP_YAML = os.path.join(HERE, '..', 'maps', 'washroom.yaml')
WORLD = os.path.join(HERE, '..', '..', 'mecanum_simulation', 'worlds', 'washroom.sdf')
FRONT, REAR, HALF = 0.421, 0.405, 0.258
FREE = 254
DOCKS = [(0.821, 1.3, math.pi)] + [(x, 7.929, math.pi / 2) for x in (5.6, 6.8, 8.0, 9.2)]
STAGING = [(1.821, 1.3, math.pi)] + [(x, 6.929, math.pi / 2) for x in (5.6, 6.8, 8.0, 9.2)]


@pytest.fixture(scope='module')
def grid():
    """Return (pixels, cell centres as an HxWx2 array) of the map."""
    with open(MAP_YAML) as f:
        meta = yaml.safe_load(f)
    pixels = mc.read_pgm(os.path.join(os.path.dirname(MAP_YAML), meta['image']))
    res = meta['resolution']
    x0, y0 = meta['origin'][:2]
    height, width = pixels.shape
    cols, rows = np.meshgrid(np.arange(width), np.arange(height))
    centres = np.dstack([x0 + (cols + 0.5) * res, y0 + (height - 1 - rows + 0.5) * res])
    return pixels, centres


def test_map_matches_world(grid):
    pixels, centres = grid
    shapes = mc.expected_shapes(mc.load_world_shapes(WORLD), 0.13)
    occupied = centres[pixels == 0]
    distance = np.min([np.abs(s.signed_distance(occupied)) for s in shapes], axis=0)
    assert distance.max() <= 0.04
    for s in shapes:
        assert (np.abs(s.signed_distance(occupied)) <= 0.04).any(), f'{s.name} not in the map'


def footprint_cells(centres, pose, grow):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = centres[..., 0] - x, centres[..., 1] - y
    bx, by = c * dx + s * dy, -s * dx + c * dy
    return (bx <= FRONT + grow) & (bx >= -REAR - grow) & (np.abs(by) <= HALF + grow)


@pytest.mark.parametrize('pose', DOCKS)
def test_dock_footprint_free(grid, pose):
    pixels, centres = grid
    assert (pixels[footprint_cells(centres, pose, 0.0)] == FREE).all()


@pytest.mark.parametrize('pose', STAGING)
def test_staging_footprint_free_with_margin(grid, pose):
    pixels, centres = grid
    assert (pixels[footprint_cells(centres, pose, 0.05)] == FREE).all()
