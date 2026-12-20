# Copyright 2026 MRider vehicle 1 team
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
The test-course world is the saved map, wall for wall.

mitt_sim/worlds/test_course.sdf is generated from the map vehicle 1 saved on
2026-12-19 by scripts/map_to_world.py. These tests need no Gazebo: they read
the two files and compare them.
"""
import importlib.util
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import numpy as np
from PIL import Image
import pytest
import yaml

MAP = 'config/maps/test_course_20261219_202702_clean.yaml'


def _repo():
    """Find the repository root from this file, or skip outside a checkout."""
    for parent in Path(__file__).resolve().parents:
        if (parent / 'scripts/map_to_world.py').exists() and (parent / MAP).exists():
            return parent
    pytest.skip('not in a checkout that has scripts/map_to_world.py and the map')


def _generator(repo):
    spec = importlib.util.spec_from_file_location('map_to_world', repo / 'scripts/map_to_world.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _world():
    return Path(get_package_share_directory('mitt_sim')) / 'worlds/test_course.sdf'


def _wall_boxes():
    """Return the (x, y, size_x, size_y, size_z) of every wall collision."""
    root = ET.parse(_world()).getroot()
    walls = [m for m in root.iter('model') if m.get('name') == 'walls']
    assert len(walls) == 1
    out = []
    for collision in walls[0].iter('collision'):
        x, y = (float(v) for v in collision.findtext('pose').split()[:2])
        sx, sy, sz = (float(v) for v in collision.findtext('geometry/box/size').split())
        out.append((x, y, sx, sy, sz))
    return out


def test_the_installed_world_is_what_the_generator_writes():
    """A hand edit of the world, or a changed map, fails here."""
    repo = _repo()
    assert _world().read_text() == _generator(repo).world(repo / MAP)


def test_the_world_has_a_floor_and_the_plugins_the_twin_needs():
    root = ET.parse(_world()).getroot()
    assert root.find('world').get('name') == 'test_course'
    assert 'floor' in [m.get('name') for m in root.iter('model')]
    plugins = [p.get('filename') for p in root.iter('plugin')]
    for needed in ('gz-sim-physics-system', 'gz-sim-sensors-system', 'gz-sim-imu-system'):
        assert needed in plugins


def test_the_walls_cover_exactly_the_occupied_cells_of_the_map():
    """Rasterize the boxes back onto the map grid and compare cell by cell."""
    repo = _repo()
    meta = yaml.safe_load((repo / MAP).read_text())
    img = np.array(Image.open((repo / MAP).parent / meta['image']))
    res, (ox, oy) = meta['resolution'], meta['origin'][:2]
    drawn = np.zeros(img.shape, dtype=int)
    for x, y, sx, sy, _ in _wall_boxes():
        c0 = round((x - sx / 2 - ox) / res)
        c1 = round((x + sx / 2 - ox) / res)
        r1 = img.shape[0] - round((y - sy / 2 - oy) / res)
        r0 = img.shape[0] - round((y + sy / 2 - oy) / res)
        drawn[r0:r1, c0:c1] += 1
    assert drawn.max() == 1, 'two wall boxes overlap'
    assert np.array_equal(drawn == 1, img == 0)


def test_the_walls_are_taller_than_the_scan_plane():
    """Vehicle 1 scans at 0.40 m; a lower wall would be invisible to it."""
    assert min(box[4] for box in _wall_boxes()) > 0.40
