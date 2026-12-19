# Copyright 2026 MRider team contributors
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

"""Exercise vehicle self-return masking on LaserScan messages."""

import math

from mitt_localization.scan_mask import ScanSectorMask
import numpy as np
import pytest
from sensor_msgs.msg import LaserScan


def make_scan(start_deg, step_deg, ranges):
    """Make equally spaced beams with timestamps and identifiable intensities."""
    scan = LaserScan()
    scan.header.frame_id = 'laser_link'
    scan.header.stamp.sec = 100
    scan.header.stamp.nanosec = 123
    scan.angle_min = math.radians(start_deg)
    scan.angle_max = math.radians(start_deg + (len(ranges) - 1) * step_deg)
    scan.angle_increment = math.radians(step_deg)
    scan.time_increment = 0.00025
    scan.scan_time = 0.083
    scan.range_min = 0.05
    scan.range_max = 16.0
    scan.ranges = [float(r) for r in ranges]
    scan.intensities = [float(i + 1) for i in range(len(ranges))]
    return scan


def test_only_self_returns_and_invalid_rays_inside_sector_are_masked():
    """Keep closer obstacles, farther walls and returns outside the rack angle."""
    raw = make_scan(-40, 10, [0.4, 0.36, 0.49, 0.22, math.inf, 3.0, -1.0, 0.41, 0.45])
    filtered = ScanSectorMask(-30., 30., 0.36, 0.49).apply(raw)
    np.testing.assert_allclose(filtered.ranges, [0.4, np.nan, np.nan, 0.22, np.nan,
                                                 3.0, np.nan, np.nan, 0.45])
    assert list(filtered.intensities) == [1., 0., 0., 4., 0., 6., 0., 0., 9.]
    assert filtered.header == raw.header
    for field in ('angle_min', 'angle_max', 'angle_increment', 'time_increment',
                  'scan_time', 'range_min', 'range_max'):
        assert getattr(filtered, field) == getattr(raw, field)
    np.testing.assert_allclose(raw.ranges, [0.4, 0.36, 0.49, 0.22, np.inf, 3.0, -1., 0.41, 0.45])
    assert list(raw.intensities) == list(range(1, 10))


@pytest.mark.parametrize('start,step', [(160., 10.), (-160., -10.)])
def test_wrapping_full_sector_with_optional_empty_intensities(start, step):
    """The 170° to -170° arc crosses the angle seam for either scan direction."""
    raw = make_scan(start, step, [2.] * 5)
    raw.intensities = []
    filtered = ScanSectorMask(170., -170.).apply(raw)
    np.testing.assert_allclose(filtered.ranges, [2., np.nan, np.nan, np.nan, 2.])
    assert not filtered.intensities


@pytest.mark.parametrize('config', [
    (0., 0.), (-180., 180.), (180., -180.), (0., math.nan), (0., 361.),
    (-30., 30., -0.1, 1.0), (-30., 30., 0.6, 0.4), (-30., 30., 0.0, math.inf),
])
def test_reject_invalid_mask_configuration(config):
    """Reject empty, ambiguous or unbounded sectors and invalid distance intervals."""
    with pytest.raises(ValueError):
        ScanSectorMask(*config)


def test_reject_malformed_scans():
    """Malformed measurements cannot silently shift mask indices."""
    mask = ScanSectorMask(-30., 30.)
    with pytest.raises(ValueError, match='no beams'):
        mask.apply(make_scan(0., 1., []))
    with pytest.raises(ValueError, match='zero angular increment'):
        mask.apply(make_scan(0., 0., [1., 2.]))
    raw = make_scan(0., 1., [1., 2.])
    raw.intensities = [2.]
    with pytest.raises(ValueError, match='intensity count'):
        mask.apply(raw)
