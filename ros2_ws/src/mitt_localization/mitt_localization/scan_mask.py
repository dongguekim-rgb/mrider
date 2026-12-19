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

"""Mask an occluded sector in the beam coordinates of a LaserScan."""

from array import array
from copy import deepcopy
import math


class ScanSectorMask:
    """Exclude beams in the counterclockwise sector from the first angle to the second."""

    def __init__(self, angle_min_deg, angle_max_deg, min_self_range=0.0, max_self_range=0.0):
        """Configure a sector in degrees and an optional self-return interval in metres."""
        if not all(math.isfinite(v) for v in (
                angle_min_deg, angle_max_deg, min_self_range, max_self_range)):
            raise ValueError('Mask angles and self-return ranges must be finite')
        span = angle_max_deg - angle_min_deg
        if not 0.0 < abs(span) < 360.0:
            raise ValueError('Mask angles must define a nonempty sector smaller than a full turn')
        if not 0.0 <= min_self_range <= max_self_range:
            raise ValueError('Expected 0 <= min_self_range <= max_self_range')
        self.half_width = math.radians(span % 360.0) / 2
        self.center = math.radians(angle_min_deg % 360.0) + self.half_width
        # Compare limits in LaserScan.ranges' float32 precision, including both endpoints.
        self.min_self_range, self.max_self_range = array('f', (min_self_range, max_self_range))

    def apply(self, scan):
        """Return a filtered copy with the original beam indexing and acquisition time."""
        if not scan.ranges:
            raise ValueError('LaserScan has no beams')
        if not all(math.isfinite(v) for v in (
                scan.angle_min, scan.angle_max, scan.angle_increment)):
            raise ValueError('LaserScan has nonfinite angular metadata')
        if len(scan.ranges) > 1 and scan.angle_increment == 0.0:
            raise ValueError('LaserScan has zero angular increment')
        if not 0.0 <= scan.range_min < scan.range_max:
            raise ValueError('LaserScan has invalid range limits')
        if scan.intensities and len(scan.intensities) != len(scan.ranges):
            raise ValueError('LaserScan intensity count differs from beam count')

        filtered = deepcopy(scan)
        for i, distance in enumerate(scan.ranges):
            angle = scan.angle_min + i * scan.angle_increment
            offset = math.remainder(angle - self.center, math.tau)
            # LaserScan angular metadata is float32; include both boundary rays.
            if abs(offset) > self.half_width + 1e-6:
                continue
            valid_return = math.isfinite(distance) and scan.range_min <= distance <= scan.range_max
            if self.max_self_range and valid_return:
                if distance < self.min_self_range or distance > self.max_self_range:
                    continue
            filtered.ranges[i] = math.nan
            if filtered.intensities:
                filtered.intensities[i] = 0.0
        return filtered
