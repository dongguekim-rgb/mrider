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

"""Mask vehicle self-returns in a LaserScan: by beam sector, and by footprint."""

from array import array
from copy import deepcopy
import json
import math


def parse_footprint(text):
    """Nav2's footprint string '[[x, y], ...]' as a list of (x, y) in base_link."""
    try:
        points = json.loads(text)
        polygon = [(float(x), float(y)) for x, y in points]
    except (TypeError, ValueError) as exc:
        raise ValueError(f'Footprint is not [[x, y], ...]: {text!r}') from exc
    if len(polygon) < 3 or not all(math.isfinite(v) for p in polygon for v in p):
        raise ValueError(f'Footprint needs at least 3 finite corners: {text!r}')
    return polygon


class FootprintMask:
    """
    Exclude every return whose end point lies on the vehicle itself.

    The end point is taken into base_link with the laser's mounting pose, and
    dropped when it is inside the footprint polygon or within margin of its
    edge. Whatever the beam angle: the body cannot be an obstacle.
    """

    def __init__(self, polygon, margin=0.0):
        """Configure the footprint corners in base_link and an outward margin in metres."""
        if len(polygon) < 3:
            raise ValueError('Footprint needs at least 3 corners')
        if not (math.isfinite(margin) and margin >= 0.0):
            raise ValueError('Footprint margin must be finite and >= 0')
        self.polygon = [(float(x), float(y)) for x, y in polygon]
        self.margin = float(margin)
        xs = [x for x, _ in self.polygon]
        ys = [y for _, y in self.polygon]
        self.box = (min(xs) - margin, max(xs) + margin, min(ys) - margin, max(ys) + margin)

    def contains(self, x, y):
        """Whether base_link point (x, y) is on the body, margin included."""
        x0, x1, y0, y1 = self.box
        if not (x0 <= x <= x1 and y0 <= y <= y1):
            return False
        inside = False
        n = len(self.polygon)
        for i in range(n):
            ax, ay = self.polygon[i]
            bx, by = self.polygon[(i + 1) % n]
            if (ay > y) != (by > y) and x < ax + (y - ay) * (bx - ax) / (by - ay):
                inside = not inside
            if self.margin and _segment_distance(x, y, ax, ay, bx, by) <= self.margin:
                return True
        return inside

    def apply(self, scan, laser_x, laser_y, laser_yaw):
        """Return a filtered copy; the laser's pose (x, y, yaw) is in base_link."""
        filtered = deepcopy(scan)
        cos_yaw, sin_yaw = math.cos(laser_yaw), math.sin(laser_yaw)
        for i, distance in enumerate(scan.ranges):
            if not (math.isfinite(distance) and scan.range_min <= distance <= scan.range_max):
                continue
            angle = scan.angle_min + i * scan.angle_increment
            lx, ly = distance * math.cos(angle), distance * math.sin(angle)
            if not self.contains(laser_x + cos_yaw * lx - sin_yaw * ly,
                                 laser_y + sin_yaw * lx + cos_yaw * ly):
                continue
            filtered.ranges[i] = math.nan
            if filtered.intensities:
                filtered.intensities[i] = 0.0
        return filtered


def _segment_distance(px, py, ax, ay, bx, by):
    """Distance from point p to segment ab."""
    dx, dy = bx - ax, by - ay
    length2 = dx * dx + dy * dy
    t = 0.0 if length2 == 0.0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / length2))
    return math.hypot(px - ax - t * dx, py - ay - t * dy)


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
