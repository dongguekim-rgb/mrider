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

"""Route mapping consumers through the calibrated vehicle's LiDAR mask."""

from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
from launch.actions import GroupAction
from launch_ros.actions import Node, SetRemap


def vehicle_footprint(vehicle):
    """Return the footprint Nav2 uses for this vehicle: estimates + its measured overlay."""
    desc_share = get_package_share_directory('mitt_description')
    config = str(Path(desc_share) / 'config')
    if config not in sys.path:
        sys.path.insert(0, config)
    import vehicle_config

    dims = {**vehicle_config._estimates(desc_share),
            **vehicle_config.load_overlay(desc_share, vehicle)}
    return vehicle_config.footprint(dims)


def with_mapping_scan(vehicle, consumers):
    """
    Keep the driver on the raw scan and scope the remap to map consumers.

    Every return on the vehicle's own footprint is dropped as well as the
    configured sector, so the body never reaches the map or the costmaps.
    """
    share = Path(get_package_share_directory('mitt_localization'))
    mask = share / 'config' / f'vehicle{vehicle}_scan_mask.yaml'
    if not mask.is_file():
        return consumers
    return [
        Node(package='mitt_localization', executable='mask_laser_scan',
             name='mapping_scan_mask', output='screen',
             parameters=[str(mask), {'footprint': vehicle_footprint(vehicle)}]),
        GroupAction(actions=[SetRemap(src='/scan', dst='/mapping/scan'), *consumers]),
    ]
