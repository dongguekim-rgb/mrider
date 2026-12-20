# Copyright 2026 Jaerock Kwon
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

from setuptools import setup

package_name = 'mitt_bench'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    zip_safe=True,
    maintainer='Jaerock Kwon',
    maintainer_email='jrkwon@umich.edu',
    description='Bench measurements for the DBW gates',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'dbw_steer_test = mitt_bench.steer_test:main',
            'dbw_stale_test = mitt_bench.stale_test:main',
            'dbw_link_monitor = mitt_bench.link_monitor:main',
            'dbw_sensor_check = mitt_bench.bringup_check:sensor_main',
            'dbw_joy_check = mitt_bench.bringup_check:joy_main',
        ],
    },
)
