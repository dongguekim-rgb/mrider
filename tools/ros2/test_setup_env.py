"""Exercise the real workspace setup script without ROS, DDS or vehicle nodes.

The script is copied byte-for-byte into a private workspace so it cannot
source this checkout's build output. Only the optional system ROS underlay
is stubbed; a tiny local overlay records that the actual source path ran.
"""

import json
import os
from pathlib import Path
import subprocess
import sys

import pytest


SCRIPT = Path(__file__).resolve().parents[2] / 'ros2_ws/setup_env.sh'
MARKER = 'MRIDER_SETUP_ENV_TEST_JSON='


@pytest.fixture
def setup_copy(tmp_path):
    workspace = tmp_path / 'ros2_ws'
    workspace.mkdir()
    copied = workspace / 'setup_env.sh'
    copied.write_bytes(SCRIPT.read_bytes())
    install = workspace / 'install'
    install.mkdir()
    (install / 'setup.bash').write_text('export MRIDER_TEST_OVERLAY_SOURCED=1\n')
    assert copied.read_bytes() == SCRIPT.read_bytes()
    return copied


def invoke(script, vehicle=None, after_source=''):
    # Do not inherit a developer's ROS overlay, exported shell functions,
    # BASH_ENV, or MITT_VEHICLE. No real user shell startup file is loaded.
    environment = {
        'PATH': os.defpath,
        'ROS_DOMAIN_ID': '173',
        'ROS_LOCALHOST_ONLY': '0',
        'RMW_IMPLEMENTATION': 'rmw_cyclonedds_cpp',
    }
    if vehicle is not None:
        environment['MITT_VEHICLE'] = vehicle
    shell = r'''
source() {
    if [ "$1" = /opt/ros/humble/setup.bash ]; then
        return 0
    fi
    builtin source "$@"
}
source "$1"
export MRIDER_TEST_SOURCE_STATUS=$?
'''
    shell += after_source + r'''
"$2" - <<'PY'
import json
import os
keys = ('MITT_VEHICLE', 'ROS_DOMAIN_ID', 'ROS_LOCALHOST_ONLY',
        'RMW_IMPLEMENTATION', 'GZ_IP', 'GZ_VERSION', 'PYTHONNOUSERSITE',
        'MRIDER_TEST_OVERLAY_SOURCED', 'MRIDER_TEST_SOURCE_STATUS')
print('MRIDER_SETUP_ENV_TEST_JSON=' + json.dumps({k: os.environ.get(k) for k in keys}))
PY
'''
    result = subprocess.run(
        ['/bin/bash', '--noprofile', '--norc', '-c', shell,
         'mrider-setup-env-test', str(script), sys.executable],
        env=environment, text=True, capture_output=True, timeout=10)
    assert result.returncode == 0, result.stdout + result.stderr
    snapshots = [line[len(MARKER):] for line in result.stdout.splitlines()
                 if line.startswith(MARKER)]
    assert len(snapshots) == 1, result.stdout
    state = json.loads(snapshots[0])
    assert state['MRIDER_TEST_SOURCE_STATUS'] == '0'
    assert state['MRIDER_TEST_OVERLAY_SOURCED'] == '1'
    assert state['RMW_IMPLEMENTATION'] == 'rmw_fastrtps_cpp'
    assert state['GZ_IP'] == '127.0.0.1'
    assert state['GZ_VERSION'] == 'harmonic'
    assert state['PYTHONNOUSERSITE'] == '1'
    return state, result


@pytest.mark.parametrize('vehicle', ['1', '2', '3', '88'])
def test_vehicle_sets_own_domain_and_allows_micro_ros_agent(setup_copy, vehicle):
    state, result = invoke(setup_copy, vehicle)
    assert state['ROS_DOMAIN_ID'] == str(10 + int(vehicle))
    assert state['ROS_LOCALHOST_ONLY'] == '0'
    assert 'REAL VEHICLE ' + vehicle in result.stdout
    assert 'micro-ROS agent is visible' in result.stdout
    assert not result.stderr


def test_unset_vehicle_preserves_test_domain_and_enables_localhost(setup_copy):
    state, result = invoke(setup_copy)
    assert state['MITT_VEHICLE'] is None
    assert state['ROS_DOMAIN_ID'] == '173'
    assert state['ROS_LOCALHOST_ONLY'] == '1'
    assert 'ROS_DOMAIN_ID=173 (set outside this script)' in result.stdout
    assert not result.stderr


@pytest.mark.parametrize('vehicle', ['1', '2', '3', '88'])
def test_synthetic_test_profile_is_explicitly_reasserted_after_setup(setup_copy, vehicle):
    # Source the official setup first, then apply the isolated synthetic-test
    # profile. This ordering must not leave fake DBW packets in a vehicle domain.
    state, _ = invoke(setup_copy, vehicle, after_source='''
unset MITT_VEHICLE
export ROS_DOMAIN_ID=173
export ROS_LOCALHOST_ONLY=1
''')
    assert state['MITT_VEHICLE'] is None
    assert state['ROS_DOMAIN_ID'] == '173'
    assert state['ROS_LOCALHOST_ONLY'] == '1'


@pytest.mark.parametrize('vehicle', ['0', '4', '-1', 'not-a-vehicle'])
def test_invalid_vehicle_warns_and_preserves_existing_domain(setup_copy, vehicle):
    # This sourced helper diagnoses an invalid number; it does not exit the
    # caller's shell or promise a nonzero status. The domain must stay intact.
    state, result = invoke(setup_copy, vehicle)
    assert state['ROS_DOMAIN_ID'] == '173'
    assert state['ROS_LOCALHOST_ONLY'] == '1'
    assert 'MITT_VEHICLE must be 1, 2, 3 or 88' in result.stderr
    assert 'ROS_DOMAIN_ID NOT set' in result.stderr
    assert 'REAL VEHICLE' not in result.stdout
