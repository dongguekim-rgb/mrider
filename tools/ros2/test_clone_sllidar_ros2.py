"""Verify pin enforcement and local-work preservation without network access."""
from pathlib import Path
import os
import subprocess

import pytest
import yaml

SCRIPT = Path(__file__).with_name('clone_sllidar_ros2.sh')
URL = 'https://github.com/Slamtec/sllidar_ros2.git'


def git(path, *args):
    return subprocess.check_output(['git', '-C', str(path), *args], text=True).strip()


@pytest.fixture
def source(tmp_path):
    root = tmp_path / 'fixture'
    root.mkdir()
    git(root, 'init', '--quiet')
    git(root, 'config', 'user.name', 'Fixture')
    git(root, 'config', 'user.email', 'fixture@example.invalid')
    (root / 'source.txt').write_text('fixture source\n')
    git(root, 'add', 'source.txt')
    git(root, 'commit', '--quiet', '-m', 'fixture')
    git(root, 'remote', 'add', 'origin', URL)
    return root, git(root, 'rev-parse', 'HEAD')


def manifest(tmp_path, revision):
    path = tmp_path / 'sensors.repos'
    path.write_text(yaml.safe_dump({'repositories': {'src/sllidar_ros2': {
        'type': 'git', 'url': URL, 'version': revision}}}))
    return path


def invoke(workspace, pin, env=None):
    return subprocess.run(['bash', str(SCRIPT), str(workspace), str(pin)],
                          text=True, capture_output=True, env=env)


def checkout(tmp_path, source):
    workspace = tmp_path / 'workspace'
    dest = workspace / 'src' / 'sllidar_ros2'
    dest.parent.mkdir(parents=True)
    source[0].rename(dest)
    return workspace, dest


def test_fresh_clone_uses_pinned_commit(tmp_path, source):
    """Git URL rewriting supplies an offline source; no GitHub request occurs."""
    pin = manifest(tmp_path, source[1])
    workspace = tmp_path / 'workspace'
    env = os.environ.copy()
    # GIT_CONFIG_PARAMETERS also works with the host's older Git release.
    env['GIT_CONFIG_PARAMETERS'] = (
        f"'url.{source[0].as_uri()}.insteadOf={URL}'")
    result = invoke(workspace, pin, env)
    assert result.returncode == 0, result.stderr
    assert git(workspace / 'src/sllidar_ros2', 'rev-parse', 'HEAD') == source[1]


def test_existing_pin_is_reused(tmp_path, source):
    pin = manifest(tmp_path, source[1])
    workspace, dest = checkout(tmp_path, source)
    result = invoke(workspace, pin)
    assert result.returncode == 0, result.stderr
    assert git(dest, 'status', '--porcelain') == ''


def test_dirty_checkout_is_preserved(tmp_path, source):
    pin = manifest(tmp_path, source[1])
    workspace, dest = checkout(tmp_path, source)
    (dest / 'source.txt').write_text('local work\n')
    result = invoke(workspace, pin)
    assert result.returncode == 2
    assert (dest / 'source.txt').read_text() == 'local work\n'
    assert git(dest, 'rev-parse', 'HEAD') == source[1]


def test_other_revision_is_preserved(tmp_path, source):
    pin = manifest(tmp_path, '0' * 40)
    workspace, dest = checkout(tmp_path, source)
    result = invoke(workspace, pin)
    assert result.returncode == 2
    assert git(dest, 'rev-parse', 'HEAD') == source[1]


def test_wrong_origin_is_preserved(tmp_path, source):
    pin = manifest(tmp_path, source[1])
    workspace, dest = checkout(tmp_path, source)
    git(dest, 'remote', 'set-url', 'origin', 'https://example.invalid/other.git')
    assert invoke(workspace, pin).returncode == 2
    assert git(dest, 'remote', 'get-url', 'origin') == 'https://example.invalid/other.git'


def test_symlink_is_refused(tmp_path, source):
    pin = manifest(tmp_path, source[1])
    workspace = tmp_path / 'workspace'
    dest = workspace / 'src/sllidar_ros2'
    dest.parent.mkdir(parents=True)
    dest.symlink_to(source[0], target_is_directory=True)
    assert invoke(workspace, pin).returncode == 2
    assert dest.is_symlink()


def test_unpinned_manifest_is_refused_before_clone(tmp_path):
    workspace = tmp_path / 'workspace'
    assert invoke(workspace, manifest(tmp_path, 'main')).returncode != 0
    assert not workspace.exists()
