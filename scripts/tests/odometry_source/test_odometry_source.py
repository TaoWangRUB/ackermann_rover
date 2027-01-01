#!/usr/bin/env python3
"""start_ros2_nodes.sh and start_jetson_session.sh refuse mapping on the rover without an odometry
source, before they start or stop anything; record_bag.sh --sim records the odometry the simulator
falls back to.

The scripts must never run for real here: one arms the rover, one starts its hardware nodes. Each
test runs a copy in a folder of its own where scripts/lib/dc.sh and every script they call are
stand-ins that only write their name and arguments to a log, and PATH holds nothing but such
stand-ins and a few text tools.

Usage: python3 -m pytest scripts/tests/odometry_source   (on the host; no container, no ROS)"""

import os
import shutil
import subprocess

import pytest

SCRIPTS = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
FLAGS = ('--t265-odom', '--vins-odom', '--cuvslam-odom', '--rgbd-odom')
TEXT_TOOLS = ('bash', 'env', 'dirname', 'basename', 'sed', 'awk', 'grep', 'seq', 'cat', 'date', 'mkdir', 'head')
STAND_INS = ('ssh', 'scp', 'rsync', 'docker', 'docker-compose', 'tmux', 'ros2', 'tailscale', 'ping', 'nc',
             'timeout', 'curl', 'python3', 'sleep', 'pkill', 'kill', 'sudo', 'systemctl')
CALLED_SCRIPTS = ('stop_all.sh', 'activate_rover_manual.sh', 'start_microxrce_agent.sh',
                  'start_px4_bringup_vo.sh', 'record_bag.sh', 'start_ros2_nodes.sh', 'start_jetson_session.sh')
RECORD = '#!/bin/bash\nprintf \'%s\\n\' "${0##*/} $*" >> "${CALLS:?}"\n'


@pytest.fixture
def run(tmp_path):
    """run(script, *args) -> (exit code, output, calls of the stand-ins)."""
    tools, scripts = tmp_path / 'bin', tmp_path / 'repo' / 'scripts'
    tools.mkdir()
    (scripts / 'lib').mkdir(parents=True)

    def stand_in(path, text=RECORD):
        path.write_text(text)
        path.chmod(0o755)

    for name in TEXT_TOOLS:
        (tools / name).symlink_to(shutil.which(name))
    for name in STAND_INS:
        stand_in(tools / name)
    for name in CALLED_SCRIPTS:
        stand_in(scripts / name)
    for name in os.listdir(os.path.join(SCRIPTS, 'lib')):
        if name.endswith('.sh') and name != 'dc.sh':
            shutil.copy(os.path.join(SCRIPTS, 'lib', name), scripts / 'lib' / name)
    (scripts / 'lib' / 'dc.sh').write_text(
        f'PROJECT_DIR={tmp_path}/repo\n'
        'dcomp() { printf \'%s\\n\' "dcomp $*" >> "${CALLS:?}"; }\n'
        'xdcomp() { printf \'%s\\n\' "xdcomp $*" >> "${CALLS:?}"; exit 0; }\n')
    calls = tmp_path / 'calls'

    def start(script, *args):
        calls.write_text('')
        (scripts / script).unlink()
        shutil.copy(os.path.join(SCRIPTS, script), scripts / script)
        done = subprocess.run([str(tools / 'bash'), str(scripts / script), *args], cwd=tmp_path, text=True,
                              stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                              env={'PATH': str(tools), 'HOME': str(tmp_path), 'CALLS': str(calls)}, timeout=60)
        return done.returncode, done.stdout, calls.read_text()

    return start


def assert_refused(result):
    code, output, calls = result
    assert calls == '', 'something was called'
    assert code == 2, output
    assert 'odometry source' in output
    for flag in FLAGS:
        assert flag in output


# --t265 starts the camera, it does not choose it as the source; an --odom-topic is the VO bridge's.
@pytest.mark.parametrize('args', [['--rtabmap'], ['--localization'], ['--rtabmap', '--t265', '--nav2'],
                                  ['--rtabmap', '--build'], ['--rtabmap', '--odom-topic=/x']])
def test_start_ros2_nodes_refuses_rover_mapping_without_a_source(run, args):
    assert_refused(run('start_ros2_nodes.sh', '--hw', *args))


@pytest.mark.parametrize('flag', FLAGS)
def test_start_ros2_nodes_starts_rover_mapping_with_a_source(run, flag):
    code, output, calls = run('start_ros2_nodes.sh', '--hw', '--rtabmap', flag)
    assert code == 0, output
    assert 'use_gazebo:=false' in calls and 'rtabmap:=true' in calls
    assert calls.count('_odom:=true') == 1


@pytest.mark.parametrize('args', [['--rtabmap'], ['--hw']])
def test_start_ros2_nodes_still_starts_the_simulator_and_cameras_alone(run, args):
    code, output, calls = run('start_ros2_nodes.sh', *args)
    assert code == 0, output
    assert 'ros2 launch robot_bringup' in calls


@pytest.mark.parametrize('args', [[], ['--localization'], ['--t265', '--nav2']])
def test_start_jetson_session_refuses_mapping_without_a_source(run, args):
    assert_refused(run('start_jetson_session.sh', '--no-activate', '--no-attach', *args))


@pytest.mark.parametrize('args', [[flag] for flag in FLAGS] + [['--no-slam']])
def test_start_jetson_session_goes_on_with_a_source_or_without_mapping(run, args):
    code, output, calls = run('start_jetson_session.sh', '--no-activate', '--no-attach', *args)
    assert code == 0, output
    assert calls.startswith('stop_all.sh ')
    assert f'start_ros2_nodes.sh --hw --no-rviz {"" if args == ["--no-slam"] else "--depth-camera=d435i --rtabmap "}' in calls


def test_record_bag_sim_records_the_simulators_own_odometry(run):
    code, output, _ = run('record_bag.sh', '--sim', '--dry-run')
    assert code == 0, output
    topics = [line.strip() for line in output.splitlines() if line.startswith('    /')]
    assert '/t265/odom_base' in topics
    assert '/vo_odom' not in output
    # What it waits for before it records: in the command it gives the container (a stand-in here).
    code, output, calls = run('record_bag.sh', '--sim')
    assert code == 0, output
    waits = [line for line in calls.splitlines() if 'for topic in' in line]
    assert len(waits) == 2
    for line in waits:
        assert '/t265/odom_base' in line and '/vo_odom' not in line
