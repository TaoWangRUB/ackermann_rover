"""start_sim_session.sh --monitor-speed-only auto|true|false (openspec change
fix-collision-monitor-steering, task 4.2): the option, the refusal before anything starts, the
launch line and session.env, both unchanged without the option. Blocks of the script run with
nothing started, as in test_course_start_options."""

import pytest

from driving_scenarios import cli
from test_drive_mode import START, bash, between, text

# The Nav2 end of the launch line of a plain session at commit 159f5a2, before the option existed.
OLD_TAIL = ' lane_controller:=frenet drive_mode:={mode} nav2_speed_params:=f'


def session(*args):
    """The options block, the lines of the launch command round the drive mode and session.env for
    these arguments; the blocks are the script's own text."""
    t = text(START)
    options = between(t, 'COURSE="hall"\n', 'NAME="sim_session_${DOMAIN}"', include_last=False)
    launch = between(t, 'SIM_CMD+=" lane_controller:=${LANE_CONTROLLER}', 'SIM_CMD+=" nav2_speed_params:=${NAV2_SPEED_FILE}"\n')
    env = between(t, 'SESSION_ENV_TEXT="$(', '\n)"\n')
    return bash('set -eo pipefail\nset -- ' + ' '.join(args) + '\n' + options
                + 'SIM_CMD="" NAV2_SPEED_FILE=f NAME=s T0=$(date +%s)\n' + launch + env
                + 'printf "%s\\n" "${SIM_CMD}" "${SESSION_ENV_TEXT}"\n')


def launch_line_and_env(tmp_path, *args):
    r = session(*args)
    assert r.returncode == 0, r.stderr
    line, env = r.stdout.split('\n', 1)
    p = tmp_path / 'session.env'
    p.write_text(env)
    return line, cli.read_session_env(str(p))


@pytest.mark.parametrize('mode', ['speed_rate', 'manual'])
@pytest.mark.parametrize('option', [(), ('--monitor-speed-only', 'auto'), ('--monitor-speed-only=auto',)],
                         ids=['none', 'auto', '=auto'])
def test_without_the_option_as_before(tmp_path, mode, option):
    line, env = launch_line_and_env(tmp_path, '--drive-mode', mode, *option)
    assert line == OLD_TAIL.format(mode=mode)
    assert 'MONITOR_SPEED_ONLY' not in env          # the keys a session always had
    assert env['DRIVE_MODE'] == mode


@pytest.mark.parametrize('args, value, mode', [
    (('--drive-mode', 'manual', '--monitor-speed-only', 'false'), 'false', 'manual'),
    (('--monitor-speed-only=false', '--drive-mode=manual'), 'false', 'manual'),
    (('--monitor-speed-only', 'true', '--drive-mode', 'manual'), 'true', 'manual'),
    (('--monitor-speed-only', 'false'), 'false', 'speed_rate'),       # what auto gives there
], ids=lambda a: ' '.join(a) if isinstance(a, tuple) else None)
def test_the_value_reaches_the_launch_line_and_session_env(tmp_path, args, value, mode):
    line, env = launch_line_and_env(tmp_path, *args)
    assert line == OLD_TAIL.format(mode=mode).replace(
        ' nav2_speed_params', f' monitor_speed_only:={value} nav2_speed_params')
    assert env['MONITOR_SPEED_ONLY'] == value and env['DRIVE_MODE'] == mode


@pytest.mark.parametrize('args, says', [
    (('--monitor-speed-only', 'true'), 'needs --drive-mode manual'),      # the default is speed_rate
    (('--drive-mode', 'speed_rate', '--monitor-speed-only=true'), 'needs --drive-mode manual'),
    (('--monitor-speed-only', 'yes', '--drive-mode', 'manual'), 'must be auto, true or false'),
    (('--monitor-speed-only=', '--drive-mode', 'manual'), 'must be auto, true or false'),
    (('--monitor-speed-only',), '--monitor-speed-only needs a value'),
], ids=lambda a: ' '.join(a) if isinstance(a, tuple) else None)
def test_refused_before_anything_starts(args, says):
    r = session(*args)
    assert r.returncode == 2 and says in r.stderr, r.stderr
    assert r.stdout == ''


def test_help_names_the_option():
    r = bash(f"sed -n '2,/^set /{{ /^#/s/^# \\?//p }}' '{START}'")      # what --help prints
    assert '--monitor-speed-only auto|true|false' in r.stdout
