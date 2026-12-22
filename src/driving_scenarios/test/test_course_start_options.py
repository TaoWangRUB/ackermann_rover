"""start_sim_session.sh's course start options (openspec change make-marker-free-start-default):
markers off unless asked for or --race-speed, marker options without markers refused, the launch
arguments, the report of the position and what session.env says. Blocks of the script run with
nothing started, as in test_lane_borrow."""

import subprocess

import pytest

from driving_scenarios import cli
from test_lane_borrow import between, start_text


def bash(script):
    return subprocess.run(['bash', '-c', 'set -euo pipefail\n' + script], capture_output=True, text=True)


def session(args, sim_start='start', course_markers_in_file=18):
    """Options, launch arguments and COURSE_START/COURSE_MARKERS of session.env for these arguments."""
    t = start_text()
    options = between(t, 'COURSE="hall"\n', 'NAME="sim_session_${DOMAIN}"', include_last=False)
    course = between(t, 'COURSE_ARGS=""\n', 'GZ_WORLD_FILE=', include_last=False)
    refuse = between(t, '# Markers asked for on a course that has none', '\nfi\n')
    effective = between(t, 'EFFECTIVE_COURSE_START=""\n', 'SESSION_ENV_TEXT="$(', include_last=False)
    return bash('PROJECT_DIR=/nowhere WORLD=warehouse\nset -- ' + ' '.join(args) + '\n' + options + course
                + f'COURSE_SIM_START={sim_start} COURSE_MARKER_COUNT={course_markers_in_file}\n' + refuse + effective
                + 'printf "%s\\n" "${COURSE_ARGS}" "${COURSE_MARKERS}" "${EFFECTIVE_COURSE_START}"\n')


@pytest.mark.parametrize('args, launch, env_markers, env_start', [
    ((), 'course_markers:=false', 'off', 'place:start'),
    (('--start', 'goal_bays'), 'course_markers:=false', 'off', 'place:goal_bays'),
    (('--start', 'none'), 'course_markers:=false', 'off', ''),
    (('--course-markers', 'off'), 'course_markers:=false', 'off', 'place:start'),
    (('--course-markers', 'on'), 'course_markers:=true', 'on', 'markers'),
    (('--course-markers=on', '--course-start', 'markers'), 'course_markers:=true', 'on', 'markers'),
    (('--course-start', 'auto'), 'course_markers:=false', 'off', 'auto'),
    (('--course-start', 'place:goal_cross', '--course-markers', 'on'), 'course_markers:=true', 'on',
     'place:goal_cross'),
    # The race profile corrects the position along the lane with marker pairs.
    (('--course', 'race_original', '--race-speed', '5'), 'course_markers:=true', 'on', 'markers'),
    (('--race-speed', '5', '--course-markers', 'off'), 'course_markers:=false', 'off', 'place:start'),
    (('--course-markers', 'off', '--race-speed=5'), 'course_markers:=false', 'off', 'place:start'),
], ids=lambda a: ' '.join(a) if isinstance(a, tuple) else None)
def test_markers_and_start(args, launch, env_markers, env_start):
    r = session(args)
    assert r.returncode == 0, r.stderr
    course_args, markers, start = r.stdout.splitlines()[-3:]
    assert [a for a in course_args.split() if a.startswith('course_markers:=')] == [launch]
    # Without --course-start nothing is passed: the rule is the launch file's.
    assert ('course_start:=' in course_args) == any(a.startswith('--course-start') for a in args)
    assert (markers, start) == (env_markers, env_start)


def test_a_course_without_a_start_place():
    r = session((), sim_start='')
    assert r.returncode == 0 and r.stdout.splitlines()[-1] == ''


@pytest.mark.parametrize('off', [(), ('--course-markers', 'off')], ids=['default', 'off'])
@pytest.mark.parametrize('option', [('--course-start', 'markers'), ('--markers-first-only',),
                                    ('--marker-survey-error', '0.03,7')], ids=lambda o: o[0])
def test_marker_options_need_markers(option, off):
    r = session(option + off)
    assert r.returncode == 2
    assert option[0] in r.stderr and '--course-markers' in r.stderr
    assert session(option + ('--course-markers', 'on')).returncode == 0


def test_markers_on_a_course_without_markers():
    r = session(('--course-markers', 'on'), course_markers_in_file=0)
    assert r.returncode == 2 and '--course-markers' in r.stderr and 'hall' in r.stderr
    assert session((), course_markers_in_file=0).returncode == 0


def test_the_course_check_counts_the_markers():
    check = between(start_text(), 'COURSE_NAME=""\n', 'done <<< "${check}"\n')
    assert "print('COURSE_MARKER_COUNT=%d' % len(course.markers))" in check
    assert '|COURSE_MARKER_COUNT)' in check


@pytest.mark.parametrize('markers, start, status, tf, says', [
    ('off', '', 'position=confirmed;source=place', True, 'confirmed by the lane lines (start: place)'),
    ('off', '', 'position=unconfirmed;source=place', True, 'from the start (place), not yet confirmed'),
    ('off', '', 'position=unknown;source=', False, 'course position unknown (start: none)'),
    ('off', '', None, True, 'no course position status'),
    ('on', 'place:start', 'position=confirmed;source=markers', True, 'confirmed by a marker fit'),
    ('on', '', None, True, 'two markers seen'),
    ('on', '', None, False, 'it comes once two markers are seen'),
])
def test_report_of_the_position(markers, start, status, tf, says):
    block = between(start_text(), "    COURSE_POS=\"\"\n", "\nfi\n# The rover's own arming verdict", include_last=False)
    wait = ('ros_wait() { case "$2" in tf:*) return ' + ('0' if tf else '1') + ' ;; esac\n'
            + (f"ROS_WAIT_MATCH=('{status}'); return 0; }}\n" if status else 'return 1; }\n'))
    r = bash('log() { echo "$*"; }\nROS_WAIT_MATCH=()\n' + wait
             + f'COURSE_MARKERS={markers} COURSE_START={start}\n' + block + '\n')
    assert r.returncode == 0, r.stderr
    assert says in r.stdout
    if markers == 'off':
        assert 'marker' not in r.stdout


def test_session_env_holds_the_resolved_values(tmp_path):
    block = between(start_text(), 'SESSION_ENV_TEXT="$(', '\n)"\n')
    r = subprocess.run(['bash', '-c', 'NAME=s T0=$(date +%s) COURSE_MARKERS=off EFFECTIVE_COURSE_START=place:start\n'
                        + block + '\nprintf "%s\\n" "${SESSION_ENV_TEXT}"\n'], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    p = tmp_path / 'session.env'
    p.write_text(r.stdout)
    env = cli.read_session_env(str(p))
    assert env['COURSE_MARKERS'] == 'off' and env['COURSE_START'] == 'place:start'
