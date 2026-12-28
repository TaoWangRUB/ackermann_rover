"""start_sim_session.sh's options for a kept RTAB-Map database, localization in it and a hall
without marker plates (openspec change add-global-course-start, task 1.3). Blocks of the script run
with nothing started, as in test_course_start_options; the container is a stub that runs its
command here, on a folder of the test."""

import subprocess

import pytest

from driving_scenarios import cli
from test_course_start_options import session
from test_lane_borrow import between, start_text

# What the script gave RTAB-Map before the options existed (commit 6c0b227): a session without them
# has to end up with exactly this.
OLD_LAUNCH = 'depth_camera:=d435i rtabmap:=true localization:=false delete_db_on_start:=false'
OLD_YAML = ('/**:\n  ros__parameters:\n    database_path: "/tmp/sim_session_78/rtabmap.db"\n\n')


def database(tmp_path, args, existing=()):
    """The script's option block, database block, parameter file and launch line for these arguments.
    existing: names of kept databases that are there already."""
    kept = tmp_path / 'kept'
    ct = tmp_path / 'ct'
    for name in existing:
        kept.mkdir(exist_ok=True)
        (kept / f'{name}.db').write_text('a map')
    t = start_text()
    options = between(t, 'COURSE="hall"\n', 'NAME="sim_session_${DOMAIN}"', include_last=False)
    block = between(t, 'RTABMAP_DB="${CT_DIR}/rtabmap.db"\n', '\nfi\n# A build that predates')
    block = block[:block.rindex('# A build that predates')]
    prepare = between(t, 'RTABMAP_RATE_LINE=""\n', '    || fail "could not prepare')
    prepare = prepare[:prepare.rindex('\\\n')] + '\n'
    launch = between(t, 'SIM_CMD+=" depth_camera:=d435i', '\n')
    script = ('set -euo pipefail\nset -- ' + ' '.join(args) + '\n' + options
              + 'CT_DIR=/tmp/sim_session_78 SIM_CMD=""\n'
              # The container stub: the kept folder and the session's folder are the test's.
              + f'in_ct() {{ local c="${{1//\\/workspace\\/.rtabmap\\/kept/{kept}}}"; '
              + f'c="${{c//\\\'\\/tmp\\/sim_session_78/\\\'{ct}}}"; bash -c "$c"; }}\n'
              + block + prepare + launch
              + 'printf "%s\\n" "${RTABMAP_DB}" "${RTABMAP_DB_LABEL}" "${SIM_CMD}"\n')
    r = subprocess.run(['bash', '-c', script], capture_output=True, text=True)
    yaml = (ct / 'rtabmap_db.yaml').read_text() if (ct / 'rtabmap_db.yaml').exists() else None
    return r, yaml, kept


def test_without_the_options_as_before(tmp_path):
    r, yaml, kept = database(tmp_path, ())
    assert r.returncode == 0, r.stderr
    db, label, launch = r.stdout.splitlines()
    assert db == '/tmp/sim_session_78/rtabmap.db'
    assert label == 'container:/tmp/sim_session_78/rtabmap.db (new each start)'
    assert launch.strip() == OLD_LAUNCH
    assert yaml == OLD_YAML
    assert not kept.exists()


def test_a_new_kept_database_is_mapped_into(tmp_path):
    r, yaml, kept = database(tmp_path, ('--rtabmap-db', 'hall_a'))
    assert r.returncode == 0, r.stderr
    db, label, launch = r.stdout.splitlines()
    assert db == '/workspace/.rtabmap/kept/hall_a.db'
    assert launch.strip() == OLD_LAUNCH          # mapping, and never a wipe
    assert f'database_path: "{kept}/hall_a.db"' in yaml or 'database_path: "/workspace/.rtabmap/kept/hall_a.db"' in yaml
    assert 'kept' in label


def test_mapping_over_a_kept_database_is_refused(tmp_path):
    r, yaml, kept = database(tmp_path, ('--rtabmap-db=hall_a',), existing=['hall_a'])
    assert r.returncode == 2
    assert 'never wiped' in r.stderr and '--rtabmap-localization' in r.stderr
    assert yaml is None                                   # before anything is prepared
    assert (kept / 'hall_a.db').read_text() == 'a map'


def test_localization_in_a_kept_database(tmp_path):
    r, yaml, kept = database(tmp_path, ('--rtabmap-db', 'hall_a', '--rtabmap-localization'), existing=['hall_a'])
    assert r.returncode == 0, r.stderr
    assert r.stdout.splitlines()[2].strip() == OLD_LAUNCH.replace('localization:=false', 'localization:=true')
    assert 'hall_a.db"' in yaml
    assert (kept / 'hall_a.db').read_text() == 'a map'    # preparing a session does not touch it


def test_localization_needs_a_database_that_exists(tmp_path):
    r, yaml, _ = database(tmp_path, ('--rtabmap-db', 'hall_b', '--rtabmap-localization'), existing=['hall_a'])
    assert r.returncode == 2 and 'no kept database' in r.stderr and yaml is None


@pytest.mark.parametrize('args, says', [
    (('--rtabmap-localization',), '--rtabmap-db'),
    # Names, not paths: a kept database cannot be the rover's rover.db or a file elsewhere.
    (('--rtabmap-db', '/workspace/.rtabmap/rover.db'), 'is a name'),
    (('--rtabmap-db', '../rover'), 'is a name'),
    (('--rtabmap-db', 'a.db'), 'is a name'),
    (('--rtabmap-db=',), 'needs a value'),
    (('--marker-plates', 'maybe'), 'on or off'),
    (('--marker-plates', 'off', '--course-markers', 'on'), '--course-markers'),
    (('--marker-plates', 'off', '--course', 'none'), 'needs a course'),
    (('--spawn', '1,2,3'), '--start none'),
    (('--spawn', '1,2,3', '--start', 'goal_bays'), '--start none'),
], ids=lambda a: ' '.join(a) if isinstance(a, tuple) else None)
def test_refused(args, says):
    r = session(args)
    assert r.returncode == 2, r.stdout
    assert says in r.stderr


def test_marker_plates_argument():
    assert 'course_marker_plates' not in session(()).stdout
    assert 'course_marker_plates' not in session(('--marker-plates', 'on')).stdout
    off = session(('--marker-plates=off',))
    assert off.returncode == 0, off.stderr
    assert 'course_marker_plates:=false' in off.stdout


def test_spawn_on_a_course_without_a_start_place():
    r = session(('--spawn', '1,2,3', '--start', 'none', '--course-start', 'place:start'))
    assert r.returncode == 0, r.stderr
    assert 'start:=none' in r.stdout and 'course_start:=place:start' in r.stdout


def test_session_env_has_the_new_keys_only_added(tmp_path):
    block = between(start_text(), 'SESSION_ENV_TEXT="$(', '\n)"\n')
    r = subprocess.run(['bash', '-c', 'NAME=s T0=$(date +%s) MARKER_PLATES=on RTABMAP_DB=/a/b.db RTABMAP_LOCALIZATION=false\n'
                        + block + '\nprintf "%s\\n" "${SESSION_ENV_TEXT}"\n'], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    p = tmp_path / 'session.env'
    p.write_text(r.stdout)
    env = cli.read_session_env(str(p))
    assert env['MARKER_PLATES'] == 'on' and env['RTABMAP_DB'] == '/a/b.db' and env['RTABMAP_LOCALIZATION'] == 'false'
