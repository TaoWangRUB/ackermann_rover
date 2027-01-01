"""start_sim_session.sh's options for a kept RTAB-Map database, localization in it and a hall
without marker plates (openspec change add-global-course-start, task 1.3). Blocks of the script run
with nothing started, as in test_course_start_options; the container is a stub that runs its
command here, on a folder of the test."""

import importlib.util
import os
import subprocess

import pytest

from conftest import REPO
from driving_scenarios import cli
from test_course_start_options import session
from test_lane_borrow import between, start_text

# What the script gave RTAB-Map before the options existed (commit 6c0b227): a session without them
# has to end up with exactly this.
OLD_LAUNCH = 'depth_camera:=d435i rtabmap:=true localization:=false delete_db_on_start:=false'
OLD_YAML = ('/**:\n  ros__parameters:\n    database_path: "/tmp/sim_session_78/rtabmap.db"\n\n')


def database(tmp_path, args, existing=()):
    """The script's option block, database block, parameter file and launch line for these arguments;
    the start banner's lines on the database go to tmp_path/banner.txt.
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
    banner = between(t, 'echo "  RTAB-Map DB:', 'echo "  tmux session:', include_last=False)
    script = ('set -euo pipefail\nset -- ' + ' '.join(args) + '\n' + options
              + 'CT_DIR=/tmp/sim_session_78 SIM_CMD=""\n'
              # The container stub: the kept folder and the session's folder are the test's.
              + f'in_ct() {{ local c="${{1//\\/workspace\\/.rtabmap\\/kept/{kept}}}"; '
              + f'c="${{c//\\\'\\/tmp\\/sim_session_78/\\\'{ct}}}"; bash -c "$c"; }}\n'
              + block + f"{{\n{banner}}} > '{tmp_path}/banner.txt'\n" + prepare + launch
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


WRITES = 'RTAB-Map writes its last position and its statistics into this file'
NO_SIDE_FILE = 'no hall_a.json beside it'


@pytest.mark.parametrize('args', [(), ('--rtabmap-db', 'hall_a')], ids=['throwaway', 'new map'])
def test_the_banner_of_a_mapping_session_is_one_line(tmp_path, args):
    r, _, _ = database(tmp_path, args)
    assert r.returncode == 0, r.stderr
    label = r.stdout.splitlines()[1]
    assert (tmp_path / 'banner.txt').read_text() == f'  RTAB-Map DB:   {label}\n'


@pytest.mark.parametrize('side_file', [True, False], ids=['with side file', 'without side file'])
def test_the_banner_of_a_localizing_session(tmp_path, side_file):
    """It says that the kept file is written into, and names a database without its NAME.json (which
    scripts/global_start/run.py writes for a mapping drive it accepted); both are accepted."""
    if side_file:
        (tmp_path / 'kept').mkdir()
        (tmp_path / 'kept' / 'hall_a.json').write_text('{}')
    r, yaml, _ = database(tmp_path, ('--rtabmap-db', 'hall_a', '--rtabmap-localization'), existing=['hall_a'])
    assert r.returncode == 0 and yaml is not None, r.stderr
    named, *notes = (tmp_path / 'banner.txt').read_text().splitlines()
    assert named == '  RTAB-Map DB:   kept, localization in it: container:/workspace/.rtabmap/kept/hall_a.db'
    assert [n for n in notes if WRITES in n] == notes[:1] != []
    assert len(notes) == (1 if side_file else 2)
    assert (NO_SIDE_FILE in notes[-1] and 'failed mapping' in notes[-1]) is not side_file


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


def known_keys():
    """The keys of a session.env without --monitor-speed-only: OLD_KEYS and NEW_KEYS of
    scripts/global_start/run.py, which its session-check holds a real session against."""
    spec = importlib.util.spec_from_file_location(
        'global_start_run', os.path.join(REPO, 'scripts', 'global_start', 'run.py'))
    run = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(run)
    return [*run.OLD_KEYS, *run.NEW_KEYS]


def test_session_env_has_the_new_keys_only_added(tmp_path):
    block = between(start_text(), 'SESSION_ENV_TEXT="$(', '\n)"\n')
    # None of the three at its default: a constant in the script would show.
    r = subprocess.run(['bash', '-c', 'NAME=s T0=$(date +%s) MARKER_PLATES=off RTABMAP_DB=/a/b.db RTABMAP_LOCALIZATION=true\n'
                        + block + '\nprintf "%s\\n" "${SESSION_ENV_TEXT}"\n'], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    p = tmp_path / 'session.env'
    p.write_text(r.stdout)
    env = cli.read_session_env(str(p))
    assert env['MARKER_PLATES'] == 'off' and env['RTABMAP_DB'] == '/a/b.db' and env['RTABMAP_LOCALIZATION'] == 'true'
    keys = [line.partition('=')[0] for line in r.stdout.splitlines() if line and not line.startswith('#')]
    assert sorted(keys) == sorted(known_keys())
