"""scripts/global_start/run.py without a simulator, a container or a kept database: which programs a run starts
with which options, what it refuses, and what its verdict lines and exit code say."""

import json
import os
import subprocess
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.realpath(os.path.join(HERE, '..', '..', '..'))
sys.path.insert(0, os.path.join(REPO, 'scripts', 'global_start'))
import run as gs_run  # noqa: E402

GOOD = {'scenario': 'mapping_drive', 'verdict': 'PASS', 'drive_mode_name': 'Rover Speed Rate', 'session': {'SPEED_PROFILE': 'rover'},
        'story': {'real_time_factor': 0.45, 'report': {'position_states': {'confirmed': 100}}},
        'acts': [{'act': 'a', 'goal': {'status': 'succeeded'}}, {'act': 'b', 'goal': {'status': 'succeeded'}}]}
ALIGNMENT = {'course_from_map': {'x': -2.3, 'y': -2.2, 'yaw_deg': 0.0}}
PREFLIGHT = 'PASS  simulator_free: none\nPASS  build_idle: none\n'


class World:
    """Stands in for the scripts, the container and the drive; keeps what was asked of them."""

    def __init__(self, tmp_path, monkeypatch):
        self.calls, self.probes, self.result = [], [], json.loads(json.dumps(GOOD))
        self.preflight, self.start, self.doctor = PREFLIGHT, (0, 'ready'), 'PASS  session: x\n'
        self.probe_out, self.param = 'VERDICT false places: PASS: 0 in 60\n', {}
        self.kept, self.state = tmp_path / 'kept', tmp_path / 'state'
        self.kept.mkdir()
        self.state.mkdir()
        for name, value in (('KEPT', str(self.kept)), ('RESULTS', str(tmp_path / 'results')), ('STATE', str(self.state)),
                            ('ROOT', str(tmp_path))):
            monkeypatch.setattr(gs_run, name, value)
        # Looked up at the call, so that a test can replace them on this object.
        monkeypatch.setattr(gs_run.Run, 'script', lambda run, *a, **k: self.script(*a, **k))
        monkeypatch.setattr(gs_run.Run, 'tee', lambda run, *a, **k: self.tee(run, *a, **k))
        monkeypatch.setattr(gs_run, 'drive', lambda *a: self.drive(*a))
        monkeypatch.setattr(gs_run, 'exec_argv', lambda argv, env=None: ['CT', *argv])
        monkeypatch.setattr(gs_run, 'pids_with', lambda marker: [])

    def script(self, name, *args, log):
        self.calls.append((name, *args))
        if name == 'start_sim_session.sh' and self.start[0] == 0:
            if '--rtabmap-db' in args and '--rtabmap-localization' not in args:
                (self.kept / (args[args.index('--rtabmap-db') + 1] + '.db')).write_bytes(b'a map')
            env = {**{k: '' for k in gs_run.OLD_KEYS}, **gs_run.NEW_KEYS}
            (self.state / 'session.env').write_text('# options\n' + ''.join(f"{k}={v or chr(39) * 2}\n" for k, v in env.items()))
            (self.state / 'sim.log').write_text('[rtabmap-13] [INFO] [1.0] [rtabmap]: rtabmap (1): Rate=1.00s, RTAB-Map=0.0300s, x\n')
        if name == 'sim_doctor.sh':
            return (0, self.preflight if '--preflight' in args else self.doctor)
        return self.start if name == 'start_sim_session.sh' else (0, '')

    def tee(self, run, argv, log, env=None):
        self.probes.append(argv)
        if 'param' in argv:
            return 0, self.param.get(argv[-1], '') + '\n'
        if 'carried-setup' in argv:
            return 0, json.dumps({'scenario': 's.yaml', 'session': ['--start', 'none'], 'last_prior': False, 'goal_act': 'goal'})
        if 'align' in argv:
            with open(run.path('alignment.json'), 'w') as f:
                json.dump(ALIGNMENT, f)
            return 0, 'VERDICT alignment: MEASURED: fine\n'
        return 0, self.probe_out

    def drive(self, run, label, scenario):
        self.calls.append(('drive', os.path.basename(scenario)))
        folder = run.path(label, 'result')
        os.makedirs(folder)
        return 0, self.result, folder

    def options(self):
        return [c[3:] for c in self.calls if c[0] == 'start_sim_session.sh']

    def keep(self, name, **side):
        (self.kept / f'{name}.db').write_bytes(b'a map')
        gs_run.write_side(name, alignment=ALIGNMENT, samples=str(self.kept / 'samples.csv'), **side)


@pytest.fixture
def world(tmp_path, monkeypatch):
    return World(tmp_path, monkeypatch)


def verdicts(out):
    return [line for line in out.splitlines() if line.startswith('VERDICT')]


@pytest.mark.parametrize('args, scenario, drift', [
    ([], 'mapping_drive.yaml', None), (['--one-way'], 'mapping_drive_one_way.yaml', None), (['--drift'], 'mapping_drive.yaml', '1.02,0.3')])
def test_a_mapping_drive(world, args, scenario, drift):
    assert gs_run.main(['map', 'hall1', *args]) == 0
    options = world.options()[0]
    assert options[:9] == ('--rover-speed', '--course-markers', 'off', '--marker-plates', 'off', '--start', 'start', '--course-start', 'place:start')
    assert options[options.index('--rtabmap-db') + 1] == 'hall1' and '--rtabmap-localization' not in options
    assert (options[options.index('--sim-odom-drift') + 1] if drift else '--sim-odom-drift' in options) == (drift or False)
    assert ('drive', scenario) in world.calls
    side = gs_run.load_kept('hall1')
    assert side['alignment'] == ALIGNMENT and side['drift'] == (drift or '') and len(side['sha256']) == 64
    names = [c[0] for c in world.calls]
    assert names.index('drive') < names.index('stop_sim_session.sh')      # the graph is exported after the session


@pytest.mark.parametrize('change, code', [
    (lambda r: r['story']['report'].update(position_states={'confirmed': 90, 'unconfirmed': 10}), 3),
    (lambda r: r['acts'][1]['goal'].update(status='aborted'), 3),
    (lambda r: r.update(verdict='ABORTED'), 3),
])
def test_a_drive_that_was_not_whole_makes_no_map(world, change, code):
    change(world.result)
    assert gs_run.main(['map', 'hall1']) == code
    assert not (world.kept / 'hall1.json').exists()
    with pytest.raises(gs_run.NotRun):
        gs_run.load_kept('hall1')


def test_a_missed_limit_is_a_fail_and_the_map_is_measured(world):
    world.result['verdict'] = 'FAIL'
    assert gs_run.main(['map', 'hall1']) == 1
    assert (world.kept / 'hall1.json').exists()


def test_a_name_is_used_once(world, capsys):
    world.keep('hall1')
    assert gs_run.main(['map', 'hall1']) == 3
    assert not world.options() and 'needs a new name' in capsys.readouterr().out


def test_nothing_starts_beside_another_simulator_and_nothing_is_stopped(world, capsys):
    world.preflight = 'FAIL  simulator_free: px4 runs\nPASS  build_idle: none\n'
    assert gs_run.main(['map', 'hall1']) == 3
    assert [c[0] for c in world.calls] == ['sim_doctor.sh']
    assert 'simulator_free is not PASS' in capsys.readouterr().out


def test_a_refused_start_stops_nothing(world):
    """start_sim_session.sh refuses with ERROR when a session came up since the preflight."""
    world.start = (1, 'ERROR: tmux session sim_session_78 exists\n')
    assert gs_run.main(['map', 'hall1']) == 3
    assert 'stop_sim_session.sh' not in [c[0] for c in world.calls]


def test_a_failed_start_is_stopped(world):
    world.start = (1, '[10:00:00] FAILED: no IMU data\n')
    assert gs_run.main(['map', 'hall1']) == 3
    assert 'stop_sim_session.sh' in [c[0] for c in world.calls]


def test_a_fail_of_the_doctor_is_no_measurement(world):
    world.doctor = 'FAIL  real_time_factor: 0.2\n'
    assert gs_run.main(['map', 'hall1']) == 3
    assert ('drive', 'mapping_drive.yaml') not in world.calls


def test_a_changed_database_is_refused(world, capsys):
    world.keep('hall1')
    (world.kept / 'hall1.db').write_bytes(b'another map')
    assert gs_run.main(['cold', 'hall1']) == 3
    assert not world.probes and 'SHA-256 differs' in capsys.readouterr().out


@pytest.mark.parametrize('out, code', [
    ('VERDICT false places: PASS: 0 in 60\n', 0), ('VERDICT false places: FAIL: 1 in 60\n', 1),
    ('VERDICT false places: INCONCLUSIVE: 55 valid\n', 3), ('Traceback\n', 3)])
def test_the_probe_s_verdict_is_the_run_s(world, capsys, out, code):
    world.keep('hall1')
    world.probe_out = out
    assert gs_run.main(['cold', 'hall1']) == code
    assert len(verdicts(capsys.readouterr().out)) == 1


@pytest.mark.parametrize('line, status', [
    ('map: NOT RUN: sim_doctor: FAIL  real_time_factor', 'NOT RUN'), ('NOT RUN: no simulator', 'NOT RUN'),
    ('false places: FAIL: 1 in 60', 'FAIL'), ('something else', 'NOT RUN')])
def test_the_status_of_a_verdict_line(line, status):
    assert gs_run.status_of(line) == status


@pytest.mark.parametrize('args, want, without', [
    ([], ['--set', 'cold', '--wanted', '60'], '--sim-odom-drift'), (['--set', 'half_map'], ['--set', 'half_map'], '--wanted'),
    (['--poses', 'top_forward', '--trials', '1'], ['--poses', 'top_forward', '--trials', '1'], '--wanted')])
def test_the_cold_starts(world, args, want, without):
    world.keep('hall1')
    gs_run.main(['cold', 'hall1', *args])
    argv = world.probes[-1]
    i = argv.index(want[0])
    assert argv[i:i + len(want)] == want and without not in argv


def test_a_map_made_with_drift_is_probed_with_drift(world):
    world.keep('drift1', drift='1.02,0.3')
    gs_run.main(['cold', 'drift1'])
    argv = world.probes[-1]
    assert argv[argv.index('--sim-odom-drift') + 1] == '1.02,0.3'


def test_moving_takes_the_poses_not_found(world, tmp_path, monkeypatch):
    world.keep('hall1')
    d = tmp_path / 'cold_run'
    d.mkdir()
    (d / 'result.json').write_text(json.dumps({'poses': {'a': {'found': 5, 'trials': 5}, 'b': {'found': 3, 'trials': 5},
                                                         'c': {'found': 0, 'trials': 5}}}))
    gs_run.main(['moving', 'hall1', '--from', str(d)])
    argv = world.probes[-1]
    assert argv[argv.index('--poses') + 1] == 'b,c'
    (d / 'result.json').write_text(json.dumps({'poses': {'a': {'found': 5, 'trials': 5}}}))
    world.probes.clear()
    monkeypatch.setattr(gs_run, 'RESULTS', str(tmp_path / 'results2'))
    assert gs_run.main(['moving', 'hall1', '--from', str(d)]) == 0 and not world.probes


def test_the_load_reading(world, monkeypatch, capsys):
    world.keep('hall1')

    class Beside:
        def wait(self):
            return 0

    def start_second(run, label, name):
        with open(run.path(label, 'second.log'), 'w') as f:
            f.write('[INFO] [1.0] [gs_second.rtabmap]: rtabmap (9): Rate=1.00s, RTAB-Map=0.0500s, x\n')
        return Beside()

    class Sampler:
        """10 s with half a core and 300 MB per RTAB-Map."""

        def start(self):
            pass

        def stop(self):
            who = ['session', 'second'] if len(world.options()) == 3 else ['session']
            return [{'t': t, 'procs': {w: {'cpu_s': 0.5 * t, 'rss_mb': 300.0} for w in who}} for t in range(11)]

    monkeypatch.setattr(gs_run, 'start_second', start_second)
    monkeypatch.setattr(gs_run, 'LoadSampler', Sampler)
    copy = f'hall1_load_{gs_run.RUN_ID}'
    world.param = {'Mem/IncrementalMemory': 'False', 'database_path': f'/workspace/.rtabmap/kept/{copy}.db'}
    before = gs_run.sha256(world.kept / 'hall1.db')
    assert gs_run.main(['load', 'hall1']) == 0
    out = capsys.readouterr().out
    assert '| both | localizing beside it | 50, 50 | 300 | 50 | 0.45 | PASS |' in out
    assert '| mapping | mapping | 50, 50 | 300 | 30 | 0.45 | PASS |' in out
    mapping, localizing, both = world.options()
    assert '--rtabmap-db' not in mapping + both
    assert localizing[localizing.index('--rtabmap-db') + 1] == copy and '--rtabmap-localization' in localizing
    # The kept map itself is not localized in, and the copy is gone.
    assert gs_run.sha256(world.kept / 'hall1.db') == before and sorted(p.name for p in world.kept.iterdir()) == ['hall1.db', 'hall1.json']


@pytest.mark.parametrize('change, code', [({}, 0), ({'RTABMAP_LOCALIZATION': 'true'}, 1), ({'SOMETHING_ELSE': '1'}, 1)])
def test_the_session_check(world, change, code):
    world.param = {'Mem/IncrementalMemory': 'True', 'database_path': gs_run.NEW_KEYS['RTABMAP_DB']}
    script = world.script

    def with_change(name, *args, log):
        r = script(name, *args, log=log)
        if name == 'start_sim_session.sh':
            with open(world.state / 'session.env', 'a') as f:
                f.writelines(f'{k}={v}\n' for k, v in change.items())
        return r
    world.script = with_change
    assert gs_run.main(['session-check']) == code
    assert world.options() == [()]           # no option but the domain


def test_the_keys_of_session_env_are_the_start_script_s():
    """OLD_KEYS and NEW_KEYS together are what the script writes, so the session check compares with the truth."""
    with open(os.path.join(REPO, 'scripts', 'start_sim_session.sh'), encoding='utf-8') as f:
        text = f.read().split('SESSION_ENV_TEXT="$(', 1)[1].split('done', 1)[0]
    keys = [line.strip().strip('"').split('=')[0] for line in text.splitlines() if line.strip().startswith('"') and '=' in line]
    assert sorted(keys) == sorted([*gs_run.OLD_KEYS, *gs_run.NEW_KEYS])


def test_carried_runs(world, capsys):
    log = ('[1.0] [course_localizer]: prior from place start: x\n'
           '[3.5] [course_localizer]: course position confirmed: lines\n')
    script = world.script

    def with_log(name, *args, **kw):
        r = script(name, *args, **kw)
        if name == 'start_sim_session.sh':
            (world.state / 'sim.log').write_text(log)
        return r
    world.script = with_log
    # Confirmed, but no samples of the goal: that run measured nothing.
    assert gs_run.main(['carried', 'start_one_a', '--runs', '2']) == 3
    out = capsys.readouterr().out
    assert '0 of 2 runs' in out and out.count('confirmed 2.5 s (wall)') >= 2 and len(world.options()) == 2


def test_the_worktree_is_refused():
    if not os.path.isfile(os.path.join(REPO, '.git')):
        pytest.skip('not a worktree')
    r = subprocess.run([sys.executable, os.path.join(REPO, 'scripts', 'global_start', 'run.py'), 'before', 'x'], capture_output=True, text=True)
    assert r.returncode == 3 and 'worktree' in r.stdout
