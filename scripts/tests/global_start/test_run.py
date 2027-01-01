"""scripts/global_start/run.py without a simulator, a container or a kept database: which programs a run starts
with which options, what it refuses, and what its verdict lines and exit code say."""

import json
import os
import pty
import subprocess
import sys
import time

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.realpath(os.path.join(HERE, '..', '..', '..'))
sys.path.insert(0, os.path.join(REPO, 'scripts', 'global_start'))
import run as gs_run  # noqa: E402

GOOD = {'scenario': 'mapping_drive', 'verdict': 'PASS', 'drive_mode_name': 'Rover Speed Rate', 'session': {'SPEED_PROFILE': 'rover'},
        'story': {'real_time_factor': 0.45, 'report': {'position_states': {'confirmed': 100}}},
        'acts': [{'act': 'a', 'goal': {'status': 'succeeded'}}, {'act': 'b', 'goal': {'status': 'succeeded'}}]}
ALIGNMENT = {'course_from_map': {'x': -2.3, 'y': -2.2, 'yaw_deg': 0.0}}
# The last lines of a session's sim.log, as in log/scenario_checks/race_ladder/plan_record/sim_P6.log (a tmux pane: CR LF).
CLEAN_END = ('[INFO] [rtabmap-13]: sending signal \'SIGTERM\' to process[rtabmap-13]\r\n'
             '[rtabmap-13] rtabmap: Saving database/long-term memory... (located at {db})\r\n'
             '[rtabmap-13] rtabmap: Saving database/long-term memory...done! (located at {db}, 119 MB)\r\n'
             '[INFO] [rtabmap-13]: process has finished cleanly [pid 1489456]\r\n')
PREFLIGHT = 'PASS  simulator_free: none\nPASS  build_idle: none\n'


class World:
    """Stands in for the scripts, the container and the drive; keeps what was asked of them."""

    def __init__(self, tmp_path, monkeypatch):
        self.calls, self.probes, self.result = [], [], json.loads(json.dumps(GOOD))
        self.preflight, self.start, self.doctor = PREFLIGHT, (0, 'ready'), 'PASS  session: x\n'
        self.doctor_code = 0
        self.probe_out, self.param = 'VERDICT false places: PASS: 0 in 60\n', {}
        self.probe_code, self.align, self.setup = 0, (0, 'VERDICT alignment: MEASURED: fine\n'), None
        self.end, self.db = CLEAN_END, gs_run.NEW_KEYS['RTABMAP_DB']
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
        if name == 'start_sim_session.sh':
            self.db = (f'/workspace/kept/{args[args.index("--rtabmap-db") + 1]}.db' if '--rtabmap-db' in args
                       else gs_run.NEW_KEYS['RTABMAP_DB'])
        if name == 'stop_sim_session.sh' and (self.state / 'sim.log').exists():
            with open(self.state / 'sim.log', 'a', newline='') as f:
                f.write(self.end.format(db=self.db))
        if name == 'start_sim_session.sh' and self.start[0] == 0:
            if '--rtabmap-db' in args and '--rtabmap-localization' not in args:
                (self.kept / (args[args.index('--rtabmap-db') + 1] + '.db')).write_bytes(b'a map')
            env = {**{k: '' for k in gs_run.OLD_KEYS}, **gs_run.NEW_KEYS}
            (self.state / 'session.env').write_text('# options\n' + ''.join(f"{k}={v or chr(39) * 2}\n" for k, v in env.items()))
            (self.state / 'sim.log').write_text('[rtabmap-13] [INFO] [1.0] [rtabmap]: rtabmap (1): Rate=1.00s, RTAB-Map=0.0300s, x\n')
        if name == 'sim_doctor.sh':
            return (0, self.preflight) if '--preflight' in args else (self.doctor_code, self.doctor)
        return self.start if name == 'start_sim_session.sh' else (0, '')

    def tee(self, run, argv, log, env=None):
        self.probes.append(argv)
        if 'param' in argv:
            return 0, self.param.get(argv[-1], '') + '\n'
        if 'carried-setup' in argv:
            return self.setup or (0, json.dumps({'scenario': 's.yaml', 'session': ['--start', 'none'], 'last_prior': False, 'goal_act': 'goal'}))
        if 'align' in argv:
            if self.align[0] == 0:
                with open(run.path('alignment.json'), 'w') as f:
                    json.dump(ALIGNMENT, f)
            return self.align
        return self.probe_code, self.probe_out

    def drive(self, run, label, scenario):
        self.calls.append(('drive', os.path.basename(scenario)))
        folder = run.path(label, 'result')
        os.makedirs(folder)
        # The runner copies the session's options into its result.
        result = self.result and {**self.result, 'session': {'RTABMAP_DB': self.db, **self.result.get('session', {})}}
        return 0, result, folder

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


@pytest.mark.parametrize('out, stopped', [
    ('Simulator session sim_session_78\n  Course: hall\nError response from daemon\n', True),   # died after it had begun
    ('ERROR: UDP port 8888 is taken\n', False)])
def test_a_start_that_dies_without_saying_failed_is_stopped(world, out, stopped):
    world.start = (1, out)
    assert gs_run.main(['map', 'hall1']) == 3
    assert ('stop_sim_session.sh' in [c[0] for c in world.calls]) is stopped


def test_the_start_script_names_the_session_between_its_checks_and_its_first_process():
    """What session() reads a refusal from: no ERROR comes after that line, and nothing is started before it."""
    with open(os.path.join(REPO, 'scripts', 'start_sim_session.sh'), encoding='utf-8') as f:
        text = f.read()
    named = text.index('\necho "Simulator session ${NAME}"\n')
    assert text.rindex('echo "ERROR') < named < text.index('\ntmux new-session')


def test_logs_that_cannot_be_kept_do_not_keep_the_session_running(world, monkeypatch):
    def no_space(run, label):
        raise OSError('No space left on device')
    monkeypatch.setattr(gs_run, 'keep_logs', no_space)
    assert gs_run.main(['map', 'hall1']) == 3
    assert 'stop_sim_session.sh' in [c[0] for c in world.calls]


def test_a_fail_of_the_doctor_is_no_measurement(world):
    world.doctor = 'FAIL  real_time_factor: 0.2\n'
    assert gs_run.main(['map', 'hall1']) == 3
    assert ('drive', 'mapping_drive.yaml') not in world.calls


@pytest.mark.parametrize('said', ['', 'PASS  session: x\n'])
def test_a_doctor_that_died_is_no_measurement(world, capsys, said):
    """It ends at its first error (set -e): no FAIL line, and not every check was made."""
    world.doctor_code, world.doctor = 1, said
    assert gs_run.main(['map', 'hall1']) == 3
    assert ('drive', 'mapping_drive.yaml') not in world.calls and 'stop_sim_session.sh' in [c[0] for c in world.calls]
    assert 'map: NOT RUN: mapping: sim_doctor: ended with exit code 1' in capsys.readouterr().out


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


# -- the terminal is closed ---------------------------------------------------------------------------

# run.py with scripts of its own, in the middle of a measurement (the program in the container is a sleep).
IN_A_TERMINAL = '''
import sys
sys.path.insert(0, {lib!r})
import run as gs_run
for name in ('ROOT', 'KEPT', 'RESULTS', 'STATE'):
    setattr(gs_run, name, {tmp!r} + ('' if name == 'ROOT' else '/' + name.lower()))
gs_run.exec_argv = lambda argv, env=None: ['bash', '-c', 'touch {tmp}/measuring; exec sleep {measure_s}']
sys.exit(gs_run.main(['session-check']))
'''


def in_a_terminal(tmp_path, measure_s, ignore_hangup=False):
    """Starts it from a shell in a terminal of its own, and closes that terminal while it measures; the text of
    verdict.txt once it is there."""
    scripts = tmp_path / 'scripts'
    scripts.mkdir()
    (tmp_path / 'state').mkdir()
    (tmp_path / 'state' / 'session.env').write_text('')
    for name, body in (('sim_doctor.sh', f"printf '{PREFLIGHT}'"), ('start_sim_session.sh', 'echo "Simulator session sim_session_78"'),
                       ('stop_sim_session.sh', f'for i in 1 2 3; do echo "stopping $i"; sleep 0.2; done; touch {tmp_path}/stopped')):
        (scripts / name).write_text(f'#!/usr/bin/env bash\nset -e\n{body}\n')
        (scripts / name).chmod(0o755)
    (tmp_path / 'tool.py').write_text(IN_A_TERMINAL.format(lib=os.path.dirname(gs_run.__file__), tmp=str(tmp_path), measure_s=measure_s))
    tool = f'{sys.executable} {tmp_path}/tool.py'
    command = f"(trap '' HUP; exec {tool} > {tmp_path}/log 2>&1); true" if ignore_hangup else f'{tool}; true'      # as nohup does it
    shell, terminal = pty.fork()
    if shell == 0:
        os.execvp('bash', ['bash', '-c', command])
    wait_for(tmp_path / 'measuring')
    os.close(terminal)
    os.waitpid(shell, 0)
    wait_for(tmp_path / 'results', '*/verdict.txt')
    return next((tmp_path / 'results').glob('*/verdict.txt')).read_text()


def wait_for(path, pattern=None, wall_s=20.0):
    end = time.time() + wall_s
    while not (any(path.glob(pattern)) if pattern else path.exists()):
        assert time.time() < end, f'{path} {pattern or ""} did not come'
        time.sleep(0.05)


def test_a_closed_terminal_stops_the_session(tmp_path):
    """SIGHUP to the whole job, and every later print to the terminal is an error: the clean-up has to outlive both."""
    assert 'session-check: NOT RUN: interrupted' in in_a_terminal(tmp_path, 60)
    assert (tmp_path / 'stopped').exists()


def test_a_run_started_with_nohup_goes_on(tmp_path):
    said = in_a_terminal(tmp_path, 1, ignore_hangup=True)
    assert 'interrupted' not in said and (tmp_path / 'stopped').exists()


# -- a tool that did not do its work, and errors of run.py itself ------------------------------------

@pytest.mark.parametrize('align', [(1, 'Traceback (most recent call last):\n'), (1, ''), (0, ''), (1, 'VERDICT alignment: MEASURED: fine\nTraceback\n')])
def test_a_crashed_alignment_is_no_pass(world, capsys, align):
    world.align = align
    assert gs_run.main(['map', 'hall1']) == 3
    said = verdicts(capsys.readouterr().out)
    assert any('gs_tools.py align: NOT RUN: ended with exit code' in v for v in said)
    if align[0]:
        assert any('kept database: NOT RUN' in v and 'used up' in v for v in said) and not (world.kept / 'hall1.json').exists()


def test_a_crashed_alignment_of_a_cut_map_is_no_pass(world, capsys):
    world.keep('hall1')
    world.probe_out, world.align = 'VERDICT cut: PASS: 80 nodes\n', (1, 'Traceback (most recent call last):\n')
    assert gs_run.main(['cut', 'hall1', 'half']) == 3
    assert 'gs_tools.py align: NOT RUN' in capsys.readouterr().out


def test_a_probe_that_fails_after_its_pass_is_no_pass(world):
    world.keep('hall1')
    world.probe_code = 1
    assert gs_run.main(['cold', 'hall1']) == 3


def test_a_folder_without_a_result_is_not_run(world, tmp_path, capsys):
    world.keep('hall1')
    assert gs_run.main(['moving', 'hall1', '--from', str(tmp_path)]) == 3
    said = verdicts(capsys.readouterr().out)
    assert len(said) == 1 and 'moving: NOT RUN' in said[0] and 'result.json does not exist' in said[0]


def test_an_error_of_the_tool_is_not_run_and_keeps_its_traceback(world, tmp_path, monkeypatch, capsys):
    world.keep('hall1')
    (tmp_path / 'result.json').write_text('{"poses": \n')
    monkeypatch.setattr(gs_run, 'pids_with', lambda marker: [1])
    cleaned = []
    monkeypatch.setattr(gs_run, 'stop_own', lambda: cleaned.append(1))
    assert gs_run.main(['moving', 'hall1', '--from', str(tmp_path)]) == 3
    folder, = (tmp_path / 'results').iterdir()
    assert 'moving: NOT RUN: error in the tool: JSONDecodeError' in (folder / 'verdict.txt').read_text()
    assert 'Traceback' in (folder / 'traceback.txt').read_text() and cleaned == [1]


def test_a_failed_carried_setup_is_not_run(world, capsys):
    world.setup = (1, 'Traceback (most recent call last):\n')
    assert gs_run.main(['carried', 'start_one_a']) == 3
    assert 'carried: NOT RUN: run1: carried-setup ended with exit code 1' in capsys.readouterr().out and not world.options()


def test_a_scenario_folder_without_a_result(tmp_path, monkeypatch):
    monkeypatch.setattr(gs_run, 'RESULTS', str(tmp_path / 'results'))
    monkeypatch.setattr(gs_run, 'STATE', str(tmp_path))
    monkeypatch.setattr(gs_run.Run, 'script', lambda run, *a, **k: (os.makedirs(tmp_path / 'scenarios' / 'lap_1'), (1, ''))[1])
    run = gs_run.Run('x')
    os.makedirs(run.path('s'))
    assert gs_run.drive(run, 's', 'lap') == (1, None, run.path('s', 'result'))


# -- the kept database after its session -------------------------------------------------------------

@pytest.mark.parametrize('end, why', [
    ("[INFO] [rtabmap-13]: sending signal 'SIGKILL' to process[rtabmap-13]\r\n"
     "[ERROR] [rtabmap-13]: process has died [pid 5, exit code -9, cmd 'rtabmap'].\r\n", 'exit code -9'),
    ('', 'no "Saving database'), (CLEAN_END.replace('{db}', '/tmp/sim_session_78/rtabmap.db'), 'no "Saving database')])
def test_a_database_that_was_not_closed_is_not_kept(world, capsys, end, why):
    world.end = end
    assert gs_run.main(['map', 'hall1']) == 3
    said = verdicts(capsys.readouterr().out)
    assert any('kept database: NOT RUN' in v and 'did not close the database cleanly' in v and why in v for v in said)
    assert not (world.kept / 'hall1.json').exists() and not any('align' in p for p in world.probes)


def test_the_log_is_kept_with_the_end_of_rtabmap(world, tmp_path):
    assert gs_run.main(['map', 'hall1']) == 0
    folder, = (tmp_path / 'results').iterdir()
    assert 'process has finished cleanly' in (folder / 'mapping' / 'sim.log').read_text()


def test_a_journal_beside_the_database_is_an_unfinished_write(world, capsys):
    script = world.script

    def with_journal(name, *args, **kw):
        if name == 'stop_sim_session.sh':
            (world.kept / 'hall1.db-journal').write_bytes(b'x')
        return script(name, *args, **kw)
    world.script = with_journal
    assert gs_run.main(['map', 'hall1']) == 3 and 'hall1.db-journal' in capsys.readouterr().out


def test_a_session_replaced_in_the_run_makes_no_map(world, capsys):
    world.result['session']['RTABMAP_DB'] = '/tmp/sim_session_78/rtabmap.db'
    assert gs_run.main(['map', 'hall1']) == 3
    assert 'the session was replaced' in capsys.readouterr().out and not (world.kept / 'hall1.json').exists()


@pytest.mark.parametrize('spoil', [{'doctor': 'FAIL  real_time_factor: 0.2\n'}, {'result': None}])
def test_a_name_that_was_used_up_is_said(world, capsys, spoil):
    for k, v in spoil.items():
        setattr(world, k, v)
    assert gs_run.main(['map', 'hall1']) == 3
    assert any(v.startswith('VERDICT kept database: NOT RUN: hall1.db') and 'used up' in v for v in verdicts(capsys.readouterr().out))


def test_a_start_that_made_no_database_uses_no_name_up(world, capsys):
    world.start = (1, '[10:00:00] FAILED: no IMU data\n')
    assert gs_run.main(['map', 'hall1']) == 3 and 'kept database' not in capsys.readouterr().out


def test_the_ros2_command_goes_to_the_session_s_domain(tmp_path, monkeypatch):
    """The only ros2 command of the tool; the container's own domain is the real rover's."""
    monkeypatch.setattr(gs_run, 'RESULTS', str(tmp_path))
    asked = []
    monkeypatch.setattr(gs_run.Run, 'tee', lambda run, argv, log, env=None: (asked.append(argv), (0, 'true\n'))[1])
    assert gs_run.rtabmap_param(gs_run.Run('x'), 's', 'Mem/IncrementalMemory') == 'true'
    before, ros2 = asked[0][-1].split(' ackermann_slam ', 1)
    for e in ('ROS_DOMAIN_ID=78', 'ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST', "ROS_STATIC_PEERS="):
        assert f'-e {e} ' in before.replace("'", '') + ' '
    assert 'ros2 param get' in ros2 and 'ROS_DOMAIN_ID' not in ros2
    with open(gs_run.__file__, encoding='utf-8') as f:
        assert f.read().count("'ros2'") == 1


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


def test_moving_takes_a_pose_without_a_valid_trial(world, tmp_path):
    world.keep('hall1')
    (tmp_path / 'result.json').write_text(json.dumps({'poses': {
        'a': {'found': 5, 'trials': 5, 'invalid': 0}, 'b': {'found': 0, 'trials': 0, 'invalid': 5}}}))
    gs_run.main(['moving', 'hall1', '--from', str(tmp_path)])
    argv = world.probes[-1]
    assert argv[argv.index('--poses') + 1] == 'b'


def test_moving_does_not_take_the_result_of_a_cold_run_that_ended_early(world, tmp_path, capsys):
    world.keep('hall1')
    (tmp_path / 'result.json').write_text(json.dumps({'poses': {'a': {'found': 1, 'trials': 1}}, 'ended_early': 'RuntimeError: x'}))
    assert gs_run.main(['moving', 'hall1', '--from', str(tmp_path)]) == 3
    assert not world.probes and 'ended early (RuntimeError: x)' in capsys.readouterr().out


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


PRIOR = '[1.0] [course_localizer]: prior from place start: x\n'
CONFIRMED = '[3.5] [course_localizer]: course position confirmed: lines\n'


@pytest.mark.parametrize('log, verdict, goal, code', [
    (PRIOR + CONFIRMED, 'PASS', True, 0),
    (PRIOR, 'FAIL', False, 0),                  # the wrong place never confirmed: an answer
    ('', 'PASS', True, 3),                      # no wrong position in the log
    (PRIOR, 'NOT RUN', False, 3), (PRIOR, None, False, 3),
    (PRIOR + CONFIRMED, 'NOT RUN', True, 3)])
def test_a_carried_run_counts_only_when_it_measured(world, capsys, log, verdict, goal, code):
    script, drive = world.script, world.drive

    def with_log(name, *args, **kw):
        r = script(name, *args, **kw)
        if name == 'start_sim_session.sh':
            (world.state / 'sim.log').write_text(log)
        return r

    def with_samples(*args):
        _, result, folder = drive(*args)
        with open(os.path.join(folder, 'samples.csv'), 'w') as f:
            f.write('t,act,x,y,yaw_deg,state,est_along,est_across,goal\n' + ('1.0,goal,2.0,1.0,90.0,confirmed,2.4,0.0,executing\n' if goal else ''))
        return 0, result, folder
    world.script, world.drive = with_log, with_samples
    world.result = None if verdict is None else {**world.result, 'verdict': verdict}
    assert gs_run.main(['carried', 'start_one_a', '--runs', '1']) == code
    out = capsys.readouterr().out
    assert ('1 of 1 runs' if code == 0 else '0 of 1 runs') in out
    if log == PRIOR + CONFIRMED:
        assert 'confirmed 2.5 s (wall) after it was given (real-time factor of the drive 0.45)' in out


def test_the_worktree_is_refused():
    if not os.path.isfile(os.path.join(REPO, '.git')):
        pytest.skip('not a worktree')
    r = subprocess.run([sys.executable, os.path.join(REPO, 'scripts', 'global_start', 'run.py'), 'before', 'x'], capture_output=True, text=True)
    assert r.returncode == 3 and 'worktree' in r.stdout
