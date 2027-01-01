"""scripts/global_start/gs_probe.py without a simulator: what is left of a cold run that the simulator breaks off, what
it prints, and the Fast DDS profile of its processes. The rest of it is run whole by offline_proof.py."""

import argparse
import json
import math
import os
import subprocess
import sys
import time
import types

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.realpath(os.path.join(HERE, '..', '..', '..'))
sys.path.insert(0, os.path.join(REPO, 'scripts', 'global_start'))
import gs_eval as ev  # noqa: E402
import gs_probe  # noqa: E402

ALIGN = {'course_from_map': {'x': 0.0, 'y': 0.0, 'yaw_deg': 0.0}}
CFG = {'poses': {n: {} for n in 'abc'}, 'sets': {'cold': list('abc'), 'half_map': list('abc')}}
RIGHT, WRONG, NO_MATCH = [1.0, 0.0, 0.0], [9.8, 0.0, math.pi], None


def info(t, base, loop=7):
    return {'stamp': 100.0 + t, 'wall': 0.0, 'ref': 1, 'loop': loop, 'prox': 0, 'landmark': 0, 'base': base, 'odom_map': [0, 0, 0], 'inliers': 30}


class Rec:
    """The recorder: each trial's RTAB-Map answers with one update; the clock runs 1 s per look."""

    def __init__(self, bases):
        self.bases, self.infos, self.sim_t, self.status = list(bases), [], 100.0, ''

    @property
    def clock_wall(self):
        import time
        self.sim_t += 1.0
        return time.time()

    def reset(self):
        self.infos = []

    def spin_sim(self, seconds):
        pass

    def spin_until(self, done, wall_s=None):
        self.sim_t = 100.0
        base = self.bases.pop(0)
        self.infos = [info(0.0, base, loop=0 if base is NO_MATCH else 7)]
        return True

    def lookup(self, parent, child):
        return [0, 0, 0]

    def grab(self):
        return None


class Hall:
    """Gazebo, which answers so many questions for the true pose and then no more."""

    def __init__(self, answers):
        self.answers = answers

    def place(self, pose):
        pass

    def truth(self):
        self.answers -= 1
        if self.answers < 0:
            raise RuntimeError('gz model: no answer')
        return (1.0, 0.0, 0.0), 0.1


class Program:
    started = 0.0

    def __init__(self, *a):
        pass

    def ended(self):
        return False

    def stop(self):
        pass


@pytest.fixture
def cold(tmp_path, monkeypatch, capsys):
    """Runs run_cold on three poses; bases: what each trial's RTAB-Map matched, answers: of Gazebo."""
    monkeypatch.setitem(sys.modules, 'gs_hall', types.SimpleNamespace(pose_of=lambda lay, spec: (1.0, 0.0, 0.0), shifted=lambda p, *a: p))
    monkeypatch.setitem(sys.modules, 'rclpy', types.SimpleNamespace(spin_once=lambda *a, **k: None))
    monkeypatch.setattr(gs_probe, 'Rtabmap', Program)
    monkeypatch.setattr(gs_probe, 'save_pair', lambda *a: None)
    monkeypatch.setattr(gs_probe, 'node_image', lambda *a: None)
    db = tmp_path / 'kept.db'
    db.write_bytes(b'a map')

    def go(bases, answers, pose_set='cold'):
        probe = gs_probe.Probe(Hall(answers), Rec(bases), str(db), str(tmp_path), 60.0, 5.0)
        a = argparse.Namespace(command='cold', poses='', set=pose_set, trials=1, wanted=0)
        try:
            code = gs_probe.run_cold(probe, a, ALIGN, CFG, None)
        except RuntimeError:
            code = None
        return code, capsys.readouterr().out, tmp_path
    return go


def test_a_cold_run(cold):
    code, out, folder = cold([RIGHT] * 3, 99)
    assert code == 0 and 'VERDICT false places: PASS: 0 false places in 3 trials' in out
    res = json.loads((folder / 'result.json').read_text())
    assert res['found'] == res['matched_anywhere'] == 3 and 'ended_early' not in res


@pytest.mark.parametrize('bases, pose_set, code, text', [
    ([NO_MATCH] * 3, 'cold', 3, 'INCONCLUSIVE: 0 false places in 3 trials, 0 of them with a match'),
    ([NO_MATCH, RIGHT, NO_MATCH], 'cold', 0, 'PASS: 0 false places in 3 trials, 1 of them with a match'),
    ([NO_MATCH] * 3, 'half_map', 0, 'PASS: 0 false places in 3 trials, 0 of them with a match')])
def test_no_false_place_is_a_pass_only_when_something_was_matched(cold, bases, pose_set, code, text):
    """Except where the rover stands outside the map (half_map): no match is the right outcome there."""
    got, out, _ = cold(bases, 99, pose_set)
    assert f'VERDICT false places: {text}' in out and got == code


def test_a_false_place_before_the_simulator_failed_is_a_fail(cold):
    """Two answers of Gazebo per trial: the second trial finds none, before its RTAB-Map starts."""
    code, out, folder = cold([WRONG], 2)
    assert code is None                                     # main makes a NOT RUN line of the error
    assert 'VERDICT false places: FAIL: 1 of 1 trials gave a false place (1 valid): a trial 1 (8.80 m, 180 deg off)' in out
    res = json.loads((folder / 'result.json').read_text())
    assert res['ended_early'] == 'RuntimeError: gz model: no answer'


def test_a_false_place_in_the_very_trial_the_simulator_failed_in_is_a_fail(cold):
    code, out, folder = cold([RIGHT, WRONG], 3)             # no true pose at the end of the second trial
    assert code is None and 'FAIL: 1 of 2 trials' in out and 'b trial 1 (8.80 m, 180 deg off; else not counted: RuntimeError: gz' in out
    assert [r['pose'] for r in ev.read_records(str(folder / 'records.jsonl'))] == ['a', 'b']


def test_a_run_cut_short_without_a_false_place_is_inconclusive(cold):
    code, out, _ = cold([RIGHT], 2)
    assert code is None and 'VERDICT false places: INCONCLUSIVE: 0 false places, but only 1 valid trials of 3' in out


@pytest.mark.parametrize('bases, change, text', [
    (WRONG, {'error': 'RTAB-Map ended by itself'}, 'NOT COUNTED: RTAB-Map ended by itself, 1 FALSE PLACES'),
    (WRONG, {}, 'yaw -180.0 deg, 1 FALSE PLACES'), (WRONG, {'window_s': -1.0}, 'no match in the window, 1 FALSE PLACES'),
    (RIGHT, {}, 'yaw +0.0 deg')])
def test_the_line_of_a_trial(bases, change, text):
    rec = {'pose': 'a', 'trial': 1, 'truth': (1.0, 0.0, 0.0), 'truth_end': (1.0, 0.0, 0.0), 'tilt_deg': 0.1, 'window_s': 60.0,
           'updates': [{**info(0, bases), 't': 0.0}], **change}
    line = gs_probe.say(ev.evaluate_trial(rec, (0.0, 0.0, 0.0)))
    assert line.replace('+180.0', '-180.0').endswith(text)


# -- the launch's own RTAB-Map -----------------------------------------------------------------------

@pytest.fixture
def take_over(tmp_path, monkeypatch):
    """Probe.take_over with the process pid as the launch's RTAB-Map; each spin takes 0.05 s."""
    monkeypatch.setattr(gs_probe, 'STOP_WALL_S', 0.5)
    monkeypatch.setattr(gs_probe, 'read_command', lambda pid: [])
    monkeypatch.setattr(gs_probe, 'split_command', lambda argv: (['rtabmap'], {'Mem/IncrementalMemory': 'false'}))
    monkeypatch.setattr(gs_probe, 'profiles_of', lambda pid: {})
    rec = types.SimpleNamespace(infos=[1], spin_until=lambda done, wall_s=None: time.sleep(0.05) or True)

    def go(pid):
        gs_probe.Probe(types.SimpleNamespace(rtabmap_pid=lambda: pid), rec, '', str(tmp_path), 60.0, 5.0).take_over()
        return tmp_path / 'rtabmap_command.json'
    return go


@pytest.mark.parametrize('on_sigint, goes', [("''", False), ('"exit 0"', True)])
def test_the_launch_s_rtabmap_has_to_end(take_over, on_sigint, goes):
    """One that goes on would answer in the trials, localized already."""
    p = subprocess.Popen(['bash', '-c', f'trap {on_sigint} INT; echo up; while :; do sleep 0.05; done'], stdout=subprocess.PIPE)
    try:
        p.stdout.readline()
        if goes:
            assert take_over(p.pid).exists()        # not waited for here: a zombie counts as ended
        else:
            with pytest.raises(RuntimeError, match=f'pid {p.pid}.* still runs'):
                take_over(p.pid)
    finally:
        p.kill()
        p.communicate()


def test_an_rtabmap_that_ends_while_it_is_looked_at_has_ended(take_over, monkeypatch):
    p = subprocess.Popen(['true'])
    p.wait()
    exists = os.path.exists
    monkeypatch.setattr(os.path, 'exists', lambda f: f == f'/proc/{p.pid}' or exists(f))     # it was there a moment ago
    monkeypatch.setattr(gs_probe.os, 'kill', lambda pid, sig: None)
    assert take_over(p.pid).exists()


# -- the Fast DDS profile ----------------------------------------------------------------------------

def test_the_profile_is_the_sessions():
    with open(os.path.join(REPO, 'scripts', 'start_sim_session.sh'), encoding='utf-8') as f:
        assert f'SESSION_PROFILE="{os.path.relpath(gs_probe.FASTDDS_PROFILE, REPO)}"' in f.read()


def test_a_missing_profile_is_an_error(monkeypatch, tmp_path):
    monkeypatch.setattr(gs_probe, 'FASTDDS_PROFILE', str(tmp_path / 'none.xml'))
    with pytest.raises(RuntimeError, match='missing or empty'):
        gs_probe.use_session_profile()


def test_the_simulator_s_processes_get_the_sessions_profile():
    """course_sim_check takes the profiles out of the environment when it is imported: after GazeboHall is made they are
    the sessions', for this process and what it starts. In a process of its own, for that import changes the environment."""
    pytest.importorskip('course_map')
    code = ('import json, subprocess, sys\n'
            f'sys.path.insert(0, {os.path.dirname(gs_probe.__file__)!r})\n'
            'import gs_probe\n'
            'gs_probe.GazeboHall("/nowhere", "hall", "")\n'
            'p = subprocess.Popen(["cat"], stdin=subprocess.PIPE, stdout=subprocess.PIPE)\n'
            'p.stdin.write(b"x")\n'
            'p.stdin.flush()\n'
            'p.stdout.read(1)\n'                 # it runs: /proc has its environment
            'print(json.dumps(gs_probe.profiles_of(p.pid)))\n'
            'p.communicate()\n')
    env = {**os.environ, **{k: '/workspace/config/fastdds_eth_shm.xml' for k in gs_probe.PROFILE_KEYS}}
    r = subprocess.run([sys.executable, '-c', code], capture_output=True, text=True, env=env)
    assert r.returncode == 0, r.stderr
    assert json.loads(r.stdout.splitlines()[-1]) == {k: gs_probe.FASTDDS_PROFILE for k in gs_probe.PROFILE_KEYS}
