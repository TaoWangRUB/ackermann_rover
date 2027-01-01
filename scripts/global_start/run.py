#!/usr/bin/env python3
"""The measurements of openspec change add-global-course-start, one command per run. From the host, with
the dev container running and the main checkout built; one run at a time (each starts a simulator).

  scripts/global_start/run.py session-check           1.3: a session without the new options is as before
  scripts/global_start/run.py map NAME                2.1 and 2.2: mapping drive, kept database, alignment
  scripts/global_start/run.py map NAME --one-way      2.4: the forward lane only
  scripts/global_start/run.py map NAME --drift        2.8: with --sim-odom-drift 1.02,0.3
  scripts/global_start/run.py cut NAME NEW            2.4: NEW = one half of the loop of NAME (no simulator)
  scripts/global_start/run.py cold NAME [--set S]     2.3, 2.4, 2.8: cold starts, standing (sets: cold,
                                                      one_way, half_map; --poses a,b; --trials N)
  scripts/global_start/run.py before NAME             2.5: what RTAB-Map sends before the first match
  scripts/global_start/run.py moving NAME --from DIR  2.6: the poses the cold run in DIR did not find
  scripts/global_start/run.py load NAME               2.7: CPU and memory, mapping, localizing, both
  scripts/global_start/run.py carried CASE [--runs 3] 2.11: start_one_a, start_blind, next_bay, opposite,
                                                      cross_half_metre
  scripts/global_start/run.py recording MAP.db OTHER.db   2.10: offline, databases of real recordings

NAME is a kept database, .rtabmap/kept/NAME.db (start_sim_session.sh --rtabmap-db); beside it NAME.json
says its SHA-256, the drive it comes from, its alignment and its drift. A name is used once: nothing here
wipes or maps over a kept database. Every run checks the hash before it uses one and works on copies.

Each run starts with scripts/sim_doctor.sh --preflight and refuses when another simulator or a build
runs. Sessions are started, checked (sim_doctor.sh, no FAIL) and stopped here; what a run started is stopped
also after Ctrl-C or a failure, found by its own marker, nothing else is touched. The rover drives only
through scripts/run_scenario.sh, in the session's own ROS domain, rover profile, speed and rate mode.

Results: artifacts/ai/add-global-course-start/<run>_<time>/ (the run's name is printed first, the VERDICT
lines last, also in verdict.txt). Exit code: 0 PASS or MEASURED, 1 FAIL, 3 NOT RUN or INCONCLUSIVE; an error of
this tool itself is NOT RUN, its traceback in traceback.txt.
"""

import argparse
import contextlib
import hashlib
import json
import os
import re
import shlex
import shutil
import signal
import stat
import subprocess
import sys
import threading
import time
import traceback

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.realpath(os.path.join(HERE, '..', '..'))
sys.path.insert(0, HERE)
import gs_eval as ev  # noqa: E402

KEPT = os.path.join(ROOT, '.rtabmap', 'kept')
RESULTS = os.path.join(ROOT, 'artifacts', 'ai', 'add-global-course-start')
DOMAIN = '78'
SESSION = f'sim_session_{DOMAIN}'
STATE = os.path.join(os.environ.get('XDG_RUNTIME_DIR') or '/tmp', SESSION)
RUN_ID = f'{os.getpid()}_{int(time.time())}'
DRIFT = '1.02,0.3'                 # tasks.md 2.8
BASE = ['--rover-speed', '--course-markers', 'off', '--marker-plates', 'off']
FROM_START = ['--start', 'start', '--course-start', 'place:start']
CASES = ('start_one_a', 'start_blind', 'next_bay', 'opposite', 'cross_half_metre')
# session.env before the options of task 1.3 (start_sim_session.sh at commit 6c0b227).
OLD_KEYS = '''SESSION_NAME SESSION_STARTED SESSION_READY LAUNCH_PID STARTED_BY DOMAIN GZ_PARTITION GZ_IP WORLD COURSE
COURSE_NAME COURSE_FILE START_PLACE LANE_MAP LANE_CONTROLLER SPEED_PROFILE RACE_WHEELS RACE_LINE MAX_SPEED_MPS SPAWN
LANE_BORROW ONCOMING_TRAFFIC BAY_PARKING DRIVE_MODE CONTROLLER_LOG_LEVEL LANE_MARKINGS COURSE_MARKERS COURSE_START
COURSE_POSE_FILE MARKER_SURVEY_ERROR MARKERS_FIRST_ONLY SIM_ODOM_DRIFT START_POSE_ERROR LANE_FRAME_DUMP GUI'''.split()
NEW_KEYS = {'MARKER_PLATES': 'on', 'RTABMAP_DB': f'/tmp/{SESSION}/rtabmap.db', 'RTABMAP_LOCALIZATION': 'false'}


# A run of nothing but these exits with 0.
GOOD = {'PASS', 'MEASURED'}


class NotRun(Exception):
    """The run could not measure what it is for."""


def say(text):
    print(f'[{time.strftime("%H:%M:%S")}] {text}', flush=True)


def in_container(path):
    """A path in this checkout as the container sees it."""
    return '/workspace/' + os.path.relpath(os.path.realpath(path), ROOT)


def sha256(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for block in iter(lambda: f.read(1 << 20), b''):
            h.update(block)
    return h.hexdigest()


def pids_with(marker):
    """Pids whose environment holds NAME=VALUE exactly (the container shares the host's processes)."""
    out, want = [], marker.encode()
    for pid in filter(str.isdigit, os.listdir('/proc')):
        try:
            with open(f'/proc/{pid}/environ', 'rb') as f:
                if want in f.read().split(b'\0'):
                    out.append(int(pid))
        except OSError:
            continue
    return out


def command_of(pid):
    try:
        with open(f'/proc/{pid}/cmdline', 'rb') as f:
            return [a.decode(errors='replace') for a in f.read().split(b'\0')[:-1]]
    except OSError:
        return []


def status_of(verdict):
    """The first status word of a verdict line; what follows may quote others."""
    m = re.search(r'(?:^|: )(PASS|FAIL|MEASURED|INCONCLUSIVE|NOT RUN|ABORTED)\b', verdict)
    return m.group(1) if m else 'NOT RUN'


class Run:
    """The folder of one run, its log and its verdicts."""

    def __init__(self, name):
        self.dir = os.path.join(RESULTS, f'{name}_{time.strftime("%Y%m%d_%H%M%S")}')
        os.makedirs(self.dir)
        self.verdicts = []
        say(f'results: {self.dir}')

    def path(self, *parts):
        return os.path.join(self.dir, *parts)

    def verdict(self, line):
        """A line 'what: PASS|FAIL|MEASURED|INCONCLUSIVE|NOT RUN: why'."""
        self.verdicts.append(line)

    def tee(self, argv, log, env=None):
        """Run argv, its output shown and kept in log; (exit code, output)."""
        lines = []
        with open(self.path(log), 'a', encoding='utf-8') as f:
            f.write('$ ' + ' '.join(shlex.quote(a) for a in argv) + '\n')
            p = subprocess.Popen(argv, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, errors='replace',
                                 cwd=ROOT, env=env)
            try:
                for line in p.stdout:
                    lines.append(line)
                    f.write(line)
                    print(line, end='', flush=True)
            except BaseException:
                if argv[0] == 'bash':
                    stop_own()                    # a program in the container does not get this terminal's signals
                p.send_signal(signal.SIGINT)      # run_scenario.sh passes it on: goal cancelled, disarmed
                with contextlib.suppress(subprocess.TimeoutExpired):
                    p.wait(timeout=60)
                raise
            return p.wait(), ''.join(lines)

    def script(self, name, *args, log):
        return self.tee([os.path.join(ROOT, 'scripts', name), *args], log)

    def container(self, tool, *args, log, env=None):
        """A program of this folder in the dev container, marked as this run's; keeps its VERDICT lines. One that
        ends without any, or with an error after good ones, did not do its work: that is a NOT RUN line."""
        code, out = self.tee(exec_argv(['python3', '-u', in_container(os.path.join(HERE, tool)), *args], env), log)
        said = [line[len('VERDICT'):].lstrip(' :') for line in out.splitlines() if line.startswith('VERDICT')]
        for line in said:
            self.verdict(line)
        if not said or (code and {status_of(v) for v in said} <= GOOD):
            self.verdict(f'{tool} {args[0]}: NOT RUN: ended with exit code {code} {"after its verdict" if said else "and no verdict"} '
                         f'({self.path(log)})')
        return code, out


def exec_argv(argv, env=None):
    env = {'GS_RUN': RUN_ID, 'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST', 'ROS_STATIC_PEERS': '', **(env or {})}
    flags = ' '.join(f'-e {shlex.quote(f"{k}={v}")}' for k, v in env.items())
    inner = ('source /opt/ros/${ROS_DISTRO}/setup.bash; source /workspace/install/setup.bash; exec '
             + ' '.join(shlex.quote(a) for a in argv))
    return ['bash', '-c', f'source {shlex.quote(os.path.join(ROOT, "scripts", "lib", "dc.sh"))}; export ROS_DDS_MODE=local; '
            f'dcomp exec -T {flags} ackermann_slam bash -c {shlex.quote(inner)} 2> >(grep -v "is obsolete" >&2)']


def session_env():
    """The environment start_sim_session.sh gives a session's processes."""
    profile = '/workspace/config/fastdds_sim_session.xml'
    return {'SIM_SESSION': SESSION, 'ROS_DOMAIN_ID': DOMAIN, 'GZ_PARTITION': SESSION, 'GZ_IP': '127.0.0.1',
            'FASTRTPS_DEFAULT_PROFILES_FILE': profile, 'FASTDDS_DEFAULT_PROFILES_FILE': profile}


def stop_own():
    """Stop what this run started in the container and what is left of it: SIGTERM to the probe, which
    cleans up after itself, then whatever still carries this run's marker."""
    marker = f'GS_RUN={RUN_ID}'
    probes = [p for p in pids_with(marker) if any(a.endswith('gs_probe.py') for a in command_of(p)[:4])]
    for sig, wait_s in ((signal.SIGTERM, 60), (signal.SIGINT, 20), (signal.SIGKILL, 5)):
        pids = probes if sig == signal.SIGTERM and probes else pids_with(marker)
        for p in pids:
            with contextlib.suppress(OSError):
                os.kill(p, sig)
        end = time.time() + wait_s
        while pids_with(marker) and time.time() < end:
            time.sleep(0.5)
        if not pids_with(marker):
            return []
    return pids_with(marker)


def preflight(run):
    _, out = run.script('sim_doctor.sh', '--preflight', log='preflight.txt')
    for check in ('simulator_free', 'build_idle'):
        if not any(line.split()[:2] == ['PASS', check + ':'] for line in out.splitlines()):
            raise NotRun(f'preflight: {check} is not PASS')


@contextlib.contextmanager
def session(run, label, options):
    """A session with these options, ready and without a FAIL in the doctor; stopped at the end, its
    logs kept in <run>/<label>/."""
    os.makedirs(run.path(label), exist_ok=True)
    preflight(run)
    ours = True
    try:
        code, out = run.script('start_sim_session.sh', '--domain', DOMAIN, *options, log=f'{label}/start.txt')
        # The script names the session once every check of its own has passed, before it starts anything.
        if code and 'FAILED' not in out and f'Simulator session {SESSION}' not in out:
            ours = False        # refused before it started anything: what runs there is not this run's
            raise NotRun(f'{label}: start_sim_session.sh refused: {(out.strip().splitlines() or [""])[-1]}')
        if code or 'FAILED' in out:
            raise NotRun(f'{label}: the session did not start (exit code {code}, {run.path(label, "start.txt")})')
        code, out = run.script('sim_doctor.sh', '--domain', DOMAIN, log=f'{label}/doctor.txt')
        bad = [line for line in out.splitlines() if line.startswith('FAIL')]
        if code or bad:              # without a FAIL line: it died before its last check
            raise NotRun(f'{label}: sim_doctor: {bad[0] if bad else f"ended with exit code {code}"}')
        yield
    finally:
        if ours:
            try:
                keep_logs(run, label)            # the stop removes session.env
            finally:
                run.script('stop_sim_session.sh', '--domain', DOMAIN, log=f'{label}/stop.txt')
            keep_logs(run, label)                # sim.log again: how RTAB-Map ended
        left = pids_with(f'SIM_SESSION={SESSION}')
        if ours and left:
            run.verdict(f'clean-up: FAIL: processes of {SESSION} still run: {left}')


def keep_logs(run, label):
    for name in ('sim.log', 'session.env', 'stages.txt', 'monitor.log'):
        src = os.path.join(STATE, name)
        if os.path.exists(src):
            shutil.copy(src, run.path(label, name))


def drive(run, label, scenario):
    """A scenario in the running session; (exit code, result.json or None, folder with samples.csv)."""
    before = set(scenario_results())
    code, _ = run.script('run_scenario.sh', scenario, '--domain', DOMAIN, log=f'{label}/scenario.txt')
    new = sorted(set(scenario_results()) - before)
    if not new:
        return code, None, None
    dest = run.path(label, 'result')
    shutil.copytree(new[-1], dest)
    if not os.path.exists(os.path.join(dest, 'result.json')):      # the runner died in the run
        return code, None, dest
    with open(os.path.join(dest, 'result.json'), encoding='utf-8') as f:
        return code, json.load(f), dest


def scenario_results():
    d = os.path.join(STATE, 'scenarios')
    return [os.path.join(d, n) for n in os.listdir(d)] if os.path.isdir(d) else []


def mode_of(result):
    """The drive mode and the speed profile, which every result has to name."""
    return f'{result.get("drive_mode_name")}, speed profile {result.get("session", {}).get("SPEED_PROFILE")}'


# -- kept databases ----------------------------------------------------------------------------------

def kept(name, suffix='.db'):
    return os.path.join(KEPT, name + suffix)


def load_kept(name):
    """The side file of a kept database, whose hash is checked."""
    if not os.path.exists(kept(name)) or not os.path.exists(kept(name, '.json')):
        raise NotRun(f'no kept database {name} with its {name}.json in {KEPT}')
    with open(kept(name, '.json'), encoding='utf-8') as f:
        side = json.load(f)
    if sha256(kept(name)) != side['sha256']:
        raise NotRun(f'{kept(name)} is not the file its {name}.json was written for (SHA-256 differs)')
    return side


def write_side(name, **what):
    path = kept(name, '.json')
    with open(path, 'w', encoding='utf-8') as f:
        json.dump({'name': name, 'sha256': sha256(kept(name)), 'course': 'hall', 'marker_plates': False, **what}, f, indent=1)
    say(f'kept: {kept(name)}, SHA-256 and origin in {path}')


@contextlib.contextmanager
def makes_a_map(run, name):
    """However the making of a kept database ends: one that got no side file is named in a verdict line."""
    try:
        yield
    finally:
        if os.path.exists(kept(name)) and not os.path.exists(kept(name, '.json')) and not any(
                v.startswith('kept database:') for v in run.verdicts):
            run.verdict(f'kept database: NOT RUN: {name}.db is there but got no {name}.json, so no probe takes it, and the name is '
                        'used up. Take a new name')


def align(run, name, samples, **what):
    """2.2: fits and writes the side file, which makes the database usable for the probes."""
    code, _ = run.container('gs_tools.py', 'align', '--db', in_container(kept(name)), '--samples', in_container(samples),
                            '--out', in_container(run.dir), log='align.txt')
    if code == 0:
        with open(run.path('alignment.json'), encoding='utf-8') as f:
            write_side(name, alignment=json.load(f), samples=samples, **what)
    return code


def probe(run, name, command, *args):
    side = load_kept(name)
    preflight(run)
    with open(run.path('alignment.json'), 'w', encoding='utf-8') as f:
        json.dump(side['alignment'], f)
    if side.get('drift'):
        args += ('--sim-odom-drift', side['drift'])
    try:
        run.container('gs_probe.py', command, '--db', in_container(kept(name)), '--alignment', in_container(run.path('alignment.json')),
                      '--out', in_container(run.dir), *args, log='probe.txt')
    finally:
        # Also when it ended as it should: nothing of it may be left.
        if stop_own():
            run.verdict('clean-up: FAIL: processes of this run still run')
    if sha256(kept(name)) != side['sha256']:
        run.verdict(f'kept database: FAIL: {name}.db was changed by the run')


# -- the runs ----------------------------------------------------------------------------------------

def session_check(run, a):
    with session(run, 'session', []):
        env = {}
        with open(os.path.join(STATE, 'session.env'), encoding='utf-8') as f:
            for line in f:
                k, sep, v = line.strip().partition('=')
                if sep and not line.startswith('#'):
                    env[k] = ''.join(shlex.split(v))
        wrong = [k for k in OLD_KEYS if k not in env] + [k for k in env if k not in OLD_KEYS and k not in NEW_KEYS]
        wrong += [f'{k}={env.get(k)}' for k, v in NEW_KEYS.items() if env.get(k) != v]
        memory, db = rtabmap_param(run, 'session', 'Mem/IncrementalMemory'), rtabmap_param(run, 'session', 'database_path')
    if wrong or memory.lower() != 'true' or db != NEW_KEYS['RTABMAP_DB']:
        run.verdict(f'session without the new options: FAIL: session.env {wrong or "as before"}; RTAB-Map Mem/IncrementalMemory {memory}, database {db}')
    else:
        run.verdict('session without the new options: PASS: ready, no FAIL in the doctor, session.env has only the three new keys '
                    f'at their defaults, RTAB-Map maps into {db}')


def rtabmap_param(run, label, name):
    """A parameter of the session's RTAB-Map, without a ros2 daemon, which would outlive the call."""
    _, out = run.tee(exec_argv(['ros2', 'param', 'get', '--no-daemon', '--spin-time', '5', '--hide-type',
                                 '/rtabmap', name], session_env()), f'{label}/rtabmap_params.txt')
    return out.strip().splitlines()[-1].strip() if out.strip() else ''


def map_drive(run, a):
    if os.path.exists(kept(a.name)):
        raise NotRun(f'{kept(a.name)} exists: a new map needs a new name')
    drift = DRIFT if a.drift else ''
    options = [*BASE, *FROM_START, '--rtabmap-db', a.name] + (['--sim-odom-drift', drift] if drift else [])
    scenario = os.path.join(HERE, 'mapping_drive_one_way.yaml' if a.one_way else 'mapping_drive.yaml')
    with makes_a_map(run, a.name):
        map_and_align(run, a, options, scenario, drift)


def map_and_align(run, a, options, scenario, drift):
    with session(run, 'mapping', options):
        _, result, folder = drive(run, 'mapping', scenario)
    # The session has ended: RTAB-Map has written its last graph, or was killed at it.
    if result is None:
        raise NotRun('the scenario left no result')
    states, problems = drive_problems(result)
    line = (f'{result["verdict"]}: scenario {result["scenario"]}, {mode_of(result)}, position states {states}, '
            f'real-time factor {result.get("story", {}).get("real_time_factor")}')
    if not os.path.exists(kept(a.name)):
        raise NotRun(f'no database {kept(a.name)} after the session')
    problems += database_problems(run, 'mapping', a.name, result)
    run.verdict(f'mapping drive: {line}')
    if problems:
        run.verdict(f'kept database: NOT RUN: {a.name}.db gets no {a.name}.json, so no probe takes it: {"; ".join(problems)}. '
                    'Map again under a new name')
        return
    align(run, a.name, os.path.join(folder, 'samples.csv'), drift=drift, one_way=a.one_way, drive=run.dir)


def database_problems(run, label, name, result):
    """What makes the file of an ended mapping session no database to hash and keep."""
    problems, db = [], in_container(kept(name))
    drove_in = (result.get('session') or {}).get('RTABMAP_DB')
    if drove_in != db:
        problems.append(f'the drive ran in a session with the database {drove_in}: the session was replaced')
    log = run.path(label, 'sim.log')
    text = ''
    if os.path.exists(log):
        with open(log, encoding='utf-8', errors='replace') as f:
            text = f.read()
    why = ev.unclean_end(text, db)
    if why:
        problems.append(f'RTAB-Map did not close the database cleanly: {why} ({log})')
    left = [name + s for s in ('.db-journal', '.db-wal') if os.path.exists(kept(name, s))]
    if left:
        problems.append(f'SQLite left {left}: the last write was not finished')
    return problems


def drive_problems(result):
    """(position states, what makes a mapping drive no map to measure with). A limit missed on the way (lane
    deviation) is a FAIL of the drive but leaves the map usable: its error is measured by the alignment."""
    states = (result.get('story') or {}).get('report', {}).get('position_states', {})
    problems = [] if set(states) == {'confirmed'} else [f'position states {states}']
    missed = [act['act'] for act in result.get('acts', []) if (act.get('goal') or {}).get('status') != 'succeeded']
    if missed or not result.get('acts'):
        problems.append(f'goals not reached: {missed or "all"}')
    if result['verdict'] not in ('PASS', 'FAIL'):
        problems.append(f'scenario {result["verdict"]}')
    return states, problems


def cut(run, a):
    side = load_kept(a.name)
    os.makedirs(KEPT, exist_ok=True)
    with makes_a_map(run, a.new):
        code, _ = run.container('gs_tools.py', 'cut', '--db', in_container(kept(a.name)), '--samples', in_container(side['samples']),
                                '--out-db', in_container(kept(a.new)), log='cut.txt')
        if code == 0:
            align(run, a.new, side['samples'], drift=side.get('drift', ''), cut_from=a.name)


def cold(run, a):
    args = ['--poses', a.poses] if a.poses else ['--set', a.set]
    if a.trials:
        args += ['--trials', str(a.trials)]
    # O3's 60 trials are the bar of the standing trials against the whole map; a look-alike set says how many it had.
    if a.set == 'cold' and not a.poses:
        args += ['--wanted', str(ev.TRIALS_WANTED)]
    probe(run, a.name, 'cold', *args)


def before(run, a):
    probe(run, a.name, 'before', *(['--elsewhere', a.elsewhere] if a.elsewhere else []))


def moving(run, a):
    """The poses that the cold run did not find in every valid trial; one without a valid trial was not found."""
    path = os.path.join(a.source, 'result.json')
    if not os.path.exists(path):
        raise NotRun(f'{path} does not exist: --from takes the folder of a cold run that ended')
    with open(path, encoding='utf-8') as f:
        res = json.load(f)
    if res.get('ended_early'):
        raise NotRun(f'{path}: that cold run ended early ({res["ended_early"]}), so it does not say which poses are not found')
    names = [n for n, p in res['poses'].items() if not p['trials'] or p['found'] < p['trials']]
    if not names:
        run.verdict('moving: MEASURED: every pose was found standing, at the right place, in every valid trial, nothing to do')
        return
    probe(run, a.name, 'moving', '--poses', ','.join(names))


class LoadSampler(threading.Thread):
    """CPU time and memory of the session's RTAB-Map processes, once a second."""

    def __init__(self):
        super().__init__(daemon=True)
        self.samples, self.done = [], threading.Event()

    def run(self):
        tick, page = os.sysconf('SC_CLK_TCK'), os.sysconf('SC_PAGE_SIZE')
        while not self.done.wait(1.0):
            procs = {}
            for pid in pids_with(f'SIM_SESSION={SESSION}'):
                argv = command_of(pid)
                if not argv or not argv[0].endswith('/rtabmap'):
                    continue
                try:
                    with open(f'/proc/{pid}/stat', encoding='utf-8') as f:
                        v = f.read().rsplit(')', 1)[1].split()
                except OSError:
                    continue
                procs['second' if '__ns:=/gs_second' in argv else 'session'] = {
                    'cpu_s': (int(v[11]) + int(v[12])) / tick, 'rss_mb': int(v[21]) * page / 2 ** 20}
            self.samples.append({'t': time.time(), 'procs': procs})

    def stop(self):
        self.done.set()
        self.join()
        return self.samples


def load(run, a):
    side = load_kept(a.name)
    rows = []
    # RTAB-Map writes into the database it localizes in: a copy under a name of its own, removed at the end.
    copy = f'{a.name}_load_{RUN_ID}'
    shutil.copyfile(kept(a.name), kept(copy))
    try:
        for label, options, second in (('mapping', [], False), ('localizing', ['--rtabmap-db', copy, '--rtabmap-localization'], False),
                                       ('both', [], True)):
            with session(run, label, [*BASE, *FROM_START, *options]):
                if label == 'localizing':
                    got = rtabmap_param(run, label, 'Mem/IncrementalMemory'), rtabmap_param(run, label, 'database_path')
                    ok = got[0].lower() == 'false' and got[1].endswith(f'/{copy}.db')
                    run.verdict(f'session with a kept database: {"PASS" if ok else "FAIL"}: RTAB-Map Mem/IncrementalMemory {got[0]}, database {got[1]}')
                beside = start_second(run, label, a.name) if second else None
                sampler = LoadSampler()
                sampler.start()
                try:
                    _, result, _ = drive(run, label, 'lane_keep_lap')
                finally:
                    samples = sampler.stop()
                    if beside is not None:
                        stop_own()
                        beside.wait()
            if result is None or result['verdict'] in ('ABORTED', 'NOT RUN'):
                raise NotRun(f'{label}: the drive did not run')
            db = in_container(kept(copy)) if label == 'localizing' else NEW_KEYS['RTABMAP_DB']
            if result['session'].get('RTABMAP_DB') != db:
                raise NotRun(f'{label}: the drive ran in a session with the database {result["session"].get("RTABMAP_DB")}, not {db}: replaced')
            with open(run.path(label, 'sim.log'), encoding='utf-8', errors='replace') as f:
                times = {'session': ev.update_times_ms(f.read())}
            if second:
                with open(run.path(label, 'second.log'), encoding='utf-8', errors='replace') as f:
                    times['second'] = ev.update_times_ms(f.read())
            for proc, r in ev.load(samples).items():
                rows.append({'session': label, 'process': proc, **r, 'update_p95_ms': ev.percentile(times.get(proc, []), 95),
                             'updates': len(times.get(proc, [])), 'real_time_factor': result['story'].get('real_time_factor'),
                             'scenario': result['verdict'], 'mode': mode_of(result)})
    finally:
        for suffix in ('.db', '.db-journal', '.db-wal', '.db-shm'):
            if os.path.exists(kept(copy, suffix)):
                os.remove(kept(copy, suffix))
    with open(run.path('result.json'), 'w', encoding='utf-8') as f:
        json.dump({'database': side['name'], 'rows': rows}, f, indent=1)
    print('| session | RTAB-Map | CPU mean, max (% of a core) | memory max MB | update p95 ms | real-time factor | lap |\n|---|---|---|---|---|---|---|')
    for r in rows:
        role = {'both': {'session': 'mapping', 'second': 'localizing beside it'}}.get(r['session'], {}).get(r['process'], r['session'])
        print(f'| {r["session"]} | {role} | {number(r["cpu_mean_pct"])}, {number(r["cpu_max_pct"])} | {number(r["rss_max_mb"])} | '
              f'{number(r["update_p95_ms"])} | {r["real_time_factor"]} | {r["scenario"]} |')
    want = {('mapping', 'session'), ('localizing', 'session'), ('both', 'session'), ('both', 'second')}
    seen = {(r['session'], r['process']) for r in rows if r['cpu_mean_pct'] is not None and r['updates']}
    run.verdict(f'load: {"MEASURED" if want <= seen else "INCONCLUSIVE"}: {len(seen & want)} of 4 processes measured; {rows[0]["mode"] if rows else ""}')


def number(v):
    return '-' if v is None else f'{v:.0f}'


def start_second(run, label, name):
    argv = exec_argv(['python3', '-u', in_container(os.path.join(HERE, 'gs_probe.py')), 'second', '--db', in_container(kept(name)),
                      '--out', in_container(run.path(label))], session_env())
    with open(run.path(label, 'second_start.txt'), 'w', encoding='utf-8') as f:
        p = subprocess.Popen(argv, stdout=f, stderr=subprocess.STDOUT, cwd=ROOT)
    end = time.time() + 120        # as gs_probe.py's FIRST_INFO_WALL_S
    log = run.path(label, 'second.log')
    while time.time() < end and p.poll() is None:
        if os.path.exists(log):
            with open(log, encoding='utf-8', errors='replace') as f:
                if ev.update_times_ms(f.read()):
                    return p
        time.sleep(1)
    stop_own()
    p.wait()
    raise NotRun(f'{label}: the second RTAB-Map gave no update ({run.path(label, "second_start.txt")})')


def carried(run, a):
    rows = []
    for i in range(1, a.runs + 1):
        label = f'run{i}'
        os.makedirs(run.path(label))
        code, out = run.tee(exec_argv(['python3', in_container(os.path.join(HERE, 'gs_tools.py')), 'carried-setup', '--case', a.case,
                                       '--out', in_container(run.path(label))]), f'{label}/setup.txt')
        if code or not out.strip():
            raise NotRun(f'{label}: carried-setup ended with exit code {code} ({run.path(label, "setup.txt")})')
        setup = json.loads(out.strip().splitlines()[-1])
        try:
            with session(run, label, setup['session']):
                _, result, folder = drive(run, label, run.path(label, setup['scenario']))
        except NotRun as e:
            rows.append({'run': i, 'error': str(e)})
            continue
        with open(run.path(label, 'sim.log'), encoding='utf-8', errors='replace') as f:
            events = ev.localizer_events(f.read())
        samples = ev.read_samples(os.path.join(folder, 'samples.csv')) if folder and os.path.exists(
            os.path.join(folder, 'samples.csv')) else []
        r = {'run': i, 'scenario': result and result['verdict'], 'reason': result and result.get('reason'), 'events': events,
             'mode': mode_of(result) if result else '', 'real_time_factor': real_time_factor(result),
             **ev.carried(samples, events, setup['goal_act'], setup['last_prior'])}
        rows.append(r)
        print(carried_line(r), flush=True)
    with open(run.path('result.json'), 'w', encoding='utf-8') as f:
        json.dump({'case': a.case, 'runs': rows}, f, indent=1)
    good = [r for r in rows if 'error' not in r and carried_measured(r)]
    for r in rows:
        print(carried_line(r))
    run.verdict(f'carried {a.case}: {"MEASURED" if len(good) == a.runs else "INCONCLUSIVE"}: {len(good)} of {a.runs} runs')


def real_time_factor(result):
    return ((result or {}).get('story') or {}).get('real_time_factor')


def carried_measured(r):
    """The wrong position was given, the scenario ran, and it either stayed unconfirmed or a goal drove on it."""
    return r['prior_given'] and r['scenario'] not in (None, 'NOT RUN') and bool(r['goal_samples'] or not r['confirmed'])


def carried_line(r):
    if 'error' in r:
        return f'  run {r["run"]}: NOT RUN: {r["error"]}'
    if not r['prior_given']:
        return f'  run {r["run"]}: NOT RUN: the localizer\'s log has no wrong position given; goal: {r["scenario"]} {r["reason"] or ""}'
    if not r['confirmed']:
        return f'  run {r["run"]}: the wrong place was never confirmed; goal: {r["scenario"]} {r["reason"] or ""}'
    back = 'never taken back' if r['take_back_m'] is None else f'taken back after {r["take_back_m"]:.2f} m'
    drove = 'no goal ran' if r['driven_m'] is None else f'the goal drove {r["driven_m"]:.2f} m'
    factor = r['real_time_factor']
    return (f'  run {r["run"]}: the wrong place confirmed {r["time_to_confirmation_s"]:.1f} s (wall) after it was given (real-time factor '
            f'of the drive {"not known" if factor is None else factor}); {back}; {drove}'
            + ('; confirmed again' if r['confirmed_again'] else '') + f' ({r["mode"]})')


def recording(run, a):
    paths = [os.path.realpath(p) for p in (a.map, a.other)]
    for p in paths:
        if not os.path.exists(p) or not p.startswith(ROOT + os.sep):
            raise NotRun(f'{p}: a database inside {ROOT} is needed (the container sees only that)')
    run.container('gs_tools.py', 'recording', '--map', in_container(paths[0]), '--other', in_container(paths[1]),
                  '--out', in_container(run.dir), log='recording.txt')


def arguments(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='command', required=True)
    sub.add_parser('session-check')
    p = sub.add_parser('map')
    p.add_argument('name')
    p.add_argument('--one-way', action='store_true')
    p.add_argument('--drift', action='store_true')
    p = sub.add_parser('cut')
    p.add_argument('name')
    p.add_argument('new')
    p = sub.add_parser('cold')
    p.add_argument('name')
    p.add_argument('--set', default='cold', choices=['cold', 'one_way', 'half_map'])
    p.add_argument('--poses', default='')
    p.add_argument('--trials', type=int, default=0)
    p = sub.add_parser('before')
    p.add_argument('name')
    p.add_argument('--elsewhere', default='')
    p = sub.add_parser('moving')
    p.add_argument('name')
    p.add_argument('--from', dest='source', required=True)
    p = sub.add_parser('load')
    p.add_argument('name')
    p = sub.add_parser('carried')
    p.add_argument('case', choices=CASES)
    p.add_argument('--runs', type=int, default=3)
    p = sub.add_parser('recording')
    p.add_argument('map')
    p.add_argument('other')
    a = ap.parse_args(argv)
    for n in (getattr(a, 'name', None), getattr(a, 'new', None)):
        if n is not None and not n.replace('_', '').replace('-', '').isalnum():
            ap.error(f'{n}: a name of letters, digits, _ and -')
    return a


def terminal_closed(signum, frame):
    """SIGHUP ends the run through its clean-up, as SIGTERM does. A print to a closed terminal is an error, which
    would end the clean-up too: what is still said goes to the run's logs only. A second SIGHUP is ignored."""
    signal.signal(signal.SIGHUP, signal.SIG_IGN)
    null = os.open(os.devnull, os.O_WRONLY)
    for fd in (1, 2):
        if not stat.S_ISREG(os.fstat(fd).st_mode):
            os.dup2(null, fd)
    signal.default_int_handler(signum, frame)


def main(argv=None):
    a = arguments(argv)
    if os.path.isfile(os.path.join(ROOT, '.git')):
        print('VERDICT: NOT RUN: this is a git worktree; a session runs what is built in the main checkout: run it there')
        return 3
    run = Run('_'.join(x for x in (a.command, getattr(a, 'case', None) or getattr(a, 'name', None),
                                   getattr(a, 'set', None) if a.command == 'cold' else None) if x))
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    if signal.getsignal(signal.SIGHUP) != signal.SIG_IGN:      # nohup: the run goes on
        signal.signal(signal.SIGHUP, terminal_closed)
    try:
        {'session-check': session_check, 'map': map_drive, 'cut': cut, 'cold': cold, 'before': before, 'moving': moving,
         'load': load, 'carried': carried, 'recording': recording}[a.command](run, a)
    except NotRun as e:
        run.verdict(f'{a.command}: NOT RUN: {e}')
    except KeyboardInterrupt:
        run.verdict(f'{a.command}: NOT RUN: interrupted')
    except Exception as e:  # noqa: BLE001  whatever it is, the run did not measure: exit 1 would say FAIL
        with open(run.path('traceback.txt'), 'w', encoding='utf-8') as f:
            f.write(traceback.format_exc())
        traceback.print_exc()
        run.verdict(f'{a.command}: NOT RUN: error in the tool: {type(e).__name__}: {" ".join(str(e).split())} ({run.path("traceback.txt")})')
    finally:
        if pids_with(f'GS_RUN={RUN_ID}') and stop_own():
            run.verdict('clean-up: FAIL: processes of this run still run')
    if not run.verdicts:
        run.verdict(f'{a.command}: NOT RUN: no verdict')
    text = ''.join(f'VERDICT {v}\n' for v in run.verdicts)
    with open(run.path('verdict.txt'), 'w', encoding='utf-8') as f:
        f.write(text)
    print(text, end='')
    print(f'results: {run.dir}')
    said = [status_of(v) for v in run.verdicts]
    return 1 if 'FAIL' in said else 0 if set(said) <= GOOD else 3


if __name__ == '__main__':
    sys.exit(main())
