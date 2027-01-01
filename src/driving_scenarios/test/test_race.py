"""The race profile (openspec change add-race-track): the fit of a race session in the runner and in
run_scenario.sh, start_sim_session.sh's --race-speed, and the top_speed verdict. Without the race
switch the start script's launch lines carry no race value."""

import math
import os
import subprocess

import pytest
import yaml

from conftest import COURSE_DIR, REPO, SCENARIO_DIR
from driving_scenarios.judges import JudgeInput, Sample, judge
from driving_scenarios.runner import session_misfits
from driving_scenarios.scenario import ScenarioError, load_scenario
from test_lane_borrow import ENVIRON, SCENARIO_ENV, SESSION, between, run_options, \
    run_session_block, start_text

ONLY_RACE = 'race wheels: the session runs race wheels (PX4 range for 12.5 m/s), only a race scenario uses them ' \
            '(this one: speed profile {})'
NEEDS_RACE = 'race wheels: the scenario needs race wheels (start_sim_session.sh --race-speed), the session runs without'
NEEDS_PROFILE = 'speed profile: the scenario needs {}, the session runs {}'


def scenario(tmp_path, profile, top=None, course='hall'):
    d = {'format': 1, 'name': 'test_scenario', 'description': 'a test', 'course': course,
         'session': {'speed_profile': profile},
         'init': {'position': {'place': 'start'}},
         'story': [{'act': 'pause', 'action': {'wait': 1.0},
                    'expect': {} if top is None else {'top_speed': top}}]}
    p = tmp_path / 'test_scenario.yaml'
    p.write_text(yaml.safe_dump(d, sort_keys=False))
    return load_scenario(str(p), course_dir=COURSE_DIR)


# needs, the session's SPEED_PROFILE and RACE_WHEELS (None: a session.env without the key), misfits
FITS = [
    ('race', 'race', 'true', []),
    ('race', 'sim', 'false', [NEEDS_PROFILE.format('race', 'sim'), NEEDS_RACE]),
    ('race', 'sim', None, [NEEDS_PROFILE.format('race', 'sim'), NEEDS_RACE]),
    ('race', 'sim', 'true', [NEEDS_PROFILE.format('race', 'sim')]),      # --race-wheels alone
    ('any', 'race', 'true', [ONLY_RACE.format('any')]),
    ('any', 'sim', 'true', [ONLY_RACE.format('any')]),
    ('sim', 'race', 'true', [NEEDS_PROFILE.format('sim', 'race'), ONLY_RACE.format('sim')]),
    ('sim', 'sim', 'false', []),
    ('rover', 'rover', 'false', []),
    ('any', 'sim', None, []),
]


@pytest.mark.parametrize('needs, profile, wheels, misfits', FITS)
def test_session_misfits(tmp_path, needs, profile, wheels, misfits):
    session = dict({k: v for k, v in SESSION.items() if k != 'RACE_WHEELS'}, SPEED_PROFILE=profile)
    if wheels is not None:
        session['RACE_WHEELS'] = wheels
    assert session_misfits(scenario(tmp_path, needs), session, ENVIRON) == misfits


@pytest.mark.parametrize('needs, profile, wheels, misfits', FITS)
def test_run_scenario_misfits(tmp_path, needs, profile, wheels, misfits):
    env = dict(SCENARIO_ENV, SCENARIO_LANE_BORROW='any', SCENARIO_SPEED_PROFILE=needs, SESS_SPEED_PROFILE=profile)
    if wheels is not None:
        env['SESS_RACE_WHEELS'] = wheels
    assert run_session_block(tmp_path, 'session_misfits\n', **env).splitlines() == misfits


@pytest.mark.parametrize('needs, race', [('race', True), ('sim', False), ('any', False), ('rover', False)])
def test_run_scenario_starts_a_race_session_for_race_only(tmp_path, needs, race):
    out = run_session_block(tmp_path, 'start_session\n',
                            **dict(SCENARIO_ENV, SCENARIO_LANE_BORROW='any', SCENARIO_SPEED_PROFILE=needs))
    start = next(line for line in out.splitlines() if line.startswith('START '))
    assert ('--race-speed 10' in start) == race and ('race' in start) == race


def started_with(tmp_path, profile, markers):
    """The values of --course-markers and of --course-start in the start line of run_scenario.sh."""
    out = run_session_block(tmp_path, 'start_session\n',
                            **dict(SCENARIO_ENV, SCENARIO_LANE_BORROW='any', SCENARIO_SPEED_PROFILE=profile,
                                   SCENARIO_COURSE_MARKERS=markers))
    (start,) = [line.split() for line in out.splitlines() if line.startswith('START ')]
    return tuple([start[i + 1] for i, word in enumerate(start) if word == option]
                 for option in ('--course-markers', '--course-start'))


def test_run_scenario_starts_a_race_session_on_the_markers(tmp_path):
    """Without markers a race lap loses its position along the lane (2026-12-29)."""
    assert started_with(tmp_path, 'race', 'any') == (['on'], ['markers'])


@pytest.mark.parametrize('profile, markers, passed', [
    *[(p, m, 'on' if m == 'on' else 'off') for p in ('rover', 'sim', 'any') for m in ('any', 'on', 'off')],
    ('race', 'on', 'on'), ('race', 'off', 'off')])
def test_run_scenario_course_start_of_every_other_session(tmp_path, profile, markers, passed):
    """Pins the cases that the race sessions' markers leave unchanged: markers only when the scenario
    asks for them, and the course start always the scenario's start place."""
    assert started_with(tmp_path, profile, markers) == ([passed], ['place:start'])


# -- start_sim_session.sh ---------------------------------------------------------------------

def test_race_speed_option():
    for ok in ('3', '7.5', '10'):
        assert run_options('--race-speed', ok).returncode == 0
    for bad in ('0', '10.1', '-3', 'fast'):
        r = run_options('--race-speed', bad)
        assert r.returncode == 2 and '--race-speed must be a speed' in r.stderr
    for order in (('--race-speed', '5', '--rover-speed'), ('--rover-speed', '--race-speed=5')):
        r = run_options(*order)
        assert r.returncode == 2 and 'not with --rover-speed' in r.stderr
    r = run_options('--race-speed', '5', '--drive-mode', 'manual')
    assert r.returncode == 2 and 'needs --drive-mode speed_rate' in r.stderr


def test_race_samples_and_combined_accel_need_a_race_line():
    # --course none has no race line at all
    for opt, val in (('--race-samples', '/tmp/x.csv'), ('--race-combined-accel', 'true')):
        r = run_options('--race-speed', '5', '--course', 'none', opt, val)
        assert r.returncode == 2 and f'{opt} needs a course with a race line; not --course none' in r.stderr
    # and the options are accepted with a course (their race-line check comes with the course's files)
    for opt, val in (('--race-samples', '/tmp/x.csv'), ('--race-combined-accel', 'true')):
        assert run_options('--race-speed', '5', opt, val).returncode == 0
    # a course without <course>_race_line.csv: both are refused by the course block (run as it is)
    t = start_text()
    block = between(t, '    # Race profile on a course that has an offline race line', '    if [[ -n "${SURVEY_ERROR}" ]]',
                    include_last=False)
    for course, race_speed, samples, combined, rc in (
            ('hall', '5', '/tmp/x.csv', '', 2), ('hall', '5', '', 'true', 2), ('hall', '5', '', '', 0),
            ('race_original', '5', '/tmp/x.csv', 'true', 0)):
        script = (f'set -euo pipefail\nPROJECT_DIR={REPO}\nCOURSE={course}\nRACE_SPEED={race_speed}\n'
                  f'RACE_SAMPLES={samples}\nRACE_COMBINED_ACCEL={combined}\nRACE_LINE=false\nCOURSE_ARGS=\n'
                  f'COURSE_LABEL=\nhost_path=\n{block}\n')
        r = subprocess.run(['bash', '-c', script], capture_output=True, text=True)
        assert r.returncode == rc, (course, samples, combined, r.stderr)
        if rc:
            assert 'needs --race-speed on a course with a race line' in r.stderr


def test_race_speed_not_with_lane_borrow():
    r = run_options('--race-speed', '5', '--lane-borrow')
    assert r.returncode == 2 and '--race-speed drives the race line; not with --lane-borrow' in r.stderr
    r = run_options('--lane-borrow', '--race-speed', '5')
    assert r.returncode == 2 and 'not with --lane-borrow' in r.stderr


def test_race_wheels_option_speed_rate_only():
    assert run_options('--race-wheels').returncode == 0
    r = run_options('--race-wheels', '--drive-mode', 'manual')
    assert r.returncode == 2 and '--race-wheels needs --drive-mode speed_rate' in r.stderr
    r = run_options('--race-wheels', '--rover-speed')
    assert r.returncode == 2 and 'not with --rover-speed' in r.stderr


def launch_lines(*args):
    """The simulation's, PX4's and px4_bringup's command lines of a session started with args."""
    t = start_text()
    options = between(t, 'COURSE="hall"\n', 'NAME="sim_session_${DOMAIN}"', include_last=False)
    speed = between(t, '# Speed profile (see the header).', '# Drive mode (see the header): the px4',
                    include_last=False)
    sim = between(t, 'SIM_CMD="ros2 launch robot_bringup', "SIM_CMD+=\" 'gazebo_args:=${GAZEBO_ARGS}'\"")
    px4b = between(t, 'PX4B_CMD="ros2 launch px4_bringup', 'new_window px4_bringup', include_last=False)
    script = ('set -euo pipefail\nset -- ' + ' '.join(args) + '\n' + options + speed +
              'CT_DIR=/tmp/s COURSE_ARGS=course:=x GAZEBO_ARGS=-s\n' + sim + '\n' + px4b +
              '\necho "SIM $SIM_CMD"\necho "PX4 ${PX4_SITL_SPEED_ARGS[*]-}"\necho "PX4B $PX4B_CMD"\n'
              'echo "MAX ${MAX_SPEED_MPS}"\necho "RATE ${RTABMAP_DETECTION_RATE}"\n')
    r = subprocess.run(['bash', '-c', 'CT_DIR=/tmp/s\n' + script], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    return dict(line.split(' ', 1) for line in r.stdout.splitlines())


@pytest.mark.parametrize('args', [(), ('--rover-speed',), ('--lane-borrow',), ('--drive-mode', 'manual')],
                         ids=lambda a: ' '.join(a) or 'default')
def test_without_the_race_switch_no_race_value(args):
    out = launch_lines(*args)
    for what in ('race', 'lane_fit_rate_hz', 'marker_fit_radius_m', 'course_sigma_along_m_per_sqrt_m',
                 'course_lane_prior_sigma_xy_m', 'speed_rate_params', 'wheel_velocity_limit'):
        assert what not in ''.join(out.values())
    assert out['PX4'] == ('' if '--rover-speed' in args else '--fast-wheels') and out['MAX'] == ''
    assert out['RATE'] == ''   # RTAB-Map's own 1 Hz


def test_race_detection_rate_option_overrides_the_default():
    assert launch_lines('--race-speed', '5', '--rtabmap-detection-rate', '15')['RATE'] == '15'
    assert launch_lines('--rtabmap-detection-rate', '15')['RATE'] == '15'


def test_race_speed_launch_lines():
    out = launch_lines('--race-speed', '5')
    assert out['PX4'] == '--race-wheels' and out['MAX'] == '5'
    for arg in ('nav2_speed_params:=/tmp/s/nav2_params_sim_race.yaml', 'lane_fit_rate_hz:=15',
                'wheel_velocity_limit:=400', 'marker_fit_radius_m:=5.0',
                'course_sigma_along_m_per_sqrt_m:=0.053', 'course_lane_prior_sigma_xy_m:=0.5'):
        assert f' {arg}' in out['SIM']
    assert out['RATE'] == '12'   # every third simulated camera frame (0.099 s); 10 gave every fourth
    assert 'lane_borrow:=true' not in out['SIM']
    assert out['PX4B'].endswith('config/sim_race_speed_rate.yaml')


# -- top_speed --------------------------------------------------------------------------------

MAX = 'controller_server/FollowLane.max_speed_mps'
MAIN = {'lane': {'road': 'track', 'lane': 'forward'}, 'from_s': 10.8, 'to_s': 60.0}


def sample(t, x, y, speed):
    return Sample(t=t, x=x, y=y, yaw=0.0, roll=0.0, pitch=0.0, speed=speed, step=0.0, forward=0.0)


def verdict(sc, samples, params=None):
    inp = JudgeInput(samples=samples, t0=0.0, t1=9.0, params={MAX: 10.0} if params is None else params)
    (v,) = judge(sc.story[0].expect, inp)
    return v


def test_top_speed_on_the_named_stretch_only(tmp_path):
    sc = scenario(tmp_path, 'race', dict(MAIN, min_share=0.98), 'race_original')
    assert [p.key for p in sc.parameters] == [MAX]
    # Race track: main straight y = 0, back straight y = 33. Fast on the back straight only.
    back = sample(2.0, 40.0, 33.0, 10.2)
    v = verdict(sc, [sample(1.0, 30.0, 0.0, 9.7), back])
    assert not v.passed and v.measured == 9.7 and v.limit == '>= 9.800'
    v = verdict(sc, [sample(1.0, 30.0, 0.1, 9.81), back])
    assert v.passed and 'road s 30.00' in v.note
    assert not verdict(sc, [back]).passed                       # never on the stretch
    v = verdict(sc, [sample(1.0, 30.0, 0.0, 9.9)], params={})
    assert not v.passed and 'not read' in v.note


def test_top_speed_without_a_stretch_takes_every_sample(tmp_path):
    sc = scenario(tmp_path, 'race', {'min_share': 1.0, 'of': 3}, 'race_original')
    assert verdict(sc, [sample(1.0, 40.0, 33.0, 3.0)]).passed
    assert not verdict(sc, []).passed


@pytest.mark.parametrize('top, needle', [
    (0.98, 'min_share'), ({}, 'min_share'), ({'min_share': 1.2}, 'at most 1'), ({'min_share': 0.0}, 'min_share'),
    ({'min_share': 0.98, 'from_s': 1.0}, 'lane'), ({'min_share': 0.98, 'speed': 3}, 'speed'),
    ({'min_share': 0.98, 'of': 'fast'}, 'of'), (dict(MAIN, min_share=0.98, left_max_m=0.1), 'left_max_m'),
])
def test_top_speed_errors(tmp_path, top, needle):
    with pytest.raises(ScenarioError, match=needle):
        scenario(tmp_path, 'race', top, 'race_original')


def test_package_lap_judges_the_top_speed_on_the_main_straight():
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scenarios', 'race_lap_original.yaml')
    sc = load_scenario(path, course_dir=COURSE_DIR)
    (w,) = [a.expect['top_speed']['window'] for a in sc.story if 'top_speed' in a.expect]
    assert (w.from_s, w.to_s) == (10.8, 60.0) and all(math.isclose(p[1], 0.0, abs_tol=1e-9) for p in w.points)
    assert sc.story[0].expect['top_speed']['min_share'] == 0.98


def test_package_monza_lap_judges_the_top_speed_on_the_start_straight():
    """From the place start to the first chicane (race_monza.yaml: the straight's pieces end at s 60.68)."""
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scenarios', 'race_lap_monza.yaml')
    sc = load_scenario(path, course_dir=COURSE_DIR)
    (w,) = [a.expect['top_speed']['window'] for a in sc.story if 'top_speed' in a.expect]
    assert (w.from_s, w.to_s) == (10.8, 60.6) and sc.story[0].expect['top_speed']['min_share'] == 0.98
    assert sc.course == 'race_monza' and sc.session.speed_profile == 'race'


def test_package_brake_to_place_judges_the_top_speed_up_to_its_place():
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scenarios', 'race_brake_to_place.yaml')
    sc = load_scenario(path, course_dir=COURSE_DIR)
    with open(os.path.join(COURSE_DIR, 'race_original.yaml'), encoding='utf-8') as fh:
        places = {p['name']: p for p in yaml.safe_load(fh)['places']}
    (w,) = [a.expect['top_speed']['window'] for a in sc.story if 'top_speed' in a.expect]
    goal = sc.story[0].action.position
    pit_board = {pl.name: pl for pl in sc.layout.places}['pit_board']
    assert sc.init.position.place == 'start' and sc.story[0].action.kind == 'acquire_position'
    assert goal.place == 'pit_board'
    # The goal's pose is the course's resolved pose of the place: the place's offset is in it.
    assert (goal.pose.x, goal.pose.y, goal.pose.yaw) == pytest.approx(pit_board.pose)
    assert (w.from_s, w.to_s) == (places['start']['s'], places['pit_board']['s'])
    assert sc.story[0].expect['top_speed']['min_share'] == 0.98


@pytest.mark.parametrize('name', ['race_brake_to_place', 'race_lap_monza', 'race_lap_original'])
@pytest.mark.parametrize('profile, wheels', [('sim', 'false'), ('sim', 'true'), ('rover', 'false')])
def test_a_race_scenario_is_refused_outside_a_race_session(name, profile, wheels):
    sc = load_scenario(os.path.join(SCENARIO_DIR, name + '.yaml'), course_dir=COURSE_DIR)
    session = dict(SESSION, COURSE_NAME=sc.course, SPEED_PROFILE=profile, RACE_WHEELS=wheels)
    assert any(m.startswith('speed profile:') for m in session_misfits(sc, session, ENVIRON))
    race = dict(SESSION, SPEED_PROFILE='race', RACE_WHEELS='true')
    assert session_misfits(sc, dict(race, COURSE_NAME=sc.course), ENVIRON) == []
    # a race session on the other race track is refused for its course
    other = 'race_monza' if sc.course == 'race_original' else 'race_original'
    assert any(m.startswith('course:') for m in session_misfits(sc, dict(race, COURSE_NAME=other), ENVIRON))


# -- the user's rule: without a race switch nothing differs ------------------------------------

NAV2_CONFIG = os.path.join(REPO, 'src', 'ackermann_nav2_bringup', 'config')
FOLLOW_LANE = os.path.join(REPO, 'src', 'frenet_pursuit_controller', 'config', 'follow_lane.yaml')
RACE_FILE = 'nav2_params_sim_race.yaml'


def all_keys(node):
    """Every mapping key at any depth of a loaded YAML document."""
    if isinstance(node, dict):
        for k, v in node.items():
            yield str(k)
            yield from all_keys(v)
    elif isinstance(node, list):
        for v in node:
            yield from all_keys(v)


def find_values(node, key):
    if isinstance(node, dict):
        for k, v in node.items():
            if k == key:
                yield v
            yield from find_values(v, key)
    elif isinstance(node, list):
        for v in node:
            yield from find_values(v, key)


def test_no_race_key_outside_the_race_parameter_file():
    files = sorted(f for f in os.listdir(NAV2_CONFIG) if f.endswith(('.yaml', '.yml')))
    assert RACE_FILE in files and len(files) > 3
    for f in files:
        with open(os.path.join(NAV2_CONFIG, f)) as fh:
            keys = [k for k in all_keys(yaml.safe_load(fh)) if k.startswith('race_')]
        if f == RACE_FILE:
            assert keys, 'the race file sets the race_ parameters'
        else:
            assert keys == [], f'{f} must not carry a race_ key: {keys}'


def test_follow_lane_defaults_have_race_off():
    with open(FOLLOW_LANE) as fh:
        doc = yaml.safe_load(fh)
    for key in ('race_sampling', 'race_combined_accel'):
        values = list(find_values(doc, key))
        assert values == [False], f'{key} in follow_lane.yaml: {values}'
    assert list(find_values(doc, 'race_line_file')) == ['']
    assert list(find_values(doc, 'race_samples_file')) == ['']


def test_every_scenario_but_the_race_scenarios_refuses_a_race_session():
    race_session = dict(SESSION, SPEED_PROFILE='race', RACE_WHEELS='true')
    names = sorted(f for f in os.listdir(SCENARIO_DIR) if f.endswith('.yaml'))
    race_names = ('race_brake_to_place.yaml', 'race_lap_monza.yaml', 'race_lap_original.yaml')
    assert all(n in names for n in race_names) and len(names) > 10
    for name in names:
        sc = load_scenario(os.path.join(SCENARIO_DIR, name), course_dir=COURSE_DIR)
        if name in race_names:
            assert sc.session.speed_profile == 'race'
            continue
        assert sc.session.speed_profile != 'race', name
        misfits = session_misfits(sc, race_session, ENVIRON)
        assert any(m.startswith(('speed profile:', 'race wheels:')) for m in misfits), (name, misfits)
