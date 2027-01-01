"""Where robot_bringup.launch.py says the first course position comes from (openspec change
make-marker-free-start-default): without markers by default, the spawn place in simulation and no
start position on the rover; markers when asked for; marker options without markers refused.

The launch file's own course setup runs (it generates the course's files) and the parameters and
arguments it hands out are checked. No node is started."""

import importlib.util
import json
import math
import os

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, LogInfo, SetLaunchConfiguration
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters

TEST_DIR = os.path.dirname(os.path.abspath(__file__))
LAUNCH_FILE = os.path.join(TEST_DIR, '..', 'launch', 'robot_bringup.launch.py')
HALL = os.path.join(get_package_share_directory('course_map'), 'config', 'courses', 'hall.yaml')
SIM = {'use_gazebo': 'true', 'rtabmap': 'true', 'depth_camera': 'd435i'}
ROVER = {'use_gazebo': 'false', 'use_sim_time': 'false', 'rtabmap': 'true', 'depth_camera': 'd435i'}


class Setup:
    """What the launch's course setup does with these arguments."""

    def __init__(self, module, arguments):
        context = LaunchContext()
        for action in module.generate_launch_description().entities:
            if isinstance(action, DeclareLaunchArgument):
                context.launch_configurations[action.name] = perform_substitutions(
                    context, action.default_value)
        context.launch_configurations.update(arguments)
        self.log, self.nodes = [], {}
        for action in module._course_setup(context):
            if isinstance(action, SetLaunchConfiguration):
                action.execute(context)
            elif isinstance(action, LogInfo):
                self.log.append(perform_substitutions(context, action.msg))
            elif isinstance(action, Node):
                name = perform_substitutions(
                    context, normalize_to_list_of_substitutions(action.node_executable))
                self.nodes[name] = evaluate_parameters(context, action._Node__parameters)
        self.log = '\n'.join(self.log)
        self.conf = context.launch_configurations

    def given(self, node='course_localizer'):
        """The parameters the launch gives the node itself (not those of the generated file)."""
        out = {}
        for p in self.nodes[node]:
            if isinstance(p, dict):
                out.update(p)
        return out

    def file(self):
        path, = [p for p in self.nodes['course_localizer'] if not isinstance(p, dict)]
        with open(path, encoding='utf-8') as f:
            return yaml.safe_load(f)['/**']['ros__parameters']

    def rtabmap_markers(self):
        """RTAB-Map's parameters from the course ({} = the empty stub, no marker detection)."""
        with open(self.conf['course_marker_params_file'], encoding='utf-8') as f:
            doc = yaml.safe_load(f) or {}
        return (next(iter(doc.values()), None) or {}).get('ros__parameters') or {}


@pytest.fixture(scope='module')
def generated():
    """course_map's generate, each set of files made once: the simulated hall takes seconds."""
    return {}


@pytest.fixture
def setup(tmp_path, tmp_path_factory, monkeypatch, generated):
    from course_map import generate as gen
    spec = importlib.util.spec_from_file_location('robot_bringup_launch_course', LAUNCH_FILE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    real = gen.generate

    def once(course_path, out_dir, base_world=None, **kw):
        with open(course_path, encoding='utf-8') as f:
            key = (f.read(), base_world, json.dumps(kw, sort_keys=True))
        if key not in generated:
            generated[key] = real(course_path, str(tmp_path_factory.mktemp('course')), base_world, **kw)
        return dict(generated[key])

    monkeypatch.setattr(gen, 'generate', once)
    monkeypatch.setattr(module, '_course_dir', lambda: str(tmp_path / 'out'))
    monkeypatch.setenv('HOME', str(tmp_path))
    return lambda base, **arguments: Setup(module, {**base, 'course': 'hall', **arguments})


def course_file(tmp_path, change):
    with open(HALL, encoding='utf-8') as f:
        d = yaml.safe_load(f)
    change(d)
    path = tmp_path / 'changed.yaml'
    path.write_text(yaml.safe_dump(d))
    return str(path)


def place_pose(s, name):
    """x, y, yaw_deg of a place, from the lane map beside the localizer's generated file."""
    path, = [p for p in s.nodes['course_localizer'] if not isinstance(p, dict)]
    with open(os.path.join(os.path.dirname(path), 'lane_map.json'), encoding='utf-8') as f:
        p, = [q for q in json.load(f)['places'] if q['name'] == name]
    return [p['x'], p['y'], math.degrees(p['yaw'])]


def assert_markers_off(s):
    assert s.rtabmap_markers() == {}
    assert s.given()['use_markers'] is False
    assert s.given().get('start_mode') != 'markers'


def assert_searches_as_wide_as_the_uncertainty(s):
    assert s.given('lane_marking_localizer')['course_pose_topic'] == '/course_localizer/pose'
    assert s.given()['lane_status_topic'] == '/lane_marking/status'


def assert_no_start_position(s):
    assert_markers_off(s)
    for name in ('start_mode', 'start_place', 'start_pose', 'pose_file'):
        assert name not in s.given(), name
    assert 'no start position' in s.log and 'unknown' in s.log


# -- course_markers false, simulation: the place the rover is spawned at ---------------------------

def test_plain_simulation_starts_from_the_course_start_place(setup):
    s = setup(SIM)
    assert_markers_off(s)
    assert s.given()['start_mode'] == 'place' and s.given()['start_place'] == 'start'
    assert list(s.given()['start_pose']) == pytest.approx(place_pose(s, 'start'), abs=1e-6)
    assert_searches_as_wide_as_the_uncertainty(s)
    assert 'pose_file' not in s.given()


def test_simulation_starts_from_the_place_the_rover_is_spawned_at(setup):
    s = setup(SIM, start='goal_bays')
    assert_markers_off(s)
    assert s.given()['start_mode'] == 'place' and s.given()['start_place'] == 'goal_bays'
    assert list(s.given()['start_pose']) == pytest.approx(place_pose(s, 'goal_bays'), abs=1e-6)


def test_simulation_ignores_a_pose_file_of_an_earlier_session(setup, tmp_path):
    write_pose_file(tmp_path)
    s = setup(SIM)
    assert s.given()['start_mode'] == 'place' and 'pose_file' not in s.given()


def test_start_none_in_simulation_is_no_start_position(setup):
    assert_no_start_position(setup(SIM, start='none'))


def test_course_without_a_start_place_is_no_start_position(setup, tmp_path):
    assert_no_start_position(setup(SIM, course=course_file(tmp_path, lambda d: d['sim'].pop('start'))))


# -- course_markers false, the rover: no start position --------------------------------------------

def write_pose_file(home):
    """A pose file as course_localizer writes it, at its default place in this HOME."""
    path = home / '.ros' / 'course_map' / 'hall.pose.yaml'
    path.parent.mkdir(parents=True)
    path.write_text('format: 1\ncourse: hall\nmap_hash: "0123456789abcdef"\nx: 1.0\ny: -2.2\nyaw_deg: 0.0\n'
                    'sigma_along_m: 0.05\nsigma_across_m: 0.01\nsigma_yaw_deg: 0.5\n'
                    'wall_time: "2026-12-22T00:00:00Z"\n')
    return str(path)


@pytest.mark.parametrize('pose_file_on_disk', [False, True])
def test_plain_start_on_the_rover_has_no_start_position(setup, tmp_path, pose_file_on_disk):
    if pose_file_on_disk:
        write_pose_file(tmp_path)
    s = setup(ROVER)
    assert_no_start_position(s)
    assert_searches_as_wide_as_the_uncertainty(s)
    assert '.pose.yaml' not in s.log


def test_start_does_not_place_the_real_rover(setup):
    # `start` is where the simulated rover is put; it says nothing about the real one.
    assert_no_start_position(setup(ROVER, start='goal_bays'))


@pytest.mark.parametrize('mode', ['auto', 'remembered'])
def test_remembered_start_on_the_rover_when_asked_for(setup, tmp_path, mode):
    path = write_pose_file(tmp_path)
    s = setup(ROVER, course_start=mode)
    assert_markers_off(s)
    assert s.given()['start_mode'] == mode and s.given()['pose_file'] == path


def test_a_pose_file_named_on_the_rover_is_written_but_not_a_start(setup):
    s = setup(ROVER, course_pose_file='/data/hall.pose.yaml')
    assert s.given()['pose_file'] == '/data/hall.pose.yaml'
    assert 'start_mode' not in s.given() and 'no start position' in s.log


# -- course_markers true: the marker fit, as before ------------------------------------------------

@pytest.mark.parametrize('base', [SIM, ROVER], ids=['sim', 'rover'])
@pytest.mark.parametrize('course_start', ['', 'markers'])
def test_markers_on_starts_from_the_markers(setup, base, course_start):
    s = setup(base, course_markers='true', course_start=course_start)
    assert s.rtabmap_markers()['RGBD/MarkerDetection'] == 'true'
    # What the node gets is what its own defaults are.
    assert s.given().get('start_mode', 'markers') == 'markers'
    assert s.given().get('use_markers', True) is True
    assert not [n for n in s.given() if n in ('start_place', 'start_pose', 'pose_file', 'lane_status_topic')]
    assert len(s.file()['marker_ids']) > 10
    assert s.given('lane_marking_localizer')['course_pose_topic'] == ''   # only tracks
    assert 'start without markers' not in s.log and 'no start position' not in s.log


# -- course_start given ----------------------------------------------------------------------------

@pytest.mark.parametrize('base', [SIM, ROVER], ids=['sim', 'rover'])
@pytest.mark.parametrize('markers', ['', 'false', 'true'])
def test_a_place_given(setup, base, markers):
    s = setup(base, course_start='place:goal_cross', start='', **({'course_markers': markers} if markers else {}))
    assert s.given()['start_mode'] == 'place' and s.given()['start_place'] == 'goal_cross'
    assert list(s.given()['start_pose']) == pytest.approx(place_pose(s, 'goal_cross'), abs=1e-6)
    if markers == 'true':
        assert s.rtabmap_markers()['RGBD/MarkerDetection'] == 'true'
        assert s.given().get('use_markers', True) is True
    else:
        assert_markers_off(s)


def test_a_pose_given(setup):
    s = setup(ROVER, course_start='pose:1.5,-2.0,90')
    assert_markers_off(s)
    assert s.given()['start_mode'] == 'pose' and list(s.given()['start_pose']) == [1.5, -2.0, 90.0]


# -- a course without markers ----------------------------------------------------------------------

@pytest.mark.parametrize('base', [SIM, ROVER], ids=['sim', 'rover'])
def test_course_without_markers(setup, tmp_path, base):
    s = setup(base, course=course_file(tmp_path, lambda d: d.pop('markers')), course_start='place:start')
    assert_markers_off(s)
    assert s.given()['start_mode'] == 'place'
    assert not [n for n in s.file() if n.startswith('marker_')]


# -- logged: a position that can never be confirmed ------------------------------------------------

def test_without_markers_and_lane_markings_the_position_can_never_be_confirmed(setup):
    s = setup(SIM, course_markers='false', lane_markings='false')
    assert 'can never be confirmed (it stays unconfirmed from the start prior' in s.log
    assert 'lane_marking_localizer' not in s.nodes
    assert 'can never be confirmed' not in setup(SIM).log


def test_without_lane_markings_and_a_start_position_it_is_unknown_not_unconfirmed(setup):
    for s in (setup(ROVER, lane_markings='false'), setup(SIM, lane_markings='false', start='none')):
        assert_no_start_position(s)
        assert 'can never be confirmed (it is unknown' in s.log
        assert 'start prior' not in s.log


# -- marker options without markers are refused ----------------------------------------------------

@pytest.mark.parametrize('base', [SIM, ROVER], ids=['sim', 'rover'])
@pytest.mark.parametrize('markers', ['', 'false'])
@pytest.mark.parametrize('name, value', [
    ('course_start', 'markers'), ('course_markers_first_only', 'true'), ('course_marker_survey_error', '0.03,7')])
def test_marker_options_need_markers(setup, base, markers, name, value):
    with pytest.raises(RuntimeError) as e:
        setup(base, **{name: value}, **({'course_markers': markers} if markers else {}))
    assert f'{name}:=' in str(e.value) and 'course_markers:=' in str(e.value)


def test_marker_options_with_markers(setup):
    s = setup(SIM, course_markers='true', course_markers_first_only='true', course_marker_survey_error='0.03,7')
    assert s.given()['test_ignore_marker_fits_after_first'] is True
    assert list(s.given()['marker_x']) != s.file()['marker_x']


def test_markers_on_a_course_without_markers_are_refused(setup, tmp_path):
    path = course_file(tmp_path, lambda d: d['markers'].update(list=[]))
    with pytest.raises(RuntimeError) as e:
        setup(ROVER, course=path, course_markers='true')
    assert 'course_markers:=true' in str(e.value) and path in str(e.value)


# -- course_marker_plates: a simulated hall without the plates ---------------------------------------

def world_plates(s):
    path, = [t for t in s.conf['gazebo_args'].split() if t.endswith('.sdf')]
    with open(path, encoding='utf-8') as f:
        return f.read().count('name="course_marker_')


def test_plates_stand_in_the_world_unless_left_out(setup):
    with open(HALL, encoding='utf-8') as f:
        count = len(yaml.safe_load(f)['markers']['list'])
    for arguments in ({}, {'course_markers': 'false'}, {'course_markers': 'true'}):
        s = setup(SIM, **arguments)
        assert world_plates(s) == count, arguments
        assert 'marker plates' not in s.log
    s = setup(SIM, course_marker_plates='false')
    assert world_plates(s) == 0
    assert_markers_off(s)
    assert s.given()['start_place'] == 'start' and 'no marker plates' in s.log


def test_no_plates_with_markers_in_use_is_refused(setup):
    with pytest.raises(RuntimeError) as e:
        setup(SIM, course_markers='true', course_marker_plates='false')
    assert 'course_marker_plates' in str(e.value) and 'course_markers' in str(e.value)


def test_the_rover_has_no_plates_to_leave_out(setup):
    a, b = setup(ROVER), setup(ROVER, course_marker_plates='false')
    assert a.file() == b.file() and a.given() == b.given()
