"""RTAB-Map as robot_bringup.launch.py starts it for a simulator session: mapping into the session's
own database as before, and localization in a kept one (start_sim_session.sh --rtabmap-db NAME
--rtabmap-localization; openspec change add-global-course-start, task 1.3). The launch files are
evaluated with the session's arguments; no node is started."""

import importlib.util
import os

import pytest
import yaml
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetLaunchConfiguration
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters

TEST_DIR = os.path.dirname(os.path.abspath(__file__))
LAUNCH_FILE = os.path.join(TEST_DIR, '..', 'launch', 'robot_bringup.launch.py')
START = os.path.join(TEST_DIR, '..', '..', '..', 'scripts', 'start_sim_session.sh')
# start_sim_session.sh's stage 2, as far as it concerns RTAB-Map.
SESSION = {'use_gazebo': 'true', 'use_sim_time': 'true', 'depth_camera': 'd435i', 'rtabmap': 'true',
           'rtabmap_vis_estimation_type': '1', 'rtabmap_vis_max_depth': '4.0',
           'rtabmap_vis_min_inliers': '10', 'rtabmap_kp_detector_strategy': '6'}


def declare(context, entities):
    for a in entities:
        if isinstance(a, DeclareLaunchArgument) and a.name not in context.launch_configurations:
            context.launch_configurations[a.name] = perform_substitutions(context, a.default_value or [])


def rtabmap_nodes(tmp_path, localization, delete_db='false', database='/workspace/.rtabmap/kept/hall_a.db'):
    """[(parameters, arguments)] of every rtabmap node that starts with these arguments."""
    db_file = tmp_path / 'rtabmap_db.yaml'
    db_file.write_text(f'/**:\n  ros__parameters:\n    database_path: "{database}"\n\n')
    spec = importlib.util.spec_from_file_location('robot_bringup_launch_db', LAUNCH_FILE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    context.launch_configurations.update(SESSION, localization=localization, delete_db_on_start=delete_db,
                                         extra_rtabmap_params_file=str(db_file))
    entities = module.generate_launch_description().entities
    declare(context, entities)
    for action in module._course_setup(context):     # without a course: only the empty stub
        if isinstance(action, SetLaunchConfiguration):
            action.execute(context)
    includes = []
    for a in entities:
        if isinstance(a, IncludeLaunchDescription):
            source = a.launch_description_source
            description = source.get_launch_description(context) \
                if 'rtabmap_slam.launch.py' in str(perform(context, source._LaunchDescriptionSource__location)) else None
            if description is not None:
                includes.append((a, description))
    (include, description), = includes
    for name, value in include.launch_arguments:
        context.launch_configurations[perform(context, name)] = perform(context, value)
    declare(context, description.entities)
    out = []
    for n in description.entities:
        if isinstance(n, Node) and perform(context, n.node_executable) == 'rtabmap' \
                and (n.condition is None or n.condition.evaluate(context)):
            params = {}
            for p in evaluate_parameters(context, n._Node__parameters):
                if not isinstance(p, dict):
                    with open(p, encoding='utf-8') as f:
                        doc = yaml.safe_load(f) or {}
                    p = (next(iter(doc.values()), None) or {}).get('ros__parameters') or {}
                params.update(p)
            out.append((params, [perform(context, x) for x in n._Node__arguments or []]))
    return out


def perform(context, value):
    return perform_substitutions(context, normalize_to_list_of_substitutions(value))


def test_mapping_as_before(tmp_path):
    (params, arguments), = rtabmap_nodes(tmp_path, 'false', database='/tmp/sim_session_78/rtabmap.db')
    assert params['Mem/IncrementalMemory'] == 'True'
    assert params['database_path'] == '/tmp/sim_session_78/rtabmap.db'
    assert '-d' not in arguments


def test_localization_in_the_kept_database(tmp_path):
    (params, arguments), = rtabmap_nodes(tmp_path, 'true')
    assert params['Mem/IncrementalMemory'] == 'False'
    assert params['Mem/InitWMWithAllNodes'] == 'True'
    assert params['database_path'] == '/workspace/.rtabmap/kept/hall_a.db'
    assert params['use_sim_time'] is True
    assert '-d' not in arguments


def test_a_wipe_never_reaches_the_database_in_localization(tmp_path):
    (params, arguments), = rtabmap_nodes(tmp_path, 'true', delete_db='true')
    assert '-d' not in arguments
    # The check itself: a wipe in mapping mode does show here.
    (_, wiping), = rtabmap_nodes(tmp_path, 'false', delete_db='true')
    assert '-d' in wiping


@pytest.mark.parametrize('line', [
    'RTABMAP_LAUNCH_ARGS="localization:=false delete_db_on_start:=false"',
    'RTABMAP_LAUNCH_ARGS="localization:=true delete_db_on_start:=false"'])
def test_the_session_passes_these_arguments(line):
    with open(START, encoding='utf-8') as f:
        text = f.read()
    assert line in text
    assert 'delete_db_on_start:=true' not in text
    for name, value in SESSION.items():
        assert f'{name}:={value}' in text
