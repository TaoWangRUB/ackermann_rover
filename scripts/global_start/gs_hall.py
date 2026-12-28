"""Poses of the probes on the course: a pose of poses.yaml as base_link in the course frame, the
trials' small shifts, and the path the rover is moved along in the moving probe. Needs course_map;
no ROS."""

import math
import os
import random
from typing import List, Tuple

import yaml

Pose = Tuple[float, float, float]

# Trials after the first stand a little off the pose: a second trial at the same spot in the simulator
# sees almost the same picture and would add nothing. The largest shift is the tolerance the scenario
# runner gives a start position (driving_scenarios README, init.tolerance: along 0.20 m, across
# 0.06 m, yaw 10 deg): where a rover "at that place" may stand.
SHIFT_ALONG_M, SHIFT_ACROSS_M, SHIFT_YAW_DEG = 0.20, 0.06, 10.0
# In a bay the free room beside and behind the rover is the limit (hall.yaml: parallel bays 0.052 m
# each side, perpendicular 0.082 m; 0.123 m at the ends).
BAY_ALONG_M, BAY_ACROSS_M, BAY_YAW_DEG = 0.10, 0.03, 5.0


def load(path: str):
    with open(path, encoding='utf-8') as f:
        d = yaml.safe_load(f)
    for name, members in d['sets'].items():
        missing = [m for m in members if m not in d['poses']]
        if missing:
            raise ValueError(f'set {name}: no such poses {missing}')
    return d


def layout(course: str = 'hall'):
    from ament_index_python.packages import get_package_share_directory
    from course_map import geometry
    from course_map.course import load_course
    path = course if os.path.isfile(course) else os.path.join(
        get_package_share_directory('course_map'), 'config', 'courses', course + '.yaml')
    return geometry.build(load_course(path))


def _lane(lay, road: str, lane: str, s: float) -> Pose:
    """Lane centre at road station s, in the lane's driving direction (geometry._place's rule);
    beyond the end of an open road straight on, round a closed one."""
    ref = lay.refs[road]
    if ref.road.closed:
        s = s % ref.length
    half = lay.course.style.lane_width_m / 2.0
    fwd = lane == 'forward'
    over = s - min(max(s, 0.0), ref.length)
    x, y, h = ref.pose(s, -half if fwd else half)
    x, y = x + over * math.cos(h), y + over * math.sin(h)
    return x, y, math.atan2(math.sin(h + (0.0 if fwd else math.pi)), math.cos(h + (0.0 if fwd else math.pi)))


def pose_of(lay, spec: dict) -> Pose:
    if 'place' in spec:
        p = next(p for p in lay.places if p.name == spec['place'])
        return tuple(p.pose)
    return _lane(lay, spec['road'], spec['lane'], spec['s'])


def shifted(pose: Pose, name: str, trial: int, in_bay: bool) -> Pose:
    """The pose of trial 1, 2, ...: the first exactly on the pose, the others shifted at random but
    the same way in every run (seeded with the name and the number)."""
    if trial <= 1:
        return pose
    along, across, yaw = (BAY_ALONG_M, BAY_ACROSS_M, BAY_YAW_DEG) if in_bay else (SHIFT_ALONG_M, SHIFT_ACROSS_M, SHIFT_YAW_DEG)
    r = random.Random(f'{name}/{trial}')
    a, c, t = r.uniform(-along, along), r.uniform(-across, across), math.radians(r.uniform(-yaw, yaw))
    x, y, h = pose
    return x + a * math.cos(h) - c * math.sin(h), y + a * math.sin(h) + c * math.cos(h), h + t


def path_of(lay, spec: dict, length_m: float, step_m: float) -> List[Pose]:
    """The poses after the start, step_m apart, over length_m (or the pose's own length)."""
    length = min(length_m, spec.get('length_m', length_m))
    start = pose_of(lay, spec)
    n = int(round(length / step_m))
    out = []
    for i in range(1, n + 1):
        d = i * step_m
        if spec['move'] == 'lane':
            out.append(_lane(lay, spec['road'], spec['lane'], spec['s'] + (d if spec['lane'] == 'forward' else -d)))
        else:
            sign = 1.0 if spec['move'] == 'ahead' else -1.0
            out.append((start[0] + sign * d * math.cos(start[2]), start[1] + sign * d * math.sin(start[2]), start[2]))
    return out
