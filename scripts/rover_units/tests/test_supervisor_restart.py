#!/usr/bin/env python3
"""Tests of the restarts the operator asks for on the Control Center page
(restart.request, design.md D8): the scope table, when a request is refused,
that it uses no automatic try, the file's parsing, and the process taking the
file. Fake clock, fake systemctl, no real unit.

    python3 -m unittest discover -s scripts/rover_units/tests -v
"""
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import supervisor_policy as sp  # noqa: E402
from test_supervisor_policy import (  # noqa: E402
    NAV2, SLAM, Rover)
from test_supervisor_process import ProcessCase, Rig  # noqa: E402

WALL = 1795000000.0
T265 = 'rover-t265.service'
GROUP = 'rover-t265.service rover-d435i.service rover-slam.service rover-nav2.service'
# Scopes of the first version of the Restart card, removed: a page that still
# sends one is refused at every layer.
REMOVED_SCOPES = ('all', 'depth_camera', 'px4_link')
# Parts of the PX4 units: no scope restarts or settles any of them.
PX4_PARTS = ('px4_link', 'mavlink', 'px4_hw_monitor', 'drive_mode')


def request(scope, age=1.0, rid='cmd-1'):
    return sp.RestartRequest(rid, scope, age)


def ask(rover, req):
    """Hand `req` to the policy right after the rover's last decision, the way
    supervisor.py does, and carry out an action like Rover.tick() does."""
    now = rover.now - 1.0
    d = rover.policy.request(now, req, busy=rover.busy_until is not None,
                             paused=rover.paused)
    rover.logs += d.logs
    rover.last = d
    if d.action is not None:
        rover.actions.append((now, d.action))
        pauses = sum(s.seconds for s in d.action.steps if s.kind == 'wait')
        rover.busy_until = now + pauses + 0.5
    return d


def commands(action):
    return [' '.join(s.args) if s.kind == 'systemctl' else s.text() for s in action.steps]


class Scopes(unittest.TestCase):
    """Each scope gives exactly the steps of D2."""

    def taken(self, scope):
        rover = Rover()
        rover.run(5)
        d = ask(rover, request(scope))
        self.assertIsNotNone(d.action, rover.logs[-1:])
        return d.action

    def test_tracking_camera_is_the_t265_group_action(self):
        action = self.taken('tracking_camera')
        self.assertEqual(commands(action), ['stop ' + GROUP, 'wait 20 s',
                                            'reset-failed ' + GROUP,
                                            'start --no-block ' + GROUP])
        self.assertEqual((action.part, action.settle_s, action.affects),
                         ('tracking_camera', 480.0, ('depth_camera', 'slam', 'navigation')))

    def test_slam(self):
        action = self.taken('slam')
        # Nav2 restarts with SLAM (PartOf=): its start limit is reset too.
        self.assertEqual(commands(action), ['reset-failed %s %s' % (SLAM, NAV2),
                                            'restart --no-block ' + SLAM])
        self.assertEqual((action.settle_s, action.affects), (420.0, ('navigation',)))

    def test_navigation(self):
        action = self.taken('navigation')
        self.assertEqual(commands(action), ['reset-failed ' + NAV2,
                                            'restart --no-block ' + NAV2])
        self.assertEqual((action.settle_s, action.affects), (270.0, ()))

    def test_a_failed_unit_is_reset_and_started(self):
        rover = Rover()
        rover.unit(NAV2, active='failed', sub='failed', result='start-limit-hit')
        rover.run(3)
        action = ask(rover, request('navigation')).action
        self.assertEqual(commands(action), ['reset-failed ' + NAV2,
                                            'start --no-block ' + NAV2])

    def test_a_failed_slam_is_reset_with_nav2_and_started(self):
        rover = Rover()
        rover.unit(SLAM, active='failed', sub='failed', result='exit-code')
        rover.run(3)
        action = ask(rover, request('slam')).action
        self.assertEqual(commands(action), ['reset-failed %s %s' % (SLAM, NAV2),
                                            'start --no-block ' + SLAM])

    def test_a_failed_t265_resets_the_group_after_the_pause(self):
        rover = Rover()
        rover.unit(T265, active='failed', sub='failed', result='start-limit-hit')
        rover.run(3)
        action = ask(rover, request('tracking_camera')).action
        self.assertEqual(commands(action), ['stop ' + GROUP, 'wait 20 s',
                                            'reset-failed ' + GROUP,
                                            'start --no-block ' + GROUP])

    def test_the_supervisors_own_actions_keep_the_start_limit(self):
        # Only an operator's request resets the limiter: it caps the automatic loops.
        rover = Rover()
        rover.set('nav2.available', False)
        rover.run(181)
        self.assertEqual(commands(rover.actions[-1][1]), ['restart --no-block ' + NAV2])
        rover = Rover()
        rover.set('tf_age_ms', -1.0)
        rover.run(91)
        self.assertEqual(commands(rover.actions[-1][1]), ['restart --no-block ' + SLAM])
        rover = Rover()
        rover.run(10)
        rover.set('cams.t265.odom', False)
        rover.run(46)
        self.assertEqual(commands(rover.actions[-1][1]),
                         ['stop ' + GROUP, 'wait 20 s', 'start --no-block ' + GROUP])
        rover = Rover()
        rover.unit(T265, active='failed', sub='failed', result='start-limit-hit')
        rover.run(11)
        self.assertEqual(commands(rover.actions[-1][1]),
                         ['reset-failed ' + T265, 'stop ' + GROUP, 'wait 20 s',
                          'start --no-block ' + GROUP])

    def test_the_table(self):
        self.assertEqual(list(sp.RESTART_SCOPES), ['tracking_camera', 'slam', 'navigation'])
        parts = set(u.part for u in sp.UNITS)
        for scope, part in sp.RESTART_SCOPES.items():
            self.assertIn(part, parts, scope)
        for scope in REMOVED_SCOPES:
            self.assertNotIn(scope, sp.RESTART_SCOPES)
        self.assertNotIn('monitor', sp.RESTART_SCOPES.values())
        self.assertNotIn('container', sp.RESTART_SCOPES.values())

    def test_no_scope_touches_a_px4_unit(self):
        px4_units = [u.name for u in sp.UNITS if u.part in PX4_PARTS]
        self.assertEqual(len(px4_units), len(PX4_PARTS))
        for scope in sp.RESTART_SCOPES:
            action = self.taken(scope)
            self.assertNotIn(action.part, PX4_PARTS, scope)
            for part in action.affects:
                self.assertNotIn(part, PX4_PARTS, scope)
            for step in action.steps:
                for name in px4_units:
                    self.assertNotIn(name, step.args, scope)


class Refusals(unittest.TestCase):
    """Refused, never kept for later; one journal line names it and why."""

    def assert_refused(self, rover, req, why):
        before = list(rover.policy.attempts.items())
        d = ask(rover, req)
        self.assertIsNone(d.action)
        self.assertEqual(len(d.logs), 1)
        self.assertIn('refused', d.logs[0])
        self.assertIn(why, d.logs[0])
        self.assertEqual(list(rover.policy.attempts.items()), before)
        # Not kept: the next tick does nothing either.
        rover.tick()
        self.assertEqual(rover.actions, [])
        return d

    def test_armed(self):
        rover = Rover()
        rover.set('px4.armed', True)
        rover.run(3)
        self.assert_refused(rover, request('tracking_camera'), 'armed')

    def test_was_armed_and_flight_controller_silent(self):
        rover = Rover()
        rover.set('px4.armed', True)
        rover.run(3)
        rover.set('px4.connected', False)
        rover.run(3)
        self.assert_refused(rover, request('tracking_camera'), 'was armed')

    def test_paused(self):
        rover = Rover()
        rover.paused = True
        rover.run(3)
        self.assert_refused(rover, request('navigation'), 'paused')

    def test_target_inactive(self):
        rover = Rover()
        rover.target_active = False
        rover.run(3)
        self.assert_refused(rover, request('slam'), 'is not active')

    def test_units_unknown(self):
        rover = Rover()
        rover.units_known = False
        rover.run(3)
        self.assert_refused(rover, request('slam'), 'cannot read the unit states')

    def test_dry_run(self):
        rover = Rover(mode='dry-run')
        rover.run(3)
        self.assert_refused(rover, request('navigation'), 'mode dry-run')

    def test_unknown_scope(self):
        rover = Rover()
        rover.run(3)
        req = sp.parse_restart_request('id=a\nscope=monitor\nrequested=%d\n' % WALL, WALL)
        self.assert_refused(rover, req, 'unknown scope "monitor"')

    def test_removed_scopes_are_unknown(self):
        for scope in REMOVED_SCOPES:
            rover = Rover()
            rover.run(3)
            req = sp.parse_restart_request('id=a\nscope=%s\nrequested=%d\n' % (scope, WALL), WALL)
            self.assert_refused(rover, req, 'unknown scope "%s"' % scope)

    def test_stale_and_from_the_future(self):
        for age in (61.0, -61.0, None):
            rover = Rover()
            rover.run(3)
            self.assert_refused(rover, request('slam', age=age), 'ago')

    def test_malformed(self):
        rover = Rover()
        rover.run(3)
        self.assert_refused(rover, sp.parse_restart_request('rm -rf /', WALL), 'without "="')

    def test_while_an_automatic_action_runs(self):
        rover = Rover()
        rover.set('cams.t265.imu', False)
        rover.run(46)
        self.assertEqual(len(rover.actions), 1)
        rover.set('cams.t265.imu', True)
        rover.run(3)    # in the T265's 20 s pause
        d = ask(rover, request('navigation'))
        self.assertIsNone(d.action)
        self.assertIn('an action is running', d.logs[0])

    def test_while_a_requested_action_runs(self):
        rover = Rover()
        rover.run(3)
        self.assertIsNotNone(ask(rover, request('tracking_camera')).action)
        rover.run(5)
        d = ask(rover, request('navigation', rid='cmd-2'))
        self.assertIsNone(d.action)
        self.assertIn('restart request cmd-2 (scope navigation) refused: an action is running',
                      d.logs[0])


class LikeAnyAction(unittest.TestCase):
    def test_uses_no_try_and_leaves_gave_up_alone(self):
        rover = Rover()
        rover.policy.gave_up['slam'] = rover.now
        rover.run(3)
        ask(rover, request('tracking_camera'))
        self.assertEqual(rover.policy.attempts, {})
        self.assertIn('slam', rover.policy.gave_up)
        # Its settle time over (480 s, the depth camera is in the group), the
        # automatic ladder still has both its tries for the depth camera.
        rover.run(490)
        rover.set('cams.d435i.fps', 0.0)
        rover.run(46)
        rover.run(75)   # settle 60 s, then 45 s of the symptom again
        auto = [a for _, a in rover.actions if 'try' in a.text]
        self.assertEqual([a.text for a in auto],
                         ['restarting the depth camera (try 1 of 2)',
                          'restarting the depth camera (try 2 of 2)'])

    def test_runs_during_another_parts_settle_time(self):
        rover = Rover()
        rover.set('cams.d435i.fps', 0.0)
        rover.run(46)
        self.assertEqual(rover.actions[-1][1].part, 'depth_camera')
        rover.set('cams.d435i.fps', 7.0)
        rover.run(5)
        self.assertGreater(rover.policy.hold_until['depth_camera'], rover.now)
        d = ask(rover, request('navigation'))
        self.assertEqual(commands(d.action), ['reset-failed ' + NAV2,
                                            'restart --no-block ' + NAV2])

    def test_settle_time_and_state_of_the_cameras(self):
        rover = Rover()
        rover.run(3)
        d = ask(rover, request('tracking_camera'))
        self.assertEqual((d.state.state, d.state.acting_on), ('acting', 'tracking_camera'))
        self.assertEqual(d.state.action,
                         'restarting the tracking camera (asked from the page)')
        rover.run(25)       # the 20 s pause and the start
        held = rover.policy.hold_until
        for part in d.action.affects + ('tracking_camera',):
            self.assertGreater(held[part], rover.now + 400.0, part)
        for part in ('monitor',) + PX4_PARTS:
            self.assertNotIn(part, held)
        # Good again in this fake: it shows for SHOW_ACTION_S, then not.
        rover.run(6)
        self.assertEqual(rover.last.state.acting_on, '')

    def test_shown_while_the_part_is_not_good_again(self):
        rover = Rover()
        rover.run(3)
        ask(rover, request('navigation'))
        rover.set('nav2.available', False)
        rover.run(60)
        self.assertEqual(rover.last.state.acting_on, 'navigation')

    def test_steps_hold_while_armed(self):
        rig_rover = Rover()
        rig_rover.run(3)
        d = ask(rig_rover, request('tracking_camera'))
        rig_rover.set('px4.armed', True)
        d = rig_rover.tick()
        self.assertEqual(d.state.hold, 'armed')
        self.assertEqual(d.state.acting_on, 'tracking_camera')

    def test_symptom_clocks_of_the_touched_parts_start_again(self):
        rover = Rover()
        rover.set('nav2.available', False)
        rover.run(150)
        self.assertIn(('navigation', 'health'), rover.policy._since)  # pylint: disable=protected-access
        ask(rover, request('slam'))
        self.assertNotIn(('navigation', 'health'), rover.policy._since)  # pylint: disable=protected-access


class Parsing(unittest.TestCase):
    def test_as_rover_monitor_writes_it(self):
        req = sp.parse_restart_request(
            'id=5f0c-11\nscope=tracking_camera\nrequested=%d\n' % (WALL - 3), WALL)
        self.assertEqual(req, sp.RestartRequest('5f0c-11', 'tracking_camera', 3.0, ''))

    def test_every_scope(self):
        for scope in sp.RESTART_SCOPES:
            req = sp.parse_restart_request('id=x\nscope=%s\nrequested=%d' % (scope, WALL), WALL)
            self.assertEqual((req.scope, req.error), (scope, ''))

    def test_refused_texts(self):
        cases = [
            ('', 'no id, no scope, no requested'),
            ('id=a\nscope=slam\n', 'no requested'),
            ('id=a\nscope=\nrequested=1', 'no scope'),
            ('id=a\nscope=slam\nrequested=soon', 'requested=soon is not a time'),
            ('id=a\nscope=slam\nrequested=-5', 'is not a time'),
            ('id=a\nscope=slam\nrequested=nan', 'is not a time'),
            ('id=a\nscope=Slam\nrequested=1', 'unknown scope "Slam"'),
            ('id=a\nscope=slam; reboot\nrequested=1', 'unknown scope'),
            ('id=a\nscope=all\nrequested=1', 'unknown scope "all"'),
            ('id=a\nscope=depth_camera\nrequested=1', 'unknown scope "depth_camera"'),
            ('id=a\nscope=px4_link\nrequested=1', 'unknown scope "px4_link"'),
            ('id=a\nscope=slam\nscope=monitor\nrequested=1', '"scope" twice'),
            ('id=a\nscope=slam\nunit=rover-monitor.service\nrequested=1', 'unknown key "unit"'),
            ('id=a\nscope all\nrequested=1', 'without "="'),
        ]
        for text, error in cases:
            req = sp.parse_restart_request(text, WALL)
            self.assertIn(error, req.error, text)

    def test_id_is_one_bounded_line(self):
        req = sp.parse_restart_request('id=a\tb\x1b' + 'x' * 300 + '\nscope=slam\nrequested=%d'
                                       % WALL, WALL)
        self.assertEqual(req.error, '')
        self.assertLessEqual(len(req.id.encode('utf-8')), sp.REQUEST_ID_MAX_BYTES)
        self.assertTrue(req.id.isprintable())


class TheProcessTakesTheFile(ProcessCase):
    def rig(self):
        rig = Rig(self.fake, os.path.join(self.root, 'run'))
        rig.run(3)
        return rig

    def write(self, rig, text):
        with open(os.path.join(rig.run_dir, 'restart.request'), 'w') as handle:
            handle.write(text)

    def test_taken_carried_out_and_shown(self):
        rig = self.rig()
        self.write(rig, 'id=c-7\nscope=navigation\nrequested=%d\n' % rig.wall)
        rig.run(1)
        self.assertEqual(self.fake.calls(), ['reset-failed ' + NAV2])
        rig.run(1)
        self.assertEqual(self.fake.calls(), ['reset-failed ' + NAV2,
                                             'restart --no-block ' + NAV2])
        self.assertFalse(os.path.exists(os.path.join(rig.run_dir, 'restart.request')))
        self.assertFalse(os.path.exists(os.path.join(rig.run_dir, 'restart.request.taken')))
        fields = rig.state_fields()
        self.assertEqual((fields['state'], fields['acting_on'], fields['action']),
                         ('acting', 'navigation',
                          'restarting navigation (asked from the page)'))
        self.assertTrue(any(line.startswith('restart request c-7 (scope navigation) taken')
                            for line in rig.logs))

    def test_cameras(self):
        rig = self.rig()
        self.write(rig, 'id=c-8\nscope=tracking_camera\nrequested=%d\n' % rig.wall)
        rig.run(1)
        self.assertEqual(self.fake.calls(), ['stop ' + GROUP])
        self.assertEqual(rig.state_fields()['acting_on'], 'tracking_camera')
        rig.run(22)
        self.assertEqual(self.fake.calls(), ['stop ' + GROUP, 'reset-failed ' + GROUP,
                                             'start --no-block ' + GROUP])

    def test_removed_scope_is_refused(self):
        rig = self.rig()
        self.write(rig, 'id=c-10\nscope=all\nrequested=%d\n' % rig.wall)
        rig.run(3)
        self.assertEqual(self.fake.calls(), [])
        self.assertFalse(os.path.exists(os.path.join(rig.run_dir, 'restart.request')))
        self.assertTrue(any('restart request c-10 (scope -) refused: unknown scope "all"' in line
                            for line in rig.logs), rig.logs[-3:])

    def test_refused_file_is_removed_and_logged(self):
        rig = self.rig()
        rig.set('px4.armed', True)
        rig.run(2)
        self.write(rig, 'id=c-9\nscope=slam\nrequested=%d\n' % rig.wall)
        rig.run(3)
        self.assertEqual(self.fake.calls(), [])
        self.assertFalse(os.path.exists(os.path.join(rig.run_dir, 'restart.request')))
        refused = [line for line in rig.logs if 'refused' in line]
        self.assertEqual(len(refused), 1)
        self.assertIn('restart request c-9 (scope slam) refused: armed', refused[0])

    def test_a_link_is_not_followed(self):
        rig = self.rig()
        target = os.path.join(self.root, 'elsewhere')
        with open(target, 'w') as handle:
            handle.write('id=x\nscope=slam\nrequested=%d\n' % rig.wall)
        os.symlink(target, os.path.join(rig.run_dir, 'restart.request'))
        rig.run(1)
        self.assertEqual(self.fake.calls(), [])
        self.assertTrue(any('a symbolic link' in line for line in rig.logs))


if __name__ == '__main__':
    unittest.main()
