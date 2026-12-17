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
    CONTAINER, D435I, MONITOR, NAV2, SLAM, T265, XRCE, Rover)
from test_supervisor_process import ProcessCase, Rig  # noqa: E402

WALL = 1795000000.0
GROUP = 'rover-t265.service rover-d435i.service rover-slam.service rover-nav2.service'
# Every unit of UNITS but the container and the monitor, in the table's order.
STACK = ('rover-base.service rover-xrce.service rover-mavlink.service '
         'rover-px4-hw-monitor.service rover-px4-bringup.service rover-t265.service '
         'rover-d435i.service rover-slam.service rover-nav2.service rover-recorder.service')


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

    def test_all(self):
        action = self.taken('all')
        self.assertEqual(commands(action), ['stop ' + STACK, 'wait 20 s',
                                            'start --no-block ' + STACK])
        self.assertEqual((action.part, action.settle_s), ('stack', 480.0))
        self.assertEqual(action.text, 'restarting the rover software (asked from the page)')
        self.assertEqual(action.affects, ('base', 'px4_link', 'mavlink', 'px4_hw_monitor',
                                          'drive_mode', 'tracking_camera', 'depth_camera',
                                          'slam', 'navigation', 'recorder'))
        for name in (CONTAINER, MONITOR):
            for step in action.steps:
                self.assertNotIn(name, step.args)

    def test_all_resets_a_failed_unit_first(self):
        rover = Rover()
        rover.unit('rover-recorder.service', active='failed', sub='failed', result='exit-code')
        rover.run(3)
        action = ask(rover, request('all')).action
        self.assertEqual(commands(action)[0], 'reset-failed rover-recorder.service')
        self.assertEqual(commands(action)[1:], ['stop ' + STACK, 'wait 20 s',
                                                'start --no-block ' + STACK])

    def test_all_leaves_out_units_that_are_not_installed(self):
        rover = Rover()
        del rover.units['rover-mavlink.service']
        rover.unit('rover-px4-hw-monitor.service', load='not-found', active='inactive',
                   sub='dead')
        rover.run(3)
        action = ask(rover, request('all')).action
        stack = STACK.replace('rover-mavlink.service ', '').replace(
            'rover-px4-hw-monitor.service ', '')
        self.assertEqual(commands(action), ['stop ' + stack, 'wait 20 s',
                                            'start --no-block ' + stack])

    def test_tracking_camera_is_the_t265_group_action(self):
        action = self.taken('tracking_camera')
        self.assertEqual(commands(action), ['stop ' + GROUP, 'wait 20 s',
                                            'start --no-block ' + GROUP])
        self.assertEqual((action.part, action.settle_s, action.affects),
                         ('tracking_camera', 480.0, ('depth_camera', 'slam', 'navigation')))

    def test_depth_camera(self):
        action = self.taken('depth_camera')
        self.assertEqual(commands(action), ['restart --no-block ' + D435I])
        self.assertEqual((action.part, action.settle_s, action.affects),
                         ('depth_camera', 60.0, ('slam', 'navigation')))

    def test_slam(self):
        action = self.taken('slam')
        self.assertEqual(commands(action), ['restart --no-block ' + SLAM])
        self.assertEqual((action.settle_s, action.affects), (420.0, ('navigation',)))

    def test_navigation(self):
        action = self.taken('navigation')
        self.assertEqual(commands(action), ['restart --no-block ' + NAV2])
        self.assertEqual((action.settle_s, action.affects), (270.0, ()))

    def test_px4_link(self):
        action = self.taken('px4_link')
        self.assertEqual(commands(action), ['restart --no-block ' + XRCE])
        self.assertEqual((action.settle_s, action.affects), (90.0, ('drive_mode',)))

    def test_a_failed_unit_is_reset_and_started(self):
        rover = Rover()
        rover.unit(D435I, active='failed', sub='failed', result='start-limit-hit')
        rover.run(3)
        action = ask(rover, request('depth_camera')).action
        self.assertEqual(commands(action), ['reset-failed ' + D435I,
                                            'start --no-block ' + D435I])

    def test_the_table(self):
        self.assertEqual(list(sp.RESTART_SCOPES), ['all', 'tracking_camera', 'depth_camera',
                                                   'slam', 'navigation', 'px4_link'])
        parts = set(u.part for u in sp.UNITS)
        for scope, part in sp.RESTART_SCOPES.items():
            self.assertTrue(part == sp.STACK_PART or part in parts, scope)
        self.assertNotIn('monitor', sp.RESTART_SCOPES.values())
        self.assertNotIn('container', sp.RESTART_SCOPES.values())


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
        self.assert_refused(rover, request('depth_camera'), 'armed')

    def test_was_armed_and_flight_controller_silent(self):
        rover = Rover()
        rover.set('px4.armed', True)
        rover.run(3)
        rover.set('px4.connected', False)
        rover.run(3)
        self.assert_refused(rover, request('all'), 'was armed')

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
        self.assert_refused(rover, request('depth_camera'), 'mode dry-run')

    def test_unknown_scope(self):
        rover = Rover()
        rover.run(3)
        req = sp.parse_restart_request('id=a\nscope=monitor\nrequested=%d\n' % WALL, WALL)
        self.assert_refused(rover, req, 'unknown scope "monitor"')

    def test_stale_and_from_the_future(self):
        for age in (61.0, -61.0, None):
            rover = Rover()
            rover.run(3)
            self.assert_refused(rover, request('depth_camera', age=age), 'ago')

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
        d = ask(rover, request('depth_camera'))
        self.assertIsNone(d.action)
        self.assertIn('an action is running', d.logs[0])

    def test_while_a_requested_action_runs(self):
        rover = Rover()
        rover.run(3)
        self.assertIsNotNone(ask(rover, request('all')).action)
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
        ask(rover, request('depth_camera'))
        self.assertEqual(rover.policy.attempts, {})
        self.assertIn('slam', rover.policy.gave_up)
        # Its settle time over, the automatic ladder still has both its tries.
        rover.run(70)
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
        d = ask(rover, request('px4_link'))
        self.assertEqual(commands(d.action), ['restart --no-block ' + XRCE])

    def test_settle_time_and_state_of_the_whole_stack(self):
        rover = Rover()
        rover.run(3)
        d = ask(rover, request('all'))
        self.assertEqual((d.state.state, d.state.acting_on), ('acting', 'stack'))
        self.assertEqual(d.state.action, 'restarting the rover software (asked from the page)')
        rover.run(25)       # the 20 s pause and the start
        held = rover.policy.hold_until
        for part in d.action.affects + ('stack',):
            self.assertGreater(held[part], rover.now + 400.0, part)
        self.assertNotIn('monitor', held)
        # All parts are good again in this fake: it shows for SHOW_ACTION_S, then not.
        rover.run(6)
        self.assertEqual(rover.last.state.acting_on, '')

    def test_shown_while_a_part_is_not_good_again(self):
        rover = Rover()
        rover.run(3)
        ask(rover, request('all'))
        rover.set('nav2.available', False)
        rover.run(60)
        self.assertEqual(rover.last.state.acting_on, 'stack')

    def test_steps_hold_while_armed(self):
        rig_rover = Rover()
        rig_rover.run(3)
        d = ask(rig_rover, request('all'))
        rig_rover.set('px4.armed', True)
        d = rig_rover.tick()
        self.assertEqual(d.state.hold, 'armed')
        self.assertEqual(d.state.acting_on, 'stack')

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
            'id=5f0c-11\nscope=depth_camera\nrequested=%d\n' % (WALL - 3), WALL)
        self.assertEqual(req, sp.RestartRequest('5f0c-11', 'depth_camera', 3.0, ''))

    def test_every_scope(self):
        for scope in sp.RESTART_SCOPES:
            req = sp.parse_restart_request('id=x\nscope=%s\nrequested=%d' % (scope, WALL), WALL)
            self.assertEqual((req.scope, req.error), (scope, ''))

    def test_refused_texts(self):
        cases = [
            ('', 'no id, no scope, no requested'),
            ('id=a\nscope=all\n', 'no requested'),
            ('id=a\nscope=\nrequested=1', 'no scope'),
            ('id=a\nscope=all\nrequested=soon', 'requested=soon is not a time'),
            ('id=a\nscope=all\nrequested=-5', 'is not a time'),
            ('id=a\nscope=all\nrequested=nan', 'is not a time'),
            ('id=a\nscope=All\nrequested=1', 'unknown scope "All"'),
            ('id=a\nscope=all; reboot\nrequested=1', 'unknown scope'),
            ('id=a\nscope=all\nscope=monitor\nrequested=1', '"scope" twice'),
            ('id=a\nscope=all\nunit=rover-monitor.service\nrequested=1', 'unknown key "unit"'),
            ('id=a\nscope all\nrequested=1', 'without "="'),
        ]
        for text, error in cases:
            req = sp.parse_restart_request(text, WALL)
            self.assertIn(error, req.error, text)

    def test_id_is_one_bounded_line(self):
        req = sp.parse_restart_request('id=a\tb\x1b' + 'x' * 300 + '\nscope=all\nrequested=%d'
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
        self.write(rig, 'id=c-7\nscope=depth_camera\nrequested=%d\n' % rig.wall)
        rig.run(1)
        self.assertEqual(self.fake.calls(), ['restart --no-block ' + D435I])
        self.assertFalse(os.path.exists(os.path.join(rig.run_dir, 'restart.request')))
        self.assertFalse(os.path.exists(os.path.join(rig.run_dir, 'restart.request.taken')))
        fields = rig.state_fields()
        self.assertEqual((fields['state'], fields['acting_on'], fields['action']),
                         ('acting', 'depth_camera',
                          'restarting the depth camera (asked from the page)'))
        self.assertTrue(any(line.startswith('restart request c-7 (scope depth_camera) taken')
                            for line in rig.logs))

    def test_whole_stack(self):
        rig = self.rig()
        self.write(rig, 'id=c-8\nscope=all\nrequested=%d\n' % rig.wall)
        rig.run(1)
        self.assertEqual(self.fake.calls(), ['stop ' + STACK])
        self.assertEqual(rig.state_fields()['acting_on'], 'stack')
        rig.run(22)
        self.assertEqual(self.fake.calls(), ['stop ' + STACK, 'start --no-block ' + STACK])

    def test_refused_file_is_removed_and_logged(self):
        rig = self.rig()
        rig.set('px4.armed', True)
        rig.run(2)
        self.write(rig, 'id=c-9\nscope=all\nrequested=%d\n' % rig.wall)
        rig.run(3)
        self.assertEqual(self.fake.calls(), [])
        self.assertFalse(os.path.exists(os.path.join(rig.run_dir, 'restart.request')))
        refused = [line for line in rig.logs if 'refused' in line]
        self.assertEqual(len(refused), 1)
        self.assertIn('restart request c-9 (scope all) refused: armed', refused[0])

    def test_a_link_is_not_followed(self):
        rig = self.rig()
        target = os.path.join(self.root, 'elsewhere')
        with open(target, 'w') as handle:
            handle.write('id=x\nscope=all\nrequested=%d\n' % rig.wall)
        os.symlink(target, os.path.join(rig.run_dir, 'restart.request'))
        rig.run(1)
        self.assertEqual(self.fake.calls(), [])
        self.assertTrue(any('a symbolic link' in line for line in rig.logs))


if __name__ == '__main__':
    unittest.main()
