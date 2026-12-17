#!/usr/bin/env python3
"""Tests of wait_nav2.py's pure parts (no rclpy): state decision, deadline
handling with a fake clock, and the journal lines.

    python3 -m unittest discover -s scripts/rover_units/tests -v
"""
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import wait_nav2 as wn  # noqa: E402


class FakeClock(object):
    def __init__(self):
        self.t = 100.0

    def now(self):
        return self.t

    def sleep(self, s):
        assert s >= 0, s
        self.t += s


def scripted(clock, answers, cost=0.1):
    """get_state that returns answers[i] at the i-th call (the last one
    repeats); an answer may be a function of wait_s. Each call costs `cost`
    seconds, a NO_ANSWER costs the whole wait_s."""
    calls = []

    def get_state(wait_s):
        assert wait_s > 0, wait_s
        answer = answers[min(len(calls), len(answers) - 1)]
        calls.append((clock.t, wait_s))
        if callable(answer):
            answer = answer(wait_s)
        clock.t += wait_s if answer[0] == wn.NO_ANSWER else cost
        return answer

    return get_state, calls


def run(clock, answers, timeout=240.0, **kw):
    lines = []
    get_state, calls = scripted(clock, answers, kw.pop('cost', 0.1))
    code, last = wn.wait_active(get_state, timeout, now=clock.now, sleep=clock.sleep,
                                log=lines.append, **kw)
    return code, last, lines, calls


class Decision(unittest.TestCase):
    def test_active(self):
        self.assertTrue(wn.is_active('active'))
        self.assertTrue(wn.is_active(' Active '))

    def test_not_active(self):
        for label in ('unconfigured', 'inactive', 'activating', 'configuring',
                      'finalized', '', None):
            self.assertFalse(wn.is_active(label), label)


class Lines(unittest.TestCase):
    def test_active_line_as_before(self):
        self.assertEqual(wn.active_line(), '[wait_for nav2] Nav2 active')

    def test_timeout_line_with_a_state(self):
        self.assertEqual(
            wn.timeout_line('/bt_navigator', 240, 'inactive', True),
            '[wait_for nav2] TIMEOUT: bt_navigator not active after 240s (last state: inactive)')

    def test_timeout_line_service_never_found(self):
        self.assertEqual(
            wn.timeout_line('/bt_navigator', 15, None, False),
            '[wait_for nav2] TIMEOUT: bt_navigator not active after 15s '
            '(last state: unknown (/bt_navigator/get_state not found))')

    def test_timeout_line_service_did_not_answer(self):
        self.assertIn('last state: unknown (no answer from /bt_navigator/get_state)',
                      wn.timeout_line('/bt_navigator', 15, None, True))

    def test_state_line(self):
        self.assertEqual(wn.state_line('/bt_navigator', 'inactive'),
                         '[wait_for nav2] bt_navigator: inactive')


class Deadline(unittest.TestCase):
    def test_seconds_left(self):
        self.assertEqual(wn.seconds_left(1240.0, 1000.5), 239.5)

    def test_deadline_already_passed_is_zero(self):
        self.assertEqual(wn.seconds_left(1000.0, 1003.0), 0.0)

    def test_uptime_reads_proc(self):
        if not os.path.exists('/proc/uptime'):
            self.skipTest('no /proc/uptime')
        self.assertGreater(wn.uptime_s(), 0.0)


class Waiting(unittest.TestCase):
    def test_active_at_once(self):
        clock = FakeClock()
        code, last, lines, calls = run(clock, [(wn.STATE, 'active')])
        self.assertEqual((code, last), (0, 'active'))
        self.assertEqual(lines[-1], '[wait_for nav2] Nav2 active')
        self.assertEqual(len(calls), 1)

    def test_no_service_then_inactive_then_active(self):
        clock = FakeClock()
        answers = [(wn.NO_SERVICE, None)] * 5 + [(wn.STATE, 'inactive')] * 3 + [(wn.STATE, 'active')]
        code, last, lines, calls = run(clock, answers)
        self.assertEqual(code, 0)
        self.assertEqual(len(calls), 9)
        # one line per new state, not per poll
        self.assertEqual(lines, ['[wait_for nav2] bt_navigator: inactive',
                                 '[wait_for nav2] bt_navigator: active',
                                 '[wait_for nav2] Nav2 active'])

    def test_polls_about_once_per_period(self):
        clock = FakeClock()
        _, _, _, calls = run(clock, [(wn.STATE, 'inactive')] * 10 + [(wn.STATE, 'active')])
        starts = [t for t, _ in calls]
        gaps = [b - a for a, b in zip(starts, starts[1:])]
        for gap in gaps:
            self.assertAlmostEqual(gap, 1.0, places=6)

    def test_slow_call_is_no_answer_and_next_call_follows_at_once(self):
        clock = FakeClock()
        answers = [(wn.NO_ANSWER, None), (wn.STATE, 'active')]
        code, _, _, calls = run(clock, answers, call_timeout=5.0)
        self.assertEqual(code, 0)
        self.assertEqual(calls[0][1], 5.0)              # waited call_timeout
        self.assertAlmostEqual(calls[1][0] - calls[0][0], 5.0)   # no extra pause

    def test_timeout_keeps_last_real_state(self):
        clock = FakeClock()
        answers = [(wn.STATE, 'inactive'), (wn.NO_ANSWER, None)]
        code, last, lines, _ = run(clock, answers, timeout=15.0)
        self.assertEqual((code, last), (1, 'inactive'))
        self.assertEqual(lines[-1], '[wait_for nav2] TIMEOUT: bt_navigator not active '
                                    'after 15s (last state: inactive)')

    def test_timeout_with_no_service_ends_at_the_deadline(self):
        clock = FakeClock()
        start = clock.t
        code, last, lines, calls = run(clock, [lambda w: (clock.sleep(w), (wn.NO_SERVICE, None))[1]],
                                       timeout=15.0, cost=0.0)
        self.assertEqual((code, last), (1, None))
        self.assertAlmostEqual(clock.t - start, 15.0)   # not past the deadline
        self.assertIn('not found', lines[-1])
        for _, wait_s in calls:
            self.assertLessEqual(wait_s, 5.0)

    def test_call_wait_never_past_the_deadline(self):
        clock = FakeClock()
        _, _, _, calls = run(clock, [(wn.NO_ANSWER, None)], timeout=7.0, call_timeout=5.0)
        self.assertEqual([w for _, w in calls], [5.0, 2.0])

    def test_total_is_what_the_line_says(self):
        clock = FakeClock()
        _, _, lines, _ = run(clock, [(wn.NO_SERVICE, None)], timeout=3.0, total_s=240.0)
        self.assertIn('not active after 240s', lines[-1])

    def test_zero_timeout_asks_nothing(self):
        clock = FakeClock()
        code, _, lines, calls = run(clock, [(wn.STATE, 'active')], timeout=0.0)
        self.assertEqual((code, len(calls)), (1, 0))
        self.assertIn('TIMEOUT', lines[-1])


if __name__ == '__main__':
    unittest.main()
