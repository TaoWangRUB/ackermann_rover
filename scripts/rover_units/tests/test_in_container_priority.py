#!/usr/bin/env python3
"""Tests of the priority in_container.sh gives each rover component: the D435i driver runs at
nice -10 when the container's nice limit allows it (docker-compose.yml ulimits: nice 30), else at
normal priority with a message; every other component runs at normal priority; the PID file still
names the process that runs the command.

    python3 -m unittest discover -s scripts/rover_units/tests -v   (in the dev container)

The case that needs the limit is skipped where the container was started without it.
"""
import os
import resource
import shutil
import subprocess
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.normpath(os.path.join(HERE, '..', '..', '..'))
SCRIPT = os.path.join(REPO, 'scripts', 'rover_units', 'in_container.sh')
ROS_SETUP = '/opt/ros/%s/setup.bash' % os.environ.get('ROS_DISTRO', 'jazzy')
HARD_NICE = resource.getrlimit(resource.RLIMIT_NICE)[1]


@unittest.skipUnless(os.path.exists(ROS_SETUP), 'needs ROS 2 (run in the dev container)')
class ComponentPriority(unittest.TestCase):
    def setUp(self):
        self.home = tempfile.mkdtemp()
        self.run_dir = tempfile.mkdtemp()
        open(os.path.join(self.home, '.fastdds_eth_env.sh'), 'w').close()

    def tearDown(self):
        shutil.rmtree(self.home)
        shutil.rmtree(self.run_dir)

    def run_as(self, name, soft_limit):
        env = dict(os.environ, HOME=self.home, ROVER_UNITS_RUN_DIR=self.run_dir)
        r = subprocess.run(
            ['bash', '-c', 'ulimit -S -e %d && exec bash "$0" "$1" bash -c \'echo "N=$(nice) P=$$"\''
             % soft_limit, SCRIPT, name],
            env=env, capture_output=True, text=True, timeout=60)
        self.assertEqual(r.returncode, 0, r.stderr)
        out = dict(kv.split('=', 1) for kv in r.stdout.splitlines()[-1].split())
        with open(os.path.join(self.run_dir, name + '.pid')) as f:
            self.assertEqual(f.read().strip(), out['P'], 'the PID file names the running command')
        return int(out['N']), r.stdout + r.stderr

    @unittest.skipUnless(HARD_NICE >= 30, 'the container was started without the nice limit')
    def test_the_d435i_driver_runs_at_nice_minus_10(self):
        nice, out = self.run_as('d435i', 30)
        self.assertEqual(nice, -10)
        self.assertIn('nice -10', out)

    def test_without_the_limit_it_runs_at_normal_priority_and_says_so(self):
        nice, out = self.run_as('d435i', 0)
        self.assertEqual(nice, 0)
        self.assertIn('runs at normal priority', out)

    def test_other_components_run_at_normal_priority(self):
        for name in ('t265', 'slam', 'nav2', 'monitor', 'base'):
            nice, out = self.run_as(name, min(30, HARD_NICE))
            self.assertEqual(nice, 0, name)
            self.assertNotIn('nice -10', out, name)


if __name__ == '__main__':
    unittest.main()
