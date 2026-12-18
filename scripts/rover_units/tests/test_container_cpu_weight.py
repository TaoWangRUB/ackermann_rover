#!/usr/bin/env python3
"""Tests of container_cpu_weight.sh, which raises the cpu.shares of Docker's cgroup v1 group,
against a fake /sys/fs/cgroup (ROVER_CGROUP_ROOT), and of the unit line that runs it.

    python3 -m unittest discover -s scripts/rover_units/tests -v

Nothing here reads or writes the real /sys/fs/cgroup.
"""
import os
import shutil
import subprocess
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPT = os.path.join(HERE, '..', 'container_cpu_weight.sh')
UNIT = os.path.join(HERE, '..', '..', 'systemd', 'units', 'rover-container.service.in')


class ContainerCpuWeight(unittest.TestCase):
    def setUp(self):
        self.root = tempfile.mkdtemp()

    def tearDown(self):
        shutil.rmtree(self.root)

    def group(self, controller, shares='1024'):
        d = os.path.join(self.root, controller, 'docker')
        os.makedirs(d)
        path = os.path.join(d, 'cpu.shares')
        with open(path, 'w') as f:
            f.write(shares + '\n')
        return path

    def run_script(self):
        env = dict(os.environ, ROVER_CGROUP_ROOT=self.root)
        return subprocess.run(['bash', SCRIPT], env=env, capture_output=True, text=True, timeout=10)

    @staticmethod
    def read(path):
        with open(path) as f:
            return f.read().strip()

    def test_raises_the_docker_group_on_cgroup_v1(self):
        path = self.group('cpu,cpuacct')
        r = self.run_script()
        self.assertEqual(r.returncode, 0)
        self.assertEqual(self.read(path), '24576')
        self.assertIn('1024 -> 24576', r.stdout)

    def test_finds_the_group_under_a_plain_cpu_directory(self):
        path = self.group('cpu')
        self.assertEqual(self.run_script().returncode, 0)
        self.assertEqual(self.read(path), '24576')

    def test_a_second_run_changes_nothing(self):
        path = self.group('cpu,cpuacct')
        self.run_script()
        r = self.run_script()
        self.assertEqual(r.returncode, 0)
        self.assertEqual(self.read(path), '24576')
        self.assertIn('already 24576', r.stdout)

    def test_without_a_docker_group_it_changes_nothing_and_succeeds(self):
        os.makedirs(os.path.join(self.root, 'cpu,cpuacct', 'system.slice'))
        r = self.run_script()
        self.assertEqual(r.returncode, 0)
        self.assertIn('no /docker group', r.stdout)
        self.assertEqual(os.listdir(os.path.join(self.root, 'cpu,cpuacct')), ['system.slice'])

    def test_on_cgroup_v2_it_changes_nothing_and_succeeds(self):
        with open(os.path.join(self.root, 'cgroup.controllers'), 'w') as f:
            f.write('cpu io memory pids\n')
        path = self.group('cpu,cpuacct')  # never written on v2, even if such a file exists
        r = self.run_script()
        self.assertEqual(r.returncode, 0)
        self.assertIn('cgroup v2', r.stdout)
        self.assertEqual(self.read(path), '1024')

    @unittest.skipIf(os.geteuid() == 0, 'root can write a read-only file')
    def test_a_refused_write_is_reported_and_does_not_fail_the_unit(self):
        path = self.group('cpu,cpuacct')
        os.chmod(path, 0o444)
        r = self.run_script()
        self.assertEqual(r.returncode, 0)
        self.assertIn('WARNING: could not set', r.stdout)
        self.assertEqual(self.read(path), '1024')

    def test_the_container_unit_runs_it_as_root_and_ignores_its_failure(self):
        with open(UNIT) as f:
            lines = [l.strip() for l in f]
        self.assertIn('ExecStartPost=-+@REPO@/scripts/rover_units/container_cpu_weight.sh', lines)
        # after the gate that waits for the container: /docker exists only once a container runs
        self.assertLess(lines.index('ExecStart=@REPO@/scripts/rover_units/wait_for.sh container --timeout 300'),
                        lines.index('ExecStartPost=-+@REPO@/scripts/rover_units/container_cpu_weight.sh'))


if __name__ == '__main__':
    unittest.main()
