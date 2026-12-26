#!/usr/bin/env python3
"""Tests of slam_map.sh, which chooses the map rover-slam starts with: a new one after power-on,
the same one after every later restart, a new one again when a run on the kept map failed. And of
the lines of rover-slam.service.in that call it.

    python3 -m unittest discover -s scripts/rover_units/tests -v

Everything happens in temporary folders; a power-off is an emptied run folder (/dev/shm/rover_units
on the rover).
"""
import os
import shutil
import sqlite3
import subprocess
import tempfile
import time
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.normpath(os.path.join(HERE, '..', '..', '..'))
SCRIPT = os.path.join(REPO, 'scripts', 'rover_units', 'slam_map.sh')
UNIT = os.path.join(REPO, 'scripts', 'systemd', 'units', 'rover-slam.service.in')


class SlamMapCase(unittest.TestCase):
    def setUp(self):
        self.root = tempfile.mkdtemp()
        self.run_dir = os.path.join(self.root, 'run')
        self.map_dir = os.path.join(self.root, 'map')
        self.backups = os.path.join(self.map_dir, 'previous')
        self.db = os.path.join(self.map_dir, 'rover.db')
        os.makedirs(self.run_dir)
        os.makedirs(self.map_dir)
        self.procs = []

    def tearDown(self):
        for proc in self.procs:
            proc.kill()
            proc.wait()
        os.chmod(self.map_dir, 0o755)
        shutil.rmtree(self.root)

    def call(self, *args, **env):
        full = dict(os.environ, ROVER_UNITS_RUN_DIR=self.run_dir, ROVER_SLAM_MAP_DIR=self.map_dir)
        full.pop('ROVER_RTABMAP_DELETE_DB', None)
        for name in ('SERVICE_RESULT', 'EXIT_CODE', 'EXIT_STATUS', 'ROVER_SLAM_MAP_KEEP_BYTES'):
            full.pop(name, None)
        full.update(env)
        r = subprocess.run([SCRIPT] + list(args), env=full, stdout=subprocess.PIPE,
                           stderr=subprocess.STDOUT, universal_newlines=True, timeout=20)
        return r.returncode, r.stdout

    def prepare(self, mode=None):
        env = {} if mode is None else {'ROVER_RTABMAP_DELETE_DB': mode}
        code, out = self.call('prepare', **env)
        self.assertEqual(code, 0, out)
        return out

    def write_map(self, text, mtime=None):
        """A map file with the parts of RTAB-Map's that matter here; `text` says which one it is."""
        if os.path.exists(self.db):
            os.remove(self.db)
        con = sqlite3.connect(self.db)
        con.execute('CREATE TABLE Node (id INTEGER, label TEXT)')
        con.execute('INSERT INTO Node VALUES (1, ?)', (text,))
        con.execute('CREATE TABLE Admin (version TEXT, opt_ids BLOB, opt_poses BLOB, '
                    'opt_last_localization BLOB, opt_map BLOB)')
        con.execute("INSERT INTO Admin VALUES ('0.22.1', x'01', x'02', x'03', x'04')")
        con.commit()
        con.close()
        if mtime is not None:
            os.utime(self.db, (mtime, mtime))

    @staticmethod
    def text_of(path):
        con = sqlite3.connect(path)
        try:
            return con.execute('SELECT label FROM Node').fetchone()[0]
        finally:
            con.close()

    def placement(self):
        con = sqlite3.connect(self.db)
        try:
            return con.execute('SELECT * FROM Admin').fetchall()
        finally:
            con.close()

    def map_text(self):
        return self.text_of(self.db) if os.path.exists(self.db) else None

    def backup_texts(self):
        if not os.path.isdir(self.backups):
            return []
        return [self.text_of(os.path.join(self.backups, name))
                for name in sorted(os.listdir(self.backups))
                if name.startswith('rover_') and name.endswith('.db')]

    def rtabmap_runs(self):
        """A launch with a child called rtabmap, as unit_exec.sh starts it."""
        binary = os.path.join(self.root, 'rtabmap')
        if not os.path.exists(binary):
            shutil.copy(shutil.which('sleep'), binary)
        proc = subprocess.Popen(['bash', '-c', '"%s" 60 & sleep 60; true' % binary],
                                preexec_fn=os.setsid)
        self.procs.append(proc)
        self.addCleanup(subprocess.call, ['pkill', '-KILL', '-s', str(proc.pid)])
        with open(os.path.join(self.run_dir, 'slam.pid'), 'w') as handle:
            handle.write('%d\n' % proc.pid)
        for _ in range(50):
            if subprocess.call(['pgrep', '-P', str(proc.pid), '-x', 'rtabmap'],
                               stdout=subprocess.DEVNULL) == 0:
                return proc
            time.sleep(0.05)
        self.fail('the fake rtabmap did not start')

    def run_ok(self, text):
        """One run of mapping that writes `text` and is stopped normally."""
        self.write_map(text)
        self.rtabmap_runs()
        self.assertEqual(self.call('stopping')[0], 0)
        self.assertEqual(self.call('ended', SERVICE_RESULT='success')[0], 0)

    def run_fails(self, text, result='exit-code'):
        self.write_map(text)
        self.assertEqual(self.call('ended', SERVICE_RESULT=result)[0], 0)

    def power_off(self):
        shutil.rmtree(self.run_dir)


class WhichMap(SlamMapCase):
    def test_first_start_after_power_on_moves_the_old_map_aside(self):
        self.write_map('yesterday', mtime=time.mktime((2026, 12, 19, 17, 5, 9, 0, 0, -1)))
        out = self.prepare()
        self.assertIn('new map (first start since power-on)', out)
        self.assertIsNone(self.map_text())
        self.assertEqual(os.listdir(self.backups), ['rover_20261219_170509.db'])
        self.assertEqual(self.backup_texts(), ['yesterday'])

    def test_every_later_restart_keeps_the_map(self):
        self.prepare()
        for text in ('a', 'ab', 'abc'):
            self.run_ok(text)
            self.assertIn('the map is kept', self.prepare())
            self.assertEqual(self.map_text(), text)
        self.assertEqual(self.backup_texts(), [])

    def test_a_power_off_begins_a_new_map(self):
        self.prepare()
        self.run_ok('a')
        self.power_off()
        self.assertIn('first start since power-on', self.prepare())
        self.assertIsNone(self.map_text())
        self.assertEqual(self.backup_texts(), ['a'])

    def test_a_first_fault_keeps_the_map_a_second_one_on_it_does_not(self):
        self.prepare()
        self.run_fails('a')
        self.assertIn('the map is kept', self.prepare())
        self.run_fails('a, kept')
        self.assertIn('new map (mapping failed on the kept map)', self.prepare())
        self.assertIsNone(self.map_text())
        self.assertEqual(self.backup_texts(), ['a, kept'])
        self.run_ok('b')
        self.assertIn('the map is kept', self.prepare())

    def test_rtabmap_dead_below_a_running_launch_counts_as_a_fault(self):
        self.prepare()
        self.run_ok('a')
        self.prepare()
        proc = self.rtabmap_runs()
        subprocess.call(['pkill', '-KILL', '-P', str(proc.pid), '-x', 'rtabmap'])
        time.sleep(0.2)
        self.assertIn('not running any more', self.call('stopping')[1])
        self.call('ended', SERVICE_RESULT='success')     # systemd sees a normal stop
        self.assertIn('mapping failed on the kept map', self.prepare())

    def test_a_stop_while_waiting_for_the_first_map_is_no_fault(self):
        # ExecStartPost gets SIGTERM then: "signal" for systemd 245 and 255, "success" for 237.
        self.prepare()
        self.run_ok('a')
        self.prepare()
        for code, status in (('killed', 'TERM'), ('exited', '0'), ('exited', '143')):   # the launch's
            self.call('ended', SERVICE_RESULT='signal', EXIT_CODE=code, EXIT_STATUS=status)
            self.assertIn('the map is kept', self.prepare())
        for code, status in (('killed', 'KILL'), ('dumped', 'SEGV'), ('dumped', 'ABRT')):
            self.call('ended', SERVICE_RESULT='signal', EXIT_CODE=code, EXIT_STATUS=status)
            self.assertIn('mapping failed on the kept map', self.prepare())
            self.run_ok('b')
            self.prepare()

    def test_an_ended_wait_for_odometry_changes_nothing(self):
        self.prepare()
        self.run_ok('a')
        self.prepare()
        self.run_ok('ab')
        # Stopped, or failed, before `prepare`: no run of mapping.
        self.call('ended', SERVICE_RESULT='exit-code')
        self.assertIn('the map is kept', self.prepare())

    def test_new_by_hand_is_for_one_start(self):
        self.prepare()
        self.run_ok('a')
        self.assertEqual(self.call('new')[0], 0)
        self.assertIn('asked for', self.prepare())
        self.assertEqual(self.backup_texts(), ['a'])
        self.run_ok('b')
        self.assertIn('the map is kept', self.prepare())


class KeptMap(SlamMapCase):
    def test_it_goes_on_without_the_saved_placement(self):
        # With it RTAB-Map would put the old places where odometry counted from before.
        self.prepare()
        self.run_ok('a')
        self.assertEqual(self.placement(), [('0.22.1', b'\x01', b'\x02', b'\x03', b'\x04')])
        self.prepare()
        self.assertEqual(self.placement(), [('0.22.1', None, None, None, None)])
        self.assertEqual(self.map_text(), 'a')

    def test_also_with_false_after_a_power_off(self):
        self.write_map('home')
        self.prepare('false')
        self.assertEqual(self.placement(), [('0.22.1', None, None, None, None)])

    def test_a_replaced_map_is_backed_up_untouched(self):
        self.write_map('yesterday')
        self.prepare()
        os.rename(os.path.join(self.backups, os.listdir(self.backups)[0]), self.db)
        self.assertEqual(self.placement(), [('0.22.1', b'\x01', b'\x02', b'\x03', b'\x04')])

    def test_a_damaged_file_is_set_aside(self):
        self.prepare()
        self.run_ok('a')
        with open(self.db, 'w') as handle:
            handle.write('not a database' * 100)
        out = self.prepare()
        self.assertIn('new map (the map file cannot be used)', out)
        self.assertFalse(os.path.exists(self.db))
        self.assertEqual(len(os.listdir(self.backups)), 1)

    def test_a_damaged_file_stays_with_false(self):
        with open(self.db, 'w') as handle:
            handle.write('not a database' * 100)
        self.assertIn('the map is kept', self.prepare('false'))
        self.assertTrue(os.path.exists(self.db))


class Setting(SlamMapCase):
    def test_true_is_a_new_map_every_time(self):
        self.prepare('true')
        self.run_ok('a')
        self.assertIn('ROVER_RTABMAP_DELETE_DB=true', self.prepare('true'))
        self.assertEqual(self.backup_texts(), ['a'])

    def test_false_keeps_it_over_a_power_off_and_after_faults(self):
        self.write_map('home')
        self.assertIn('the map is kept', self.prepare('false'))
        self.run_fails('home')
        self.power_off()
        self.assertIn('the map is kept', self.prepare('false'))
        self.run_fails('home')
        self.assertIn('the map is kept', self.prepare('false'))
        self.assertEqual(self.map_text(), 'home')

    def test_another_value_is_boot_and_says_so(self):
        self.write_map('a')
        out = self.prepare('yes')
        self.assertIn("'yes' is not boot, true or false", out)
        self.assertIn('first start since power-on', out)


class Backups(SlamMapCase):
    def test_the_newest_ten_stay_and_other_files_are_left_alone(self):
        os.makedirs(self.backups)
        mine = os.path.join(self.backups, 'kitchen.db')
        beside = os.path.join(self.map_dir, 'rover.db.from_april')
        for path in (mine, beside):
            open(path, 'w').close()
            os.utime(path, (1, 1))
        for i in range(13):
            self.write_map('map %02d' % i, mtime=1700000000 + 60 * i)
            self.prepare('true')
        names = [n for n in os.listdir(self.backups) if n.startswith('rover_')]
        self.assertEqual(len(names), 10)
        texts = self.backup_texts()
        self.assertIn('map 12', texts)
        self.assertIn('map 03', texts)
        self.assertNotIn('map 02', texts)
        self.assertTrue(os.path.exists(mine))
        self.assertTrue(os.path.exists(beside))

    def test_the_map_just_moved_stays_even_with_an_old_clock(self):
        # A Jetson without a clock battery starts in the past until the network sets the time.
        for i in range(10):
            self.write_map('map %d' % i, mtime=1700000000 + 60 * i)
            self.prepare('true')
        self.write_map('written in the past', mtime=1000)
        self.prepare('true')
        self.assertIn('written in the past', self.backup_texts())
        self.assertEqual(len(self.backup_texts()), 10)

    def test_the_size_limit_removes_the_oldest_but_never_the_newest(self):
        self.write_map('size')
        size = os.path.getsize(self.db)
        for i in range(5):
            self.write_map('map %d' % i, mtime=1700000000 + 60 * i)
            self.call('prepare', ROVER_RTABMAP_DELETE_DB='true',
                      ROVER_SLAM_MAP_KEEP_BYTES=str(3 * size))
        self.assertEqual(self.backup_texts(), ['map 2', 'map 3', 'map 4'])
        self.write_map('map 5', mtime=1700000300)
        self.call('prepare', ROVER_RTABMAP_DELETE_DB='true', ROVER_SLAM_MAP_KEEP_BYTES='1')
        self.assertEqual(self.backup_texts(), ['map 5'])

    def test_two_maps_of_the_same_second_both_stay(self):
        for text in ('a', 'b', 'c'):
            self.write_map(text, mtime=1700000000)
            self.prepare('true')
        self.assertEqual(sorted(self.backup_texts()), ['a', 'b', 'c'])

    def test_sqlite_side_files_go_along(self):
        self.write_map('a', mtime=1700000000)
        with open(self.db + '-journal', 'w') as handle:
            handle.write('j')
        self.prepare()
        self.assertFalse(os.path.exists(self.db + '-journal'))
        self.assertEqual(len([n for n in os.listdir(self.backups) if n.endswith('.db-journal')]), 1)


class NeverInTheWay(SlamMapCase):
    @unittest.skipIf(os.geteuid() == 0, 'root may write anywhere')
    def test_a_map_folder_it_cannot_write(self):
        self.write_map('a')
        os.chmod(self.map_dir, 0o555)
        out = self.prepare()
        self.assertIn('mapping goes on with the old map', out)
        self.assertEqual(self.map_text(), 'a')

    def test_an_old_map_that_cannot_be_moved_starts_a_new_section(self):
        self.write_map('a')
        open(self.backups, 'w').close()     # a file where the folder should be
        self.assertIn('mapping goes on with the old map', self.prepare())
        self.assertEqual(self.placement(), [('0.22.1', None, None, None, None)])

    def test_no_map_folder_and_no_run_folder(self):
        shutil.rmtree(self.map_dir)
        shutil.rmtree(self.run_dir)
        self.assertIn('there is no map file', self.prepare())
        os.makedirs(self.map_dir)

    def test_a_damaged_state_file(self):
        self.write_map('a')
        with open(os.path.join(self.run_dir, 'slam_map.state'), 'wb') as handle:
            handle.write(b'\x00\xffrubbish\n')
        self.assertIn('new map', self.prepare())
        self.assertEqual(self.backup_texts(), ['a'])

    def test_a_wrong_argument_is_an_error(self):
        self.assertEqual(self.call('erase')[0], 2)


class Unit(unittest.TestCase):
    def setUp(self):
        with open(UNIT) as handle:
            self.lines = [line.strip() for line in handle]

    def index(self, start, part):
        hits = [i for i, l in enumerate(self.lines) if l.startswith(start) and part in l]
        self.assertEqual(len(hits), 1, '%s ... %s' % (start, part))
        return hits[0]

    def test_the_default_is_boot_and_rtabmap_deletes_nothing(self):
        self.assertIn('ROVER_RTABMAP_DELETE_DB=boot', ' '.join(self.lines))
        self.assertIn(' delete_db_on_start:=false ', self.lines[self.index('ExecStart=', 'robot_bringup')])

    def test_the_order_of_the_steps(self):
        self.assertLess(self.index('ExecStartPre=', 'unit_gate.sh slam'),
                        self.index('ExecStartPre=-', 'slam_map.sh prepare'))
        self.assertLess(self.index('ExecStop=-', 'slam_map.sh stopping'),
                        self.index('ExecStop=@', 'unit_stop.sh slam'))
        self.index('ExecStopPost=-', 'slam_map.sh ended')


if __name__ == '__main__':
    unittest.main()
