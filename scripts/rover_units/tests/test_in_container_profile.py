#!/usr/bin/env python3
"""Tests of the Fast DDS profile in_container.sh gives each rover component: the D435i driver gets
a 16 MiB shared-memory segment, config/fastdds_eth_shm_images.xml in place of the Ethernet +
shared-memory profile and config/fastdds_local_images.xml when there is no profile; every other
component, and the Ethernet-only mode, keep what the entrypoint's hook chose.

    python3 -m unittest discover -s scripts/rover_units/tests -v   (in the dev container)

The hook is a fake in a temporary HOME; the PID file goes to a temporary directory.
"""
import os
import shutil
import subprocess
import tempfile
import unittest
import xml.etree.ElementTree as ET

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.normpath(os.path.join(HERE, '..', '..', '..'))
SCRIPT = os.path.join(REPO, 'scripts', 'rover_units', 'in_container.sh')
CONFIG = os.path.join(REPO, 'config')
NS = {'f': 'http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles'}
ROS_SETUP = '/opt/ros/%s/setup.bash' % os.environ.get('ROS_DISTRO', 'jazzy')


@unittest.skipUnless(os.path.exists(ROS_SETUP), 'needs ROS 2 (run in the dev container)')
class ComponentProfile(unittest.TestCase):
    def setUp(self):
        self.home = tempfile.mkdtemp()
        self.run_dir = tempfile.mkdtemp()

    def tearDown(self):
        shutil.rmtree(self.home)
        shutil.rmtree(self.run_dir)

    def profile_for(self, name, hook_profile):
        with open(os.path.join(self.home, '.fastdds_eth_env.sh'), 'w') as f:
            f.write('unset FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE\n')
            if hook_profile:  # as docker/entrypoint.sh: both names
                f.write('export FASTRTPS_DEFAULT_PROFILES_FILE=%s\n' % hook_profile)
                f.write('export FASTDDS_DEFAULT_PROFILES_FILE=%s\n' % hook_profile)
        env = dict(os.environ, HOME=self.home, ROVER_UNITS_RUN_DIR=self.run_dir)
        r = subprocess.run(['bash', SCRIPT, name, 'bash', '-c', 'echo "P=${FASTRTPS_DEFAULT_PROFILES_FILE:-}"; echo "Q=${FASTDDS_DEFAULT_PROFILES_FILE:-}"'],
                           env=env, capture_output=True, text=True, timeout=60)
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertTrue(os.path.exists(os.path.join(self.run_dir, name + '.pid')))
        p = [l for l in r.stdout.splitlines() if l.startswith('P=')][-1][2:]
        q = [l for l in r.stdout.splitlines() if l.startswith('Q=')][-1][2:]
        self.assertEqual(p, q, 'both profile variables name the same file')
        return p

    def test_the_d435i_driver_gets_the_images_profile(self):
        self.assertEqual(self.profile_for('d435i', os.path.join(CONFIG, 'fastdds_eth_shm.xml')),
                         os.path.join(CONFIG, 'fastdds_eth_shm_images.xml'))

    def test_other_components_keep_the_hook_profile(self):
        for name in ('t265', 'slam', 'nav2', 'monitor', 'base'):
            self.assertEqual(self.profile_for(name, os.path.join(CONFIG, 'fastdds_eth_shm.xml')),
                             os.path.join(CONFIG, 'fastdds_eth_shm.xml'), name)

    def test_without_a_profile_the_d435i_driver_gets_the_local_images_profile(self):
        self.assertEqual(self.profile_for('d435i', ''), os.path.join(CONFIG, 'fastdds_local_images.xml'))
        for name in ('t265', 'slam', 'nav2', 'monitor', 'base'):
            self.assertEqual(self.profile_for(name, ''), '', name)

    def test_the_ethernet_only_mode_is_left_alone(self):
        self.assertEqual(self.profile_for('d435i', os.path.join(CONFIG, 'fastdds_eth_only.xml')),
                         os.path.join(CONFIG, 'fastdds_eth_only.xml'))


class ImagesProfileFile(unittest.TestCase):
    def test_it_is_the_rover_profile_with_a_16_mib_segment(self):
        base = ET.parse(os.path.join(CONFIG, 'fastdds_eth_shm.xml')).getroot()
        images = ET.parse(os.path.join(CONFIG, 'fastdds_eth_shm_images.xml')).getroot()
        shm = [d for d in images.iterfind('.//f:transport_descriptor', NS)
               if d.findtext('f:type', namespaces=NS) == 'SHM']
        self.assertEqual(len(shm), 1)
        self.assertEqual(shm[0].findtext('f:segment_size', namespaces=NS), '16777216')
        shm[0].remove(shm[0].find('f:segment_size', NS))
        canon = lambda e: ET.canonicalize(ET.tostring(e), strip_text=True)
        self.assertEqual(canon(images), canon(base))

    def test_local_images_is_the_builtin_default_with_a_16_mib_segment(self):
        root = ET.parse(os.path.join(CONFIG, 'fastdds_local_images.xml')).getroot()
        kinds = {d.findtext('f:type', namespaces=NS): d for d in root.iterfind('.//f:transport_descriptor', NS)}
        self.assertEqual(sorted(kinds), ['SHM', 'UDPv4'])
        self.assertEqual(kinds['SHM'].findtext('f:segment_size', namespaces=NS), '16777216')
        self.assertEqual([c.tag.split('}')[1] for c in kinds['UDPv4']], ['transport_id', 'type'],
                         'UDPv4 as Fast DDS builds it by default: no interface list, no options')
        part = root.find('f:participant', NS)
        self.assertEqual(part.get('is_default_profile'), 'true')
        self.assertEqual(part.findtext('f:rtps/f:useBuiltinTransports', namespaces=NS), 'false')
        used = [e.text for e in part.iterfind('f:rtps/f:userTransports/f:transport_id', NS)]
        self.assertEqual(sorted(used), sorted(d.findtext('f:transport_id', namespaces=NS) for d in kinds.values()))


if __name__ == '__main__':
    unittest.main()
