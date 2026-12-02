# Copyright (c) 2026 atinfinity
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
R2 counts of the received point clouds on /diagnostics, "glim_localization: input".

Headless; no display.

Inputs come from scripts/test_colcon.sh (see there), through environment variables:
  GLIM_R1_BAG   the bag made by scripts/replay_to_bag.py; only /points is used
  GLIM_R1_DATA  the replay dataset the bag was made from
  GLIM_R1_MAP   the map dump of the same scene

The test sends the clouds itself, without the IMU data (nothing is estimated; the clouds are
counted when they arrive) and reliably, so no cloud is lost other than the ones it leaves out. It
waits for the entry with the expected count, and no step waits for a time: a deadline only fails
the test.
  1. An entry without clouds: received 0, no first stamp.
  2. Clouds 0 to 40 without the LOST ones: all received, the missing scans counted, and the
     warning on lost clouds logged once (checked after shutdown).
  3. Clouds 0 to 5 again (stamps that go back, rejected by TimeKeeper): received, no gap counted.
  4. Deactivate and activate: the counts start again.
Every entry is OK.
"""
import os
import re
import sys
import unittest

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
import launch
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import launch_testing.markers
from lifecycle_msgs.msg import Transition
import pytest
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import r2_helpers  # noqa: E402, I100

ENTRY = 'glim_localization: input'
LAST = 40
# One gap in the first window of 21 periods, one after it. Five missing scans of 41: above the 5
# and the 2 % of the warning on lost clouds (MissingCloudWatch)
LOST = (10, 30, 31, 32, 33)
AGAIN = 6
WARNING = re.compile(
    r'%d point clouds on /points missing by stamp in the last \d+ s \(\d+ received; warns '
    r'above 2 %%, at most every 60 s;.*points_qos\.reliability to reliable.*Fast DDS' % len(LOST))


@pytest.mark.launch_test
@launch_testing.markers.keep_alive
def generate_test_description():
    r2_helpers.require_env('GLIM_R1_BAG')
    r2_helpers.require_env('GLIM_R1_DATA')
    # The wall clock: the entry does not depend on /clock
    proc = r2_helpers.node_process(
        r2_helpers.make_config_dir(), r2_helpers.require_env('GLIM_R1_MAP'),
        ['-p', 'use_sim_time:=false'])
    return launch.LaunchDescription([proc, launch_testing.actions.ReadyToTest()]), {'proc': proc}


class TestR2InputReport(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.client = r2_helpers.R2Client(
            'r2_input_report_test_client', r2_helpers.require_env('GLIM_R1_DATA'))
        cls.entries = []

        def on_diagnostics(msg):
            cls.entries.extend(
                (s.level, {kv.key: kv.value for kv in s.values}, s.message)
                for s in msg.status if s.name == ENTRY)

        cls.client.node.create_subscription(
            DiagnosticArray, '/diagnostics', on_diagnostics,
            QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE))

    @classmethod
    def tearDownClass(cls):
        cls.client.destroy()
        rclpy.shutdown()

    def wait_received(self, count, start=0):
        """Return the newest entry once the node reported `count` clouds."""
        self.client.wait_until(
            lambda: any(e[1]['received'] == str(count) for e in self.entries[start:]),
            f'no entry with received {count}: {self.entries[start:][-2:]}')
        return self.entries[-1]

    def test_received_clouds_are_reported(self, proc_output, proc):
        c = self.client
        bag = r2_helpers.read_bag(r2_helpers.require_env('GLIM_R1_BAG'), ['/points'])
        clouds = [d for _, _, d in bag]
        stamps = [
            r2_helpers.stamp_s(deserialize_message(d, PointCloud2).header.stamp)
            for d in clouds[:LAST + 1]]
        for k, stamp in enumerate(stamps):
            self.assertAlmostEqual(stamp - stamps[0], 0.1 * k, places=3, msg='not a 10 Hz bag')

        self.assertTrue(c.transition(Transition.TRANSITION_CONFIGURE))
        self.assertTrue(c.transition(Transition.TRANSITION_ACTIVATE))
        c.wait_for_subscribers(['/points'])
        pub = c.node.create_publisher(
            PointCloud2, '/points', QoSProfile(depth=1000, reliability=ReliabilityPolicy.RELIABLE))
        # Both directions, as in test_r2_relocalize_ignored
        c.wait_until(lambda: pub.get_subscription_count() >= 1,
                     'the node did not match the /points publisher')
        r2_helpers.wait_for_node_matched(proc_output)(['/points'])
        proc_output.assertWaitFor(
            expected_output=re.compile(
                r'matched subscribers on the relocalize entry of /diagnostics: [1-9]'),
            process=proc, timeout=r2_helpers.SERVICE_TIMEOUT_S, stream='stderr')

        # 1. No cloud yet
        _, values, message = self.wait_received(0)
        self.assertEqual(values['first_stamp'], 'none')
        self.assertEqual(message, 'no point cloud yet')

        # 2. The clouds without the lost ones
        for k in range(LAST + 1):
            if k not in LOST:
                pub.publish(clouds[k])
        received = LAST + 1 - len(LOST)
        _, values, message = self.wait_received(received)
        self.assertAlmostEqual(float(values['first_stamp']), stamps[0], places=6)
        self.assertEqual(values['stamp_gaps'], '2', str(values))
        self.assertEqual(values['missing_by_stamp'], str(len(LOST)), str(values))
        self.assertAlmostEqual(float(values['period']), 0.1, places=3)
        self.assertIn('transport or driver', message)
        proc_output.assertWaitFor(
            expected_output=WARNING, process=proc, timeout=r2_helpers.SERVICE_TIMEOUT_S,
            stream='stderr')

        # 3. Stamps that go back
        for k in range(AGAIN):
            pub.publish(clouds[k])
        _, values, _ = self.wait_received(received + AGAIN)
        self.assertAlmostEqual(float(values['first_stamp']), stamps[0], places=6)
        self.assertEqual(values['stamp_gaps'], '2', str(values))
        self.assertEqual(values['missing_by_stamp'], str(len(LOST)), str(values))
        self.assertEqual(values['period'], 'unknown')

        # 4. A new activation
        self.assertTrue(c.transition(Transition.TRANSITION_DEACTIVATE))
        # The node publishes once more at deactivate: the entries of the new activation are the
        # ones with no cloud
        n = len(self.entries)
        self.assertTrue(c.transition(Transition.TRANSITION_ACTIVATE))
        _, values, _ = self.wait_received(0, start=n)
        self.assertEqual(values['stamp_gaps'], '0')
        self.assertEqual(values['missing_by_stamp'], '0')
        self.assertTrue(c.transition(Transition.TRANSITION_DEACTIVATE))
        self.assertTrue(
            all(e[0] == DiagnosticStatus.OK for e in self.entries), str(self.entries))
        print(f'R2 input report: {len(self.entries)} entries, newest {self.entries[-1]}')


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_lost_clouds_warned_once(self, proc_output, proc):
        # Throttled, and the counts start again at the new activation
        stderr = b''.join(
            o.text for o in proc_output[proc] if o.from_stderr).decode(errors='replace')
        self.assertEqual(len(WARNING.findall(stderr)), 1, stderr[-2000:])

    def test_exit_code(self, proc_info):
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=[launch_testing.asserts.EXIT_OK, -2, 130])
