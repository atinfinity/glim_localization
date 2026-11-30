# Copyright (c) 2026 atinfinity
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
R2 ~/relocalize that the odometry ignores when it applies it: reported on /diagnostics.

Headless; no display.

Inputs come from scripts/test_colcon.sh (see there), through environment variables:
  GLIM_R1_BAG   the bag made by scripts/replay_to_bag.py; only /imu and /points are used
  GLIM_R1_DATA  the replay dataset the bag was made from (traj_gt.txt is the ground truth)
  GLIM_R1_MAP   the map dump of the same scene

~/relocalize answers when the request is queued; the odometry can still drop it at the next frame.
The node publishes a second entry on /diagnostics, "glim_localization: relocalize", from its drain
timer and every diagnostics_period (default 1 s): OK with 0/0 from activation, the counts when a
request is accepted, and WARN for a while (30 s, not waited for here) once the odometry dropped
one.
The test sends the data itself, and no step waits for a time: the clouds go one at a time, each
after the IMU samples up to LEAD_S past its stamp, and the test waits for the status of that cloud
before the next step. Every wait ends on an observed message or log line, and a deadline only fails
the test. The test publishes only when the node has matched its publishers and the node has matched
the test's /diagnostics reader (the node logs both). The test subscribes to /diagnostics before the
node is configured.
  1. Two entries before any request, both OK with 0/0 (the entry is periodic), then clouds until
     the status is TRACKING.
  2. ~/relocalize succeeds: an OK entry with requested 1, ignored 0.
  3. The next cloud is STALL_CLOUDS after the newest one (0.6 s of data against the 0.2 s of
     max_init_pose_delay), with the IMU data in between. The odometry drops the request: a WARN
     entry (requested 1, ignored 1), an error in the log, and no reset. Every entry before the
     late cloud was sent is OK with ignored 0, and the OK entry of the request came before the
     WARN.
  4. ~/relocalize again, with the next cloud on time: applied (reset_count + 1). The entry of the
     request stays WARN (the hold), with requested 2, ignored 1.
  5. Deactivate and activate: the entry starts again at OK with 0/0.
"""
import os
import re
import sys
import unittest

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import PoseWithCovarianceStamped
from glim_localization_msgs.msg import LocalizationStatus
from glim_localization_msgs.srv import Initialize
import launch
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import launch_testing.markers
from lifecycle_msgs.msg import State, Transition
import pytest
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu, PointCloud2
from std_srvs.srv import Trigger

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import r2_helpers  # noqa: E402, I100

ENTRY = 'glim_localization: relocalize'
LEAD_S = 0.35  # of IMU data past the stamp of a cloud: the scan is 0.1 s long
STALL_CLOUDS = 6  # 0.6 s of data between two clouds, max_init_pose_delay is 0.2 s
MIN_CLOUDS = 5
MAX_CLOUDS = 60
STAMP_TOLERANCE_S = 1e-6
# Only until the first status arrived: a status sent before the test's reader is matched is lost
UNMATCHED_WAIT_S = 2.0


@pytest.mark.launch_test
@launch_testing.markers.keep_alive
def generate_test_description():
    r2_helpers.require_env('GLIM_R1_BAG')
    r2_helpers.require_env('GLIM_R1_DATA')
    # The wall clock: the entries and the node's rate limits do not depend on /clock
    proc = r2_helpers.node_process(
        r2_helpers.make_config_dir(), r2_helpers.require_env('GLIM_R1_MAP'),
        ['-p', 'use_sim_time:=false'])
    return launch.LaunchDescription([proc, launch_testing.actions.ReadyToTest()]), {'proc': proc}


def read_entry(status):
    return {
        'level': status.level, 'message': status.message,
        'values': {kv.key: kv.value for kv in status.values}}


class TestR2RelocalizeIgnored(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.client = r2_helpers.R2Client(
            'r2_relocalize_ignored_test_client', r2_helpers.require_env('GLIM_R1_DATA'))
        cls.entries = []

        def on_diagnostics(msg):
            cls.entries.extend(read_entry(s) for s in msg.status if s.name == ENTRY)

        cls.client.node.create_subscription(
            DiagnosticArray, '/diagnostics', on_diagnostics,
            QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE))
        cls.relocalize = cls.client.node.create_client(
            Trigger, f'{r2_helpers.NODE}/relocalize')
        cls.initialize = cls.client.node.create_client(
            Initialize, f'{r2_helpers.NODE}/initialize')

    @classmethod
    def tearDownClass(cls):
        cls.client.destroy()
        rclpy.shutdown()

    def newest_status_at(self, stamp):
        for status in reversed(self.client.statuses):
            if abs(r2_helpers.stamp_s(status.header.stamp) - stamp) < STAMP_TOLERANCE_S:
                return status
        return None

    def wait_status(self, stamp, soft=False):
        """Return the status of the frame at `stamp`; `soft`: a later one ends the wait."""
        c = self.client
        if soft:
            try:
                c.wait_until(
                    lambda: self.newest_status_at(stamp) is not None or any(
                        r2_helpers.stamp_s(s.header.stamp) > stamp for s in c.statuses),
                    f'no status for the cloud at {stamp:.3f}', timeout=UNMATCHED_WAIT_S)
            except AssertionError:
                return None
            return self.newest_status_at(stamp)
        c.wait_until(lambda: self.newest_status_at(stamp) is not None,
                     f'no status for the cloud at {stamp:.3f}')
        return self.newest_status_at(stamp)

    def feed_cloud(self, k):
        """Send the IMU samples up to LEAD_S past the cloud, then the cloud."""
        limit = self.cloud_ns[k] + int(LEAD_S * 1e9)
        while self.imu_next < len(self.imus) and self.imus[self.imu_next][0] <= limit:
            self.imu_pub.publish(self.imus[self.imu_next][1])
            self.imu_next += 1
        self.points_pub.publish(self.clouds[k])

    def call_relocalize(self):
        response = self.client.call(self.relocalize, Trigger.Request())
        self.assertTrue(response.success, response.message)

    def wait_entry(self, what, predicate, start=0):
        """Return the index of the first entry from `start` for which `predicate(entry)` holds."""
        self.client.wait_until(
            lambda: any(predicate(e) for e in self.entries[start:]),
            f'no entry {what} on /diagnostics: {self.entries[start:][-3:]}')
        return next(
            i for i, e in enumerate(self.entries) if i >= start and predicate(e))

    @staticmethod
    def counts(requested, ignored):
        return {'requested': str(requested), 'ignored': str(ignored)}

    def test_ignored_relocalize_is_reported(self, proc_info, proc_output, proc):
        c = self.client
        bag = r2_helpers.read_bag(r2_helpers.require_env('GLIM_R1_BAG'), ['/imu', '/points'])
        self.imus = [(t, d) for t, topic, d in bag if topic == '/imu']
        raw_clouds = [(t, d) for t, topic, d in bag if topic == '/points']
        self.cloud_ns = [t for t, _ in raw_clouds]
        self.clouds = [d for _, d in raw_clouds]
        self.cloud_stamps = [
            r2_helpers.stamp_s(deserialize_message(d, PointCloud2).header.stamp)
            for d in self.clouds]
        for t_ns, stamp in zip(self.cloud_ns, self.cloud_stamps):
            self.assertAlmostEqual(t_ns * 1e-9, stamp, places=6, msg='bag time is not the stamp')
        self.assertGreater(len(self.clouds), MAX_CLOUDS + STALL_CLOUDS + 2)
        self.imu_next = 0

        self.assertTrue(c.transition(Transition.TRANSITION_CONFIGURE))
        self.assertTrue(c.transition(Transition.TRANSITION_ACTIVATE))
        self.assertEqual(c.state(), State.PRIMARY_STATE_ACTIVE)
        c.wait_for_subscribers(['/imu', '/points'])
        self.imu_pub = c.node.create_publisher(
            Imu, '/imu', QoSProfile(depth=10000, reliability=ReliabilityPolicy.RELIABLE))
        self.points_pub = c.node.create_publisher(
            PointCloud2, '/points', QoSProfile(depth=1000, reliability=ReliabilityPolicy.RELIABLE))
        # Both directions of each topic: the publishers see the node's readers, and the node logs
        # that it matched the publishers and that the test's /diagnostics reader matched its
        # writer (a reliable writer sends nothing to a reader it has not matched yet)
        c.wait_until(
            lambda: self.imu_pub.get_subscription_count() >= 1 and
            self.points_pub.get_subscription_count() >= 1,
            'the node did not match the /imu and /points publishers')
        r2_helpers.wait_for_node_matched(proc_output)(['/imu', '/points'])
        proc_output.assertWaitFor(
            expected_output=re.compile(
                r'matched subscribers on the relocalize entry of /diagnostics: [1-9]'),
            process=proc, timeout=r2_helpers.SERVICE_TIMEOUT_S, stream='stderr')

        # The pose of the first frame, applied at the next frame (stamp 0)
        request = Initialize.Request()
        request.pose = PoseWithCovarianceStamped()
        request.pose.header.frame_id = 'map'
        p, q = request.pose.pose.pose.position, request.pose.pose.pose.orientation
        p.x, p.y, p.z = c.gt[0][1:4]
        q.x, q.y, q.z, q.w = c.gt[0][4:8]
        response = c.call(self.initialize, request)
        self.assertTrue(response.success, response.message)

        # 1. Clouds, one at a time, until TRACKING
        k, status = 0, None
        while True:
            self.feed_cloud(k)
            status = self.wait_status(self.cloud_stamps[k], soft=not c.statuses)
            if status is not None and k >= MIN_CLOUDS and \
                    status.state == LocalizationStatus.TRACKING:
                break
            k += 1
            self.assertLess(k, MAX_CLOUDS, f'not TRACKING after {MAX_CLOUDS} clouds; '
                            + c.coverage_report())
        reset_count = status.reset_count
        initial = self.counts(0, 0)
        # The periodic entry: two of them, with no request, all OK
        self.client.wait_until(
            lambda: len(self.entries) >= 2, f'{len(self.entries)} entries, expected 2')
        for e in self.entries:
            self.assertEqual(e['level'], DiagnosticStatus.OK, str(e))
            self.assertEqual(e['values'], initial, str(e))

        # 2. Accepted: an OK entry with the request counted
        self.call_relocalize()
        first = self.wait_entry('of the request', lambda e: e['values']['requested'] == '1')
        self.assertEqual(self.entries[first]['level'], DiagnosticStatus.OK, str(self.entries))
        self.assertEqual(self.entries[first]['values'], self.counts(1, 0))

        # 3. The next cloud is late: the request is dropped when it is to be applied
        before_late = list(self.entries)
        for e in before_late:
            self.assertEqual(e['level'], DiagnosticStatus.OK, str(before_late))
            self.assertEqual(e['values']['ignored'], '0', str(before_late))
        k += STALL_CLOUDS
        self.feed_cloud(k)
        status = self.wait_status(self.cloud_stamps[k])
        self.assertEqual(status.reset_count, reset_count, 'the late request was applied')
        warn = self.wait_entry('WARN', lambda e: e['level'] == DiagnosticStatus.WARN)
        self.assertEqual(self.entries[warn]['values'], self.counts(1, 1), str(self.entries))
        self.assertIn('ignored when applied', self.entries[warn]['message'])
        self.assertGreater(warn, first, 'the OK entry of the request came first')
        self.assertTrue(
            all(e['values']['ignored'] == '0' for e in self.entries[:warn]), str(self.entries))
        proc_output.assertWaitFor(
            expected_output='1 of 1 accepted requests were ignored when they were to be applied',
            process=proc, timeout=r2_helpers.SERVICE_TIMEOUT_S, stream='stderr')

        # 4. A request that is applied is not reported as ignored; the WARN is held
        self.assertIn(
            status.state, (LocalizationStatus.TRACKING, LocalizationStatus.DEGRADED),
            'the odometry is not tracking after the late cloud')
        self.call_relocalize()
        third = self.wait_entry('of the second request', lambda e: e['values']['requested'] == '2')
        self.assertEqual(self.entries[third]['level'], DiagnosticStatus.WARN, str(self.entries))
        self.assertEqual(self.entries[third]['values'], self.counts(2, 1))
        k += 1
        self.feed_cloud(k)
        status = self.wait_status(self.cloud_stamps[k])
        self.assertEqual(status.reset_count, reset_count + 1)
        self.assertEqual(status.last_reset_reason, LocalizationStatus.RESET_EXTERNAL)
        # The odometry counts exactly (test_localization_odometry); an entry that is still on its
        # way cannot be waited for, so this can only fail on an early one
        self.assertTrue(all(e['values']['ignored'] in ('0', '1') for e in self.entries))

        # 5. Deactivate and activate: the counts and the WARN start again
        self.assertTrue(c.transition(Transition.TRANSITION_DEACTIVATE))
        n = len(self.entries)
        self.assertTrue(c.transition(Transition.TRANSITION_ACTIVATE))
        restart = self.wait_entry(
            'of the new activation',
            lambda e: e['values'] == initial and e['level'] == DiagnosticStatus.OK, start=n)
        self.assertTrue(
            all(e['values'] == initial for e in self.entries[restart:]), str(self.entries))
        self.assertTrue(c.transition(Transition.TRANSITION_DEACTIVATE))
        print(f'R2 relocalize ignored: {len(c.statuses)} statuses, entries '
              + ', '.join(f"{e['message']!r} {e['values']}" for e in self.entries))


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_exit_code(self, proc_info):
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=[launch_testing.asserts.EXIT_OK, -2, 130])
