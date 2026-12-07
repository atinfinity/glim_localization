# Copyright (c) 2026 atinfinity
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
R2 pose_age when the log times of a bag and its header stamps are 1e9 s apart, in both directions.

Headless; no display.

pose_age is the node clock at the publication of a pose minus the node clock at the receipt of its
cloud, so it must not depend on the header stamps. Played with --clock, the node clock is the log
time of the bag, and the old age (the node clock minus the header stamp) was +1e9 s or -1e9 s here.

Inputs come from scripts/test_colcon.sh (see there), through environment variables:
  GLIM_R2_AGE_BAG  the R1 dataset as a bag with no /initialpose and log times 1e9 s after the
                   header stamps (scripts/replay_to_bag.py --log-time-offset 1000000000)
  GLIM_R1_BAG      the same bag with the log times equal to the header stamps
  GLIM_R1_DATA     the replay dataset the bags were made from (traj_gt.txt is the ground truth)
  GLIM_R1_MAP      the map dump of the same scene

Case 1 plays GLIM_R2_AGE_BAG: the clock is 1e9 s ahead of the stamps. A log time cannot be below 0,
and the stamps of the synthetic data start at 0, so a bag with the clock 1e9 s behind the stamps
cannot be written. Case 2 makes the same difference with the node: points_time_offset and
imu_time_offset of 1e9 s put the frame stamps 1e9 s ahead of the clock of GLIM_R1_BAG. The node is
deactivated and cleaned up between the cases, and its config rewritten.

In both cases every status paired with a pose has 0 <= pose_age < MAX_AGE_S, and with
pose_age_warn = MAX_AGE_S no /diagnostics message is WARN because of the age. Assertions are on
bounds, not on timing; deadlines fail the test.
"""
import json
import os
import sys
import unittest

from diagnostic_msgs.msg import DiagnosticArray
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

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import r2_helpers  # noqa: E402, I100

OFFSET_S = 1.0e9
INIT_AT_S = 2.0  # from the first frame; the frames before it are not posed
MAX_AGE_S = 5.0  # the pass line, and pose_age_warn
MIN_PAIRED = 20


@pytest.mark.launch_test
@launch_testing.markers.keep_alive
def generate_test_description():
    r2_helpers.require_env('GLIM_R2_AGE_BAG')
    r2_helpers.require_env('GLIM_R1_BAG')
    r2_helpers.require_env('GLIM_R1_DATA')
    config_dir = r2_helpers.make_config_dir()
    set_config(config_dir, 0.0)
    proc = r2_helpers.node_process(config_dir, r2_helpers.require_env('GLIM_R1_MAP'))
    return (
        launch.LaunchDescription([proc, launch_testing.actions.ReadyToTest()]),
        {'proc': proc, 'config_dir': config_dir})


def set_config(config_dir, time_offset):
    """Set pose_age_warn and the time offsets of the node's config_ros.json."""
    path = os.path.join(config_dir, 'config_ros.json')
    config = r2_helpers.strip_comments(path)
    config['glim_ros']['imu_time_offset'] = time_offset
    config['glim_ros']['points_time_offset'] = time_offset
    config['localization_ros']['pose_age_warn'] = MAX_AGE_S
    with open(path, 'w') as f:
        json.dump(config, f)


class TestR2PoseAgeOffset(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.client = r2_helpers.R2Client(
            'r2_pose_age_test_client', r2_helpers.require_env('GLIM_R1_DATA'))
        cls.diagnostics = []
        cls.client.node.create_subscription(
            DiagnosticArray, '/diagnostics',
            lambda msg: cls.diagnostics.extend(msg.status),
            QoSProfile(depth=1000, reliability=ReliabilityPolicy.RELIABLE))
        cls.initialize = cls.client.node.create_client(
            Initialize, f'{r2_helpers.NODE}/initialize')

    @classmethod
    def tearDownClass(cls):
        cls.client.destroy()
        rclpy.shutdown()

    def run_case(self, bag, time_offset, node_matched):
        """Play the bag with the node at the given time offset and check the paired ages."""
        c = self.client
        for series in (c.poses, c.statuses, c.transforms, self.diagnostics):
            series.clear()
        self.assertTrue(c.transition(Transition.TRANSITION_CONFIGURE))
        self.assertTrue(c.transition(Transition.TRANSITION_ACTIVATE))
        self.assertEqual(c.state(), State.PRIMARY_STATE_ACTIVE)
        c.wait_for_subscribers(['/imu', '/points'])
        init = next(row for row in c.gt if row[0] >= c.gt_stamps[0] + INIT_AT_S - 1e-6)
        stamp = init[0] + time_offset
        request = Initialize.Request()
        request.pose.header.frame_id = 'map'
        request.pose.header.stamp.sec = int(stamp)
        request.pose.header.stamp.nanosec = int(round((stamp - int(stamp)) * 1e9))
        p, q = request.pose.pose.pose.position, request.pose.pose.pose.orientation
        p.x, p.y, p.z = init[1:4]
        q.x, q.y, q.z, q.w = init[4:8]
        response = c.call(self.initialize, request)
        self.assertTrue(response.success, response.message)
        c.play_and_wait(
            bag, ['/imu', '/points'], time_offset=time_offset,
            node_matched=node_matched)

        pose_stamps = {(p.header.stamp.sec, p.header.stamp.nanosec) for p in c.poses}
        ages = [
            s.pose_age for s in c.statuses
            if (s.header.stamp.sec, s.header.stamp.nanosec) in pose_stamps]
        self.assertGreaterEqual(len(ages), MIN_PAIRED, f'{len(ages)} statuses paired with a pose')
        for age in ages:
            self.assertTrue(0.0 <= age < MAX_AGE_S, f'pose_age {age} s of a paired status')
        # /diagnostics carries the maximum; it is never WARN because of the age
        self.assertTrue(self.diagnostics, 'no /diagnostics message')
        age_warns = [s.message for s in self.diagnostics if 'pose_age_warn' in s.message]
        self.assertEqual(age_warns, [], 'a /diagnostics WARN from the age')
        maxima = [
            float(v.value) for s in self.diagnostics for v in s.values
            if v.key == 'pose_age_max']
        self.assertTrue(maxima, 'no pose_age_max in /diagnostics')
        self.assertTrue(all(m != m or 0.0 <= m < MAX_AGE_S for m in maxima), f'{maxima}')
        print(
            f'R2 pose age (node time offset {time_offset:g} s): {len(ages)} paired, '
            f'age {min(ages):.3f} to {max(ages):.3f} s')

    def test_pose_age_does_not_depend_on_the_stamps(
            self, proc_info, proc_output, proc, config_dir):
        c = self.client
        # Case 1: the clock is 1e9 s ahead of the header stamps
        # (wait_for_node_matched reads the log line of the first player only: not for case 2)
        self.run_case(
            r2_helpers.require_env('GLIM_R2_AGE_BAG'), 0.0,
            r2_helpers.wait_for_node_matched(proc_output))
        self.assertTrue(c.transition(Transition.TRANSITION_DEACTIVATE))
        self.assertTrue(c.transition(Transition.TRANSITION_CLEANUP))
        # Case 2: the frame stamps are 1e9 s ahead of the clock
        set_config(config_dir, OFFSET_S)
        self.run_case(r2_helpers.require_env('GLIM_R1_BAG'), OFFSET_S, None)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_exit_code(self, proc_info):
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=[launch_testing.asserts.EXIT_OK, -2, 130])
