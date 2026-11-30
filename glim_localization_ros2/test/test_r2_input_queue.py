# Copyright (c) 2026 atinfinity
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
R2 input queue bound (max_queued_frames) and the clock check of a stamped pose (max_init_pose_lead).

Headless; no display.

Inputs come from scripts/test_colcon.sh (see there), through environment variables:
  GLIM_R1_BAG   the bag made by scripts/replay_to_bag.py; only /imu and /points are played
  GLIM_R1_DATA  the replay dataset the bag was made from (traj_gt.txt is the ground truth)
  GLIM_R1_MAP   the map dump of the same scene

A negative max_queued_frames fails configure. With max_queued_frames:=1 and the bag played at 100x,
the odometry cannot keep up, so the node drops frames (counted in the summary at deactivate) and
still publishes poses that follow the ground truth. A pose stamped far ahead of the newest point
cloud (another clock) is rejected by ~/initialize. Assertions are on counts, bounds and messages,
not on timing.
"""
import os
import sys
import unittest

from geometry_msgs.msg import PoseWithCovarianceStamped
from glim_localization_msgs.srv import Initialize
import launch
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import launch_testing.markers
from lifecycle_msgs.msg import State, Transition
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
import pytest
import rclpy

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import r2_helpers  # noqa: E402, I100

RATE = 100.0
SETTLE_S = 3.0
MAX_TRANS_M = 0.1
MAX_ROT_DEG = 1.0
QUIET_S = 3.0  # no new pose for this long: the queue is empty


@pytest.mark.launch_test
@launch_testing.markers.keep_alive
def generate_test_description():
    r2_helpers.require_env('GLIM_R1_BAG')
    r2_helpers.require_env('GLIM_R1_DATA')
    config_dir = r2_helpers.make_config_dir()
    proc = r2_helpers.node_process(
        config_dir, r2_helpers.require_env('GLIM_R1_MAP'), ['-p', 'max_queued_frames:=-1'])
    return launch.LaunchDescription([proc, launch_testing.actions.ReadyToTest()]), {'proc': proc}


class TestR2InputQueue(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.client = r2_helpers.R2Client(
            'r2_input_queue_test_client', r2_helpers.require_env('GLIM_R1_DATA'))
        cls.initialize = cls.client.node.create_client(
            Initialize, f'{r2_helpers.NODE}/initialize')

    @classmethod
    def tearDownClass(cls):
        cls.client.destroy()
        rclpy.shutdown()

    def set_int(self, name, value):
        request = SetParameters.Request()
        request.parameters = [Parameter(
            name=name,
            value=ParameterValue(type=ParameterType.PARAMETER_INTEGER, integer_value=value))]
        results = self.client.call(self.client.set_parameters, request).results
        self.assertTrue(results and results[0].successful, f'failed to set {name}')

    def call_initialize(self, gt_row, stamp):
        request = Initialize.Request()
        request.pose = PoseWithCovarianceStamped()
        request.pose.header.frame_id = 'map'
        request.pose.header.stamp.sec = int(stamp)
        request.pose.header.stamp.nanosec = int(round((stamp - int(stamp)) * 1e9))
        p, q = request.pose.pose.pose.position, request.pose.pose.pose.orientation
        p.x, p.y, p.z = gt_row[1:4]
        q.x, q.y, q.z, q.w = gt_row[4:8]
        return self.client.call(self.initialize, request)

    def wait_until_quiet(self):
        """Spin until no pose came for QUIET_S, after at least one."""
        c = self.client
        c.wait_until(lambda: len(c.poses) > 0, 'no pose')
        count, since = len(c.poses), r2_helpers.time.monotonic()
        while r2_helpers.time.monotonic() - since < QUIET_S:
            c.spin_for(0.2)
            if len(c.poses) != count:
                count, since = len(c.poses), r2_helpers.time.monotonic()

    def test_bounded_queue_and_clock_check(self, proc_info, proc_output, proc):
        c = self.client

        # A negative bound is a configure error, and the node stays unconfigured
        self.assertEqual(c.state(), State.PRIMARY_STATE_UNCONFIGURED)
        self.assertFalse(c.transition(Transition.TRANSITION_CONFIGURE))
        self.assertEqual(c.state(), State.PRIMARY_STATE_UNCONFIGURED)
        proc_output.assertWaitFor(
            'max_queued_frames must not be negative', process=proc, timeout=10)

        self.set_int('max_queued_frames', 1)
        c.set_string('map_path', r2_helpers.require_env('GLIM_R1_MAP'))
        self.assertTrue(c.transition(Transition.TRANSITION_CONFIGURE))
        self.assertTrue(c.transition(Transition.TRANSITION_ACTIVATE))
        self.assertEqual(c.state(), State.PRIMARY_STATE_ACTIVE)
        c.wait_for_subscribers(['/imu', '/points'])

        # The first frame gets the pose of the first ground truth row (stamp 0: the next frame)
        response = self.call_initialize(c.gt[0], 0.0)
        self.assertTrue(response.success, response.message)
        c.play_to_end(
            r2_helpers.require_env('GLIM_R1_BAG'), ['/imu', '/points'], rate=RATE)
        self.wait_until_quiet()

        # Poses are still published and follow the ground truth. The last frames may be among the
        # dropped ones, so the check is on the poses that exist
        worst_trans, worst_rot, checked = c.pose_errors(c.gt_stamps[0] + SETTLE_S)
        self.assertGreater(checked, 0, 'no pose after the settling time')
        self.assertLessEqual(worst_trans, MAX_TRANS_M, f'translation error {worst_trans:.3f} m')
        self.assertLessEqual(worst_rot, MAX_ROT_DEG, f'rotation error {worst_rot:.3f} deg')

        # A pose 100 s ahead of the newest point cloud belongs to another clock: rejected
        response = self.call_initialize(c.gt[-1], c.gt_stamps[-1] + 100.0)
        self.assertFalse(response.success, 'a pose 100 s ahead of the data was accepted')
        self.assertIn('ahead of the newest point cloud', response.message)
        # Stamp 0 is still fine
        response = self.call_initialize(c.gt[-1], 0.0)
        self.assertTrue(response.success, response.message)

        # The summary at deactivate counts the frames dropped by the backlog (at least one)
        n_poses = len(c.poses)
        self.assertTrue(c.transition(Transition.TRANSITION_DEACTIVATE))
        proc_output.assertWaitFor(
            expected_output=r2_helpers.re.compile(r'stale, [1-9]\d* by the input backlog'),
            process=proc, timeout=10, stream='stderr')
        print(f'R2 input queue: {n_poses} poses, worst error {worst_trans:.3f} m '
              f'{worst_rot:.3f} deg over {checked} poses')


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_exit_code(self, proc_info):
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=[launch_testing.asserts.EXIT_OK, -2, 130])
