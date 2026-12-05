# Copyright (c) 2026 atinfinity
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
R2 with localization_ros.publish_odometry_imu on (internal_odom): ~/odometry_imu and odom->base.

Headless; no display. Everything runs on sim time (the bag player publishes /clock).

Inputs come from scripts/test_colcon.sh (see there), through environment variables:
  GLIM_R1_BAG   the bag made by scripts/replay_to_bag.py; only /imu and /points are played
  GLIM_R1_DATA  the replay dataset the bag was made from (traj_gt.txt is the ground truth)
  GLIM_R1_MAP   the map dump of the same scene

The IMU-rate output is an open-loop prediction from the newest estimate, so the checks are on
streams, not on a tight match. Counted from SETTLE_S after the first pose to the last pose (rules
in integration_helpers.imu_rate_problems):
  the stamps of ~/odometry_imu and of odom->base_link strictly increase, with no duplicate, and
  are the same set (the LiDAR-rate odom->base is not sent next to it);
  at least 3 messages of ~/odometry_imu per message of ~/odometry;
  the pose is within the bounds of the interpolated ~/pose (3 x the worst of 3 runs).
The count and stamp rules were fixed before the first run. With the key off the topic does not
exist; that is covered by test_localization_publisher.
"""
import json
import os
import sys
import unittest

import launch
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import launch_testing.markers
from lifecycle_msgs.msg import State, Transition
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import integration_helpers  # noqa: E402, I100
import r2_helpers  # noqa: E402, I100
from glim_localization_msgs.srv import Initialize  # noqa: E402, I100

SETTLE_S = 3.0
INIT_AT_S = 2.0  # from the first frame (see test_r2_imu_gap.py for why not the bag's pose)
MAX_TRANS_M = 0.0121  # 3 x the worst of 3 runs (0.00401 m, 0.0861 deg); see the progress entry
MAX_ROT_DEG = 0.259


def make_config_dir():
    """Copy the config (r2_helpers.make_config_dir) with publish_odometry_imu on."""
    config_dir = r2_helpers.make_config_dir()
    path = os.path.join(config_dir, 'config_ros.json')
    config = r2_helpers.strip_comments(path)
    config['localization_ros']['publish_odometry_imu'] = True
    with open(path, 'w') as f:
        json.dump(config, f)
    return config_dir


@pytest.mark.launch_test
@launch_testing.markers.keep_alive
def generate_test_description():
    r2_helpers.require_env('GLIM_R1_BAG')
    r2_helpers.require_env('GLIM_R1_DATA')
    proc = r2_helpers.node_process(make_config_dir(), r2_helpers.require_env('GLIM_R1_MAP'))
    return launch.LaunchDescription([proc, launch_testing.actions.ReadyToTest()]), {'proc': proc}


class TestR2OdometryImu(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.client = r2_helpers.R2Client(
            'r2_odometry_imu_client', r2_helpers.require_env('GLIM_R1_DATA'))
        qos = QoSProfile(depth=20000, reliability=ReliabilityPolicy.RELIABLE)
        cls.odometry, cls.odometry_imu = [], []
        cls.client.node.create_subscription(
            Odometry, f'{r2_helpers.NODE}/odometry', cls.odometry.append, qos)
        cls.client.node.create_subscription(
            Odometry, f'{r2_helpers.NODE}/odometry_imu', cls.odometry_imu.append, qos)

    @classmethod
    def tearDownClass(cls):
        cls.client.destroy()
        rclpy.shutdown()

    def test_odometry_imu(self, proc_info, proc_output, proc):
        c = self.client
        self.assertTrue(c.transition(Transition.TRANSITION_CONFIGURE))
        self.assertTrue(c.transition(Transition.TRANSITION_ACTIVATE))
        self.assertEqual(c.state(), State.PRIMARY_STATE_ACTIVE)
        c.wait_for_subscribers(['/imu', '/points'])

        init = next(row for row in c.gt if row[0] >= c.gt_stamps[0] + INIT_AT_S - 1e-6)
        request = Initialize.Request()
        request.pose.header.frame_id = 'map'
        request.pose.header.stamp.sec = int(init[0])
        request.pose.header.stamp.nanosec = int(round((init[0] - int(init[0])) * 1e9))
        p, q = request.pose.pose.pose.position, request.pose.pose.pose.orientation
        p.x, p.y, p.z = init[1:4]
        q.x, q.y, q.z, q.w = init[4:8]
        response = c.call(
            c.node.create_client(Initialize, f'{r2_helpers.NODE}/initialize'), request)
        self.assertTrue(response.success, response.message)
        c.play_and_wait(
            r2_helpers.require_env('GLIM_R1_BAG'), ['/imu', '/points'],
            node_matched=r2_helpers.wait_for_node_matched(proc_output))
        c.spin_for(1.0)

        self.assertTrue(c.poses, 'no pose')
        after = r2_helpers.stamp_s(c.poses[0].header.stamp) + SETTLE_S
        before = r2_helpers.stamp_s(c.poses[-1].header.stamp)
        problems, description = integration_helpers.imu_rate_problems(
            c.poses, self.odometry, self.odometry_imu, c.transforms, after, before,
            MAX_TRANS_M, MAX_ROT_DEG)
        print('ODOMETRY_IMU: ' + description)
        print('ODOMETRY_IMU_STEP: ' + integration_helpers.imu_step_report(
            self.odometry, self.odometry_imu, after, before))
        self.assertEqual(problems, [], f'{"; ".join(problems)} ({description})')
        self.assertTrue(c.transition(Transition.TRANSITION_DEACTIVATE))


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_exit_code(self, proc_info):
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=[launch_testing.asserts.EXIT_OK, -2, 130])
