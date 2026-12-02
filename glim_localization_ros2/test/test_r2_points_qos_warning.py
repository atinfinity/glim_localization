# Copyright (c) 2026 atinfinity
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
R2 warnings when the point cloud subscription receives nothing (#167).

Headless; no display. The map comes from scripts/test_colcon.sh (GLIM_R1_MAP, GLIM_R1_DATA). The
node subscribes to /points reliably (r2_helpers.make_config_dir). No cloud is ever sent.
  1. A reliable publisher that sends nothing: the node warns that no cloud came some seconds after
     a publisher appeared.
  2. Deactivate, add a best effort publisher, activate: the node warns that the QoS do not match,
     naming the topic, both reliabilities and the key to change.
The rule itself (once per condition, the clock, the end at the first cloud) is in
test_points_qos_watch.cpp.
"""
import os
import re
import sys
import unittest

import launch
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import launch_testing.markers
from lifecycle_msgs.msg import Transition
import pytest
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import r2_helpers  # noqa: E402, I100

TIMEOUT_S = 30.0


@pytest.mark.launch_test
@launch_testing.markers.keep_alive
def generate_test_description():
    proc = r2_helpers.node_process(
        r2_helpers.make_config_dir(), r2_helpers.require_env('GLIM_R1_MAP'),
        ['-p', 'use_sim_time:=false'])
    return launch.LaunchDescription([proc, launch_testing.actions.ReadyToTest()]), {'proc': proc}


class TestR2PointsQosWarning(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.client = r2_helpers.R2Client(
            'r2_points_qos_test_client', r2_helpers.require_env('GLIM_R1_DATA'))

    @classmethod
    def tearDownClass(cls):
        cls.client.destroy()
        rclpy.shutdown()

    def test_warnings(self, proc_output, proc):
        c = self.client
        self.assertTrue(c.transition(Transition.TRANSITION_CONFIGURE))
        self.assertTrue(c.transition(Transition.TRANSITION_ACTIVATE))
        c.wait_for_subscribers(['/points'])

        # 1. A matching publisher that sends nothing
        c.node.create_publisher(
            PointCloud2, '/points', QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE))
        proc_output.assertWaitFor(
            expected_output=re.compile(
                r'no point cloud on /points 5 s after a publisher appeared\. Subscription: '
                r'reliability reliable, durability volatile, depth 1000; publishers: '
                r'r2_points_qos_test_client \(reliability reliable.*glim_ros\.points_qos'),
            process=proc, timeout=TIMEOUT_S, stream='stderr')

        # 2. A best effort publisher next to it
        self.assertTrue(c.transition(Transition.TRANSITION_DEACTIVATE))
        c.node.create_publisher(
            PointCloud2, '/points',
            QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.assertTrue(c.transition(Transition.TRANSITION_ACTIVATE))
        proc_output.assertWaitFor(
            expected_output=re.compile(
                r'no point cloud can arrive on /points from 1 best effort publisher\(s\): the '
                r'subscription is reliable \(reliability reliable, .*reliability best_effort.*'
                r'Set glim_ros\.points_qos\.reliability to best_effort'),
            process=proc, timeout=TIMEOUT_S, stream='stderr')
        self.assertTrue(c.transition(Transition.TRANSITION_DEACTIVATE))


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_exit_code(self, proc_info):
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=[launch_testing.asserts.EXIT_OK, -2, 130])
