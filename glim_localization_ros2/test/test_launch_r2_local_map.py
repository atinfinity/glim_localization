# Copyright (c) 2026 atinfinity
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
Test ~/local_map of the installed R2 launch file on the shipped config (publish_local_map: true).

Headless, synthetic fixture (inputs from scripts/test_colcon.sh, see test_r2_node.py). The topic
has its publisher once the node is configured; a subscriber that joins before the bag is played
gets a non-empty cloud in the map frame while the bag feeds the node. test_launch_r2_component.py
checks that publish_local_map: false leaves ~/local_map without a publisher. Deadlines fail the
test.
"""
import os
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

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import launch_file_helpers  # noqa: E402, I100
import r2_helpers  # noqa: E402

TOPIC = f'{r2_helpers.NODE}/local_map'


@pytest.mark.launch_test
@launch_testing.markers.keep_alive
def generate_test_description():
    return launch.LaunchDescription([
        launch_file_helpers.r2_launch(use_composition=False),
        launch_testing.actions.ReadyToTest(),
    ]), {}


class TestLaunchR2LocalMap(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.client = r2_helpers.R2Client(
            'launch_r2_local_map_client', r2_helpers.require_env('GLIM_R1_DATA'))

    @classmethod
    def tearDownClass(cls):
        cls.client.destroy()
        rclpy.shutdown()

    def test_local_map_cloud(self, proc_output):
        client = self.client
        client.wait_until(
            lambda: client.state() == r2_helpers.State.PRIMARY_STATE_ACTIVE,
            'the node did not become active (autostart)')
        self.assertEqual(len(launch_file_helpers.local_map_publishers(client.node, TOPIC)), 1)
        received = launch_file_helpers.subscribe_local_map(client.node, TOPIC)
        client.wait_for_subscribers(['/imu', '/points', '/initialpose'])
        client.play_and_wait(
            r2_helpers.require_env('GLIM_R1_BAG'), r2_helpers.BAG_TOPICS,
            node_matched=r2_helpers.wait_for_node_matched(proc_output))
        launch_file_helpers.check_local_map(
            self, launch_file_helpers.wait_for_local_map(client.node, received))

        # Deactivate: the worker stops. A subscriber that joins now would make a running worker
        # republish its last cloud; a stopped one sends nothing
        self.assertTrue(client.transition(Transition.TRANSITION_DEACTIVATE))
        late = launch_file_helpers.subscribe_local_map(client.node, TOPIC)
        client.spin_for(2.0)
        self.assertEqual(len(late), 0, '~/local_map published after deactivate')
        # A cloud sent just before the deactivate may still arrive on the first subscriber; clear
        # it after the wait so that the check below needs a cloud of the new run
        del received[:]

        # Activate again: a new run, and a cloud again
        self.assertTrue(client.transition(Transition.TRANSITION_ACTIVATE))
        client.wait_for_subscribers(['/imu', '/points', '/initialpose'])
        client.play_to_end(r2_helpers.require_env('GLIM_R1_BAG'), r2_helpers.BAG_TOPICS)
        launch_file_helpers.check_local_map(
            self, launch_file_helpers.wait_for_local_map(client.node, received))


@launch_testing.post_shutdown_test()
class TestLaunchR2LocalMapShutdown(unittest.TestCase):
    def test_exit_code(self, proc_info):
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=[launch_testing.asserts.EXIT_OK, -2, 130])
