# Copyright (c) 2026 atinfinity
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
Test the installed R2 launch file with the node in a multithreaded component container.

That is use_composition:=true container_executable:=component_container_mt. Headless. As
test_launch_r2_component.py (autostart, ~/map, ~/pose and TF over the bag), but the container
runs a MultiThreadedExecutor. The lifecycle services are called while the bag plays, and the node
goes through deactivate, cleanup, configure and activate afterwards, so that service, timer and
subscription callbacks run on the executor's threads next to the odometry thread. A crash fails
the exit code check.
"""
import os
import sys
import time
import unittest

import launch
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import launch_testing.markers
import pytest
import rclpy

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import launch_file_helpers  # noqa: E402, I100
import r2_helpers  # noqa: E402

CONTAINER_EXECUTABLE = 'component_container_mt'
STATE_POLL_S = 1.0  # how often ~/get_state is called while the bag plays


@pytest.mark.launch_test
@launch_testing.markers.keep_alive
def generate_test_description():
    return launch.LaunchDescription([
        launch_file_helpers.r2_launch(
            use_composition=True, container_executable=CONTAINER_EXECUTABLE),
        launch_testing.actions.ReadyToTest(),
    ]), {}


class TestLaunchR2ComponentMt(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.client = r2_helpers.R2Client(
            'launch_r2_component_mt_test_client', r2_helpers.require_env('GLIM_R1_DATA'))

    @classmethod
    def tearDownClass(cls):
        cls.client.destroy()
        rclpy.shutdown()

    def test_autostart_pose_tf_map_and_lifecycle(self, proc_output):
        c = self.client
        State, Transition = r2_helpers.State, r2_helpers.Transition
        states = []
        next_poll = [0.0]

        def poll_state():
            # A service callback of the node while its subscriptions and the odometry thread run
            if time.monotonic() >= next_poll[0]:
                states.append(c.state())
                next_poll[0] = time.monotonic() + STATE_POLL_S

        launch_file_helpers.check_r2_launch(self, c, proc_output, during=poll_state)
        self.assertGreaterEqual(len(states), 2, 'get_state was not called while the bag played')
        self.assertEqual(set(states), {State.PRIMARY_STATE_ACTIVE})

        # The lifecycle through the executor's threads: stop() joins the odometry thread from a
        # service callback, cleanup releases the map, configure republishes it
        self.assertTrue(c.transition(Transition.TRANSITION_DEACTIVATE))
        self.assertEqual(c.state(), State.PRIMARY_STATE_INACTIVE)
        self.assertTrue(c.transition(Transition.TRANSITION_CLEANUP))
        self.assertEqual(c.state(), State.PRIMARY_STATE_UNCONFIGURED)
        self.assertTrue(c.transition(Transition.TRANSITION_CONFIGURE))
        launch_file_helpers.check_map(
            self, launch_file_helpers.wait_for_latched_map(c.node, f'{r2_helpers.NODE}/map'))
        self.assertTrue(c.transition(Transition.TRANSITION_ACTIVATE))
        self.assertEqual(c.state(), State.PRIMARY_STATE_ACTIVE)


@launch_testing.post_shutdown_test()
class TestLaunchR2ComponentMtShutdown(unittest.TestCase):
    def test_container_and_exit_code(self, proc_info):
        # The node ran in the multithreaded container, not in the default one
        self.assertTrue(
            any(name.startswith(CONTAINER_EXECUTABLE) for name in proc_info.process_names()),
            f'no {CONTAINER_EXECUTABLE} process: {proc_info.process_names()}')
        # The launch shutdown ends the container with SIGINT; any other failure is an error
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=[launch_testing.asserts.EXIT_OK, -2, 130])
