# Copyright (c) 2026 atinfinity
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
Test the installed R2 launch file (launch/localization.launch.py) as a process.

That is use_composition:=false. Headless.

Inputs come from scripts/test_colcon.sh (GLIM_R1_BAG, GLIM_R1_DATA, GLIM_R1_MAP; see
test_r2_node.py). The launch arguments set config_path (the test config with reliable inputs),
map_path, use_sim_time and autostart; the node must reach active by itself, publish the latched
~/map, and give ~/pose and TF while `ros2 bag play --clock` feeds it. Accuracy is covered by
test_r2_node.py. Deadlines fail the test.
"""
import csv
import os
import sys
import tempfile
import unittest

import launch
import launch.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import launch_testing.markers
import pytest
import rclpy

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import launch_file_helpers  # noqa: E402, I100
import r2_helpers  # noqa: E402


# The opt-in stage trace (GLIM_LOCALIZATION_STAGE_TRACE) is on for this node; the other launch
# tests run without it, so the node is unchanged there.
STAGE_TRACE = os.path.join(tempfile.mkdtemp(prefix='stage_trace_'), 'stages.csv')


@pytest.mark.launch_test
@launch_testing.markers.keep_alive
def generate_test_description():
    return launch.LaunchDescription([
        launch.actions.SetEnvironmentVariable('GLIM_LOCALIZATION_STAGE_TRACE', STAGE_TRACE),
        launch_file_helpers.r2_launch(use_composition=False),
        launch_testing.actions.ReadyToTest(),
    ]), {}


class TestLaunchR2(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.client = r2_helpers.R2Client(
            'launch_r2_test_client', r2_helpers.require_env('GLIM_R1_DATA'))

    @classmethod
    def tearDownClass(cls):
        cls.client.destroy()
        rclpy.shutdown()

    def test_autostart_pose_tf_and_map(self, proc_output):
        launch_file_helpers.check_r2_launch(self, self.client, proc_output)
        # The node is active here (configured, so its publishers exist). publish_local_map is on
        # in the shipped config: ~/local_map has one publisher (test_launch_r2_component.py
        # checks the off path)
        self.assertEqual(
            len(launch_file_helpers.local_map_publishers(
                self.client.node, f'{r2_helpers.NODE}/local_map')), 1)


@launch_testing.post_shutdown_test()
class TestLaunchR2Shutdown(unittest.TestCase):
    def test_exit_code(self, proc_info):
        # The launch shutdown ends the node with SIGINT; any other failure is an error
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=[launch_testing.asserts.EXIT_OK, -2, 130])

    def test_stage_trace_written_at_stop(self):
        # The CSV is written when the node stops: the frames with a pose have their marks in order
        with open(STAGE_TRACE, newline='') as f:
            rows = list(csv.DictReader(f))
        self.assertGreater(len(rows), 10)
        posed = [r for r in rows if r['t9_pose_ns']]
        self.assertGreater(len(posed), 10)
        # Every preprocessed frame has the steps of its preprocessing between t2 and t3 (#324)
        for r in (r for r in rows if r['t3_pre_ns']):
            steps = [int(r[k]) for k in (
                't2_convert_ns', 't3a_begin_ns', 't3b_downsampled_ns', 't3c_filtered_ns',
                't3_pre_ns')]
            self.assertEqual(steps, sorted(steps), r)
        for r in posed:
            # Since #325 the pose goes out on the state of the frame, before its status
            marks = [int(r[k]) for k in (
                't1_in_ns', 't2_convert_ns', 't3_pre_ns', 't7_state_ns', 't9_pose_ns',
                't8_status_ns', 't11_last_ns')]
            self.assertEqual(marks, sorted(marks), r)
            # The odometry started finish_time before the status, not before the queueing;
            # finish_time adds the status evaluation to processing_time, and state_time is the
            # part of it up to the state (#325)
            processing, finish = float(r['processing_time_s']), float(r['finish_time_s'])
            state = float(r['state_time_s'])
            self.assertGreater(processing, 0.0, r)
            self.assertGreaterEqual(state, processing, r)
            self.assertGreaterEqual(finish, state, r)
            started = int(r['t8_status_ns']) - finish * 1e9
            self.assertGreaterEqual(started, marks[2] - 1e6, r)
            # One start of the odometry, seen from the state and from the status (5 ms of slack
            # for the callbacks between them)
            started_at_state = int(r['t7_state_ns']) - state * 1e9
            self.assertAlmostEqual(started_at_state, started, delta=5e6, msg=r)
