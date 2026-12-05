# Copyright (c) 2026 atinfinity
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
R2 in tf_mode external_odom under a consumer that looks up TF like a navigation stack does.

Headless; no display. Everything runs on sim time (the bag player publishes /clock) at the bag's
own rate, so a lag or a wait in seconds is a property of the stamps, not of the runner's speed.

Inputs come from scripts/test_colcon.sh (see there), through environment variables:
  GLIM_R1_BAG   the bag made by scripts/replay_to_bag.py; only /imu and /points are played
  GLIM_R1_DATA  the replay dataset the bag was made from (traj_gt.txt is the ground truth)
  GLIM_R1_MAP   the map dump of the same scene

test/tf_consumer_probe.cpp broadcasts odom->base (the ground truth after a fixed offset, so that
map->odom is not the identity) and, as the consumer, makes the two tf2 calls that the navigation
side of ROS 2 uses: Buffer::transform of an identity pose in the base frame at time 0 to the map
frame with a timeout (the current pose), and a tf2_ros::MessageFilter with a tolerance on one
message per /points stamp (a sensor message in the base frame). The test runs twice, with
map_odom_transform_tolerance 0 and 1.0, and checks the criteria below. The criteria are frozen:
a failure is a finding to report, not a threshold to retune.

Counted after SETTLE_S from the first pose and after the first map->odom stamp + tolerance + 1 s,
up to the last pose. F is the frame period. lag is the newest odom->base stamp minus the stamp of
the result of the time-0 lookup.
  T1 both runs: no failed time-0 lookup; map->odom * odom->base_link at every pose stamp is the
     pose (1e-6).
  T2 tolerance 1.0: lag is 0 in every sample. Tolerance 0: lag > 0 in at least 90 % of the samples
     and the median lag is at least 0.4 F.
  T3 tolerance 1.0: the message filter passes at least 95 % of the messages and their median wait
     (steady clock, add() to callback) is at most 0.09 s. Tolerance 0: the median wait of the
     passed messages is at least F - 0.005 s (the transform at stamp + 0.05 exists only once the
     next frame is estimated); the pass ratio is recorded and printed, not asserted.
"""
import json
import os
import sys
import unittest

from diagnostic_msgs.msg import DiagnosticArray
import launch
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import launch_testing.markers
from lifecycle_msgs.msg import State, Transition
import pytest
import rclpy

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import integration_helpers  # noqa: E402, I100
import r2_helpers  # noqa: E402, I100
from glim_localization_msgs.srv import Initialize  # noqa: E402, I100
from ament_index_python.packages import get_package_prefix  # noqa: E402, I100

TOLERANCES = (0.0, 1.0)
SETTLE_S = 3.0
INIT_AT_S = 2.0  # from the first frame (see test_r2_imu_gap.py for why not the bag's pose)
MIN_LAG_FRACTION = 0.9  # tolerance 0: samples with lag > 0
MIN_LAG_IN_FRAMES = 0.4  # tolerance 0: median lag, in F
MIN_PASS_RATIO = 0.95  # tolerance 1.0
MAX_WAIT_S = 0.09  # tolerance 1.0
WAIT_SLACK_S = 0.005  # tolerance 0: the median wait is at least F - this
COMPOSE_TOLERANCE = 1e-6
FILTER_TOLERANCE_S = 0.05  # the tolerance of the message filter; the default of a costmap layer
MIN_SAMPLES = 50  # not a criterion: fewer samples say the window is empty, not that it passed
REPORT_TIMEOUT_S = 30.0
STOP_TIMEOUT_S = 30.0
PROBE_TOPIC = '/tf_consumer_probe/report'


def probe_process(gt_path):
    exe = os.path.join(
        get_package_prefix('glim_localization_ros2'), 'lib', 'glim_localization_ros2',
        'tf_consumer_probe')
    return launch.actions.ExecuteProcess(
        cmd=[
            exe, '--ros-args', '-p', 'use_sim_time:=true', '-p', f'gt_path:={gt_path}',
            '-p', f'filter_tolerance:={FILTER_TOLERANCE_S}'],
        output='screen')


def make_config_dir(tolerance):
    """Copy the config (r2_helpers.make_config_dir), with external_odom and the tolerance."""
    config_dir = r2_helpers.make_config_dir()
    path = os.path.join(config_dir, 'config_ros.json')
    config = r2_helpers.strip_comments(path)
    config['localization_ros'].update({
        'tf_mode': 'external_odom', 'map_odom_transform_tolerance': tolerance})
    with open(path, 'w') as f:
        json.dump(config, f)
    return config_dir


@pytest.mark.launch_test
@launch_testing.markers.keep_alive
@launch_testing.parametrize('tolerance', TOLERANCES)
def generate_test_description(tolerance):
    r2_helpers.require_env('GLIM_R1_BAG')
    data = r2_helpers.require_env('GLIM_R1_DATA')
    proc = r2_helpers.node_process(
        make_config_dir(tolerance), r2_helpers.require_env('GLIM_R1_MAP'))
    probe = probe_process(os.path.join(data, 'traj_gt.txt'))
    return (
        launch.LaunchDescription([proc, probe, launch_testing.actions.ReadyToTest()]),
        {'proc': proc, 'probe': probe})


class TestR2TfConsumer(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.client = r2_helpers.R2Client(
            'r2_tf_consumer_client', r2_helpers.require_env('GLIM_R1_DATA'))
        cls.reports = []
        cls.client.node.create_subscription(
            DiagnosticArray, PROBE_TOPIC, cls.reports.append, 10)

    @classmethod
    def tearDownClass(cls):
        cls.client.destroy()
        rclpy.shutdown()

    def test_tf_consumer(self, proc_info, proc_output, proc, tolerance):
        c = self.client
        self.assertTrue(c.transition(Transition.TRANSITION_CONFIGURE))
        self.assertTrue(c.transition(Transition.TRANSITION_ACTIVATE))
        self.assertEqual(c.state(), State.PRIMARY_STATE_ACTIVE)
        c.wait_for_subscribers(['/imu', '/points'])
        c.wait_until(lambda: self.reports, 'the probe published no report')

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
        node_matched = r2_helpers.wait_for_node_matched(proc_output)

        def all_matched(topics):
            # The probe also subscribes to the bag; a probe that has not yet matched the player
            # loses the first frames (seen in CI on a loaded runner), like the node of issue #20
            node_matched(topics)
            self.reports.clear()
            c.wait_until(
                lambda: self.reports and all(
                    int(integration_helpers.parse_report(self.reports[-1])[key]) >= 1
                    for key in ('imu_publishers', 'points_publishers')),
                'the probe did not match the player', REPORT_TIMEOUT_S)

        c.play_and_wait(
            r2_helpers.require_env('GLIM_R1_BAG'), ['/imu', '/points'],
            node_matched=all_matched)
        # The probe reports every 0.5 s of wall time; take one that has seen the whole bag
        num_frames = len(c.gt)
        self.reports.clear()
        try:
            c.wait_until(
                lambda: self.reports and
                int(integration_helpers.parse_report(self.reports[-1])['points_received']) >=
                num_frames, 'the probe did not report all the frames', REPORT_TIMEOUT_S)
        except AssertionError as error:
            last = integration_helpers.parse_report(self.reports[-1]) if self.reports else {}
            counts = ', '.join(
                f'{key} {last.get(key, "none")}' for key in (
                    'points_received', 'imu_received', 'points_publishers', 'imu_publishers'))
            raise AssertionError(f'{error} (of {num_frames}; last report: {counts})') from error
        c.spin_for(1.0)
        report = integration_helpers.parse_report(self.reports[-1])

        self.check(c, report, tolerance)

        self.assertTrue(c.transition(Transition.TRANSITION_DEACTIVATE))

    def check(self, c, report, tolerance):
        num_frames = len(c.gt)
        self.assertEqual(
            int(report['points_received']), num_frames, 'the probe lost a /points message')
        self.assertTrue(c.poses, 'no pose')
        frame_period = integration_helpers.frame_period(c.gt_stamps)
        first_pose = r2_helpers.stamp_s(c.poses[0].header.stamp)
        last_pose = r2_helpers.stamp_s(c.poses[-1].header.stamp)
        map_odom = integration_helpers.TransformTrack(c.transforms, 'map', 'odom')
        self.assertTrue(len(map_odom), 'no map->odom')
        first_map_odom = map_odom.stamps[0] / integration_helpers.NS
        after = max(first_pose + SETTLE_S, first_map_odom + tolerance + 1.0)

        lookups = [
            row for row in integration_helpers.parse_lookups(report['lookup_samples'])
            if after <= row[0] <= last_pose]
        kept = [row for row in lookups if row[1] == 'o']
        failed = [row for row in lookups if row[1] == 'f']
        # A discarded sample saw a new odom->base during the call, so its lag is not defined;
        # this is how the probe measures, not part of the frozen criteria. MIN_SAMPLES bounds it.
        discarded = [row for row in lookups if row[1] == 'x']
        lags = [row[2] for row in kept]
        lag_fraction = sum(1 for lag in lags if lag > 1e-9) / max(len(lags), 1)
        median_lag = integration_helpers.median(lags)

        waits = {
            round(stamp, 3): wait
            for stamp, wait in integration_helpers.parse_events(report['filter_events'])}
        counted = [s for s in c.gt_stamps if after <= s <= last_pose]
        passed = [waits[round(s, 3)] for s in counted if round(s, 3) in waits]
        pass_ratio = len(passed) / max(len(counted), 1)
        median_wait = integration_helpers.median(passed)

        worst_t, worst_r, compared, missing = integration_helpers.map_base_errors(
            c.transforms, c.poses, tolerance, after, last_pose)

        print(
            f'TF consumer, map_odom_transform_tolerance {tolerance}: F {frame_period:.4f} s, '
            f'window {after:.2f}..{last_pose:.2f}; lookups {len(kept)} kept, {len(failed)} '
            f'failed, {len(discarded)} discarded; lag median {median_lag:.4f} s, '
            f'max {max(lags, default=float("nan")):.4f} s, lag > 0 in {lag_fraction:.3f}; '
            f'message filter {len(passed)}/{len(counted)} passed (ratio {pass_ratio:.3f}), '
            f'wait median {median_wait:.4f} s; map->base vs pose: {compared} compared, '
            f'{len(missing)} missing, worst {worst_t:.2e} m, {worst_r:.2e}, '
            f'IMU {report["imu_received"]}, filter pending {report["filter_pending"]}')

        problems = []
        if len(kept) + len(failed) < MIN_SAMPLES:
            problems.append(f'only {len(kept) + len(failed)} lookups in the window')
        if failed:
            problems.append(f'T1: {len(failed)} failed time-0 lookups, at {failed[:5]}')
        # The frozen text gives 1e-6 m; rotation uses the same number, as tf_composes_to_pose does
        if missing or compared == 0 or worst_t > COMPOSE_TOLERANCE or worst_r > COMPOSE_TOLERANCE:
            problems.append(
                f'T1: map->odom * odom->base differs from the pose: {compared} compared, '
                f'{len(missing)} without a transform ({missing[:5]}), worst {worst_t:.2e} m '
                f'and {worst_r:.2e}')
        if tolerance >= 1.0:
            if any(abs(lag) > 1e-9 for lag in lags):
                problems.append(
                    f'T2: lag is not 0 in every sample: max {max(lags):.4f} s, '
                    f'{sum(1 for lag in lags if abs(lag) > 1e-9)} of {len(lags)}')
            if pass_ratio < MIN_PASS_RATIO:
                problems.append(f'T3: the filter passed {pass_ratio:.3f} < {MIN_PASS_RATIO}')
            if not median_wait <= MAX_WAIT_S:
                problems.append(f'T3: median wait {median_wait:.4f} s > {MAX_WAIT_S} s')
        else:
            if lag_fraction < MIN_LAG_FRACTION:
                problems.append(f'T2: lag > 0 in {lag_fraction:.3f} < {MIN_LAG_FRACTION}')
            if not median_lag >= MIN_LAG_IN_FRAMES * frame_period:
                problems.append(
                    f'T2: median lag {median_lag:.4f} s < {MIN_LAG_IN_FRAMES} F '
                    f'({MIN_LAG_IN_FRAMES * frame_period:.4f} s)')
            if not median_wait >= frame_period - WAIT_SLACK_S:
                problems.append(
                    f'T3: median wait {median_wait:.4f} s < F - {WAIT_SLACK_S} '
                    f'({frame_period - WAIT_SLACK_S:.4f} s)')
        self.assertEqual(problems, [], '; '.join(problems))


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_exit_code(self, proc_info):
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=[launch_testing.asserts.EXIT_OK, -2, 130])
