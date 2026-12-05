# Copyright (c) 2026 atinfinity
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
R2 in tf_mode none under two real robot_localization filters, one on ~/pose, one on ~/odometry.

Headless; no display. Everything runs on sim time (the bag player publishes /clock) at the bag's
own rate.

Inputs come from scripts/test_colcon.sh (see there), through environment variables:
  GLIM_R1_BAG   the bag made by scripts/replay_to_bag.py; only /imu and /points are played
  GLIM_R1_DATA  the replay dataset the bag was made from (traj_gt.txt is the ground truth)
  GLIM_R1_MAP   the map dump of the same scene

The node runs with the covariance example of docs/ros2.md. Two ekf_node of robot_localization (the
image's apt package) run next to it, under the namespaces ekf_pose (pose0 = ~/pose,
test/ekf_pose.yaml) and ekf_odometry (odom0 = ~/odometry, pose and twist,
test/ekf_odometry.yaml). Both use world_frame map and publish no TF. The criteria below are frozen:
a failure is a finding to report, not a threshold to retune. Counted for each filter from SETTLE_S
after the first pose to the last pose.
  E1 output exists: at least 5 messages per bag second on odometry/filtered, frame map, child
     base_link, stamps not decreasing.
  E2 every output is within 0.15 m and 1.5 deg of the ground truth interpolated at its stamp.
  E3 the covariance arrived: the output variance of x is in (1e-6, 0.01] and that of yaw in
     (1e-8, 1e-4] in every message (a zero input would be clamped to 1e-9 by the filter).
  E4 no /diagnostics status of the filters contains "was zero" or "will be ignored".
  E5 ~/pose and ~/odometry themselves are within 0.1 m and 1 deg in the same run.
  E6 (added after the first run, which showed that a wrong ~/odometry child frame passed E1 to E5;
     issue comment 7431966903, posted before it was run) ekf_odometry only: the output variance
     of vx is in (1e-6, 0.01] and that of the yaw rate in (1e-8, 1e-3] in every message. The
     twist variance of ekf_pose is printed, not asserted.
"""
import bisect
import json
import math
import os
import sys
import threading
import unittest

from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseWithCovarianceStamped
import launch
from launch_ros.actions import Node
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import launch_testing.markers
from lifecycle_msgs.msg import State, Transition
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import integration_helpers  # noqa: E402, I100
import r2_helpers  # noqa: E402, I100
from glim_localization_msgs.srv import Initialize  # noqa: E402, I100

FILTERS = {'ekf_pose': 'ekf_pose.yaml', 'ekf_odometry': 'ekf_odometry.yaml'}
OUTPUT_TOPIC = '/{}/odometry/filtered'
SETTLE_S = 3.0
INIT_AT_S = 2.0  # from the first frame (see test_r2_imu_gap.py for why not the bag's pose)
MIN_RATE = 5.0  # E1, messages per bag second
VX_VARIANCE = (1e-6, 0.01)  # E6
YAW_RATE_VARIANCE = (1e-8, 1e-3)  # E6
MAX_TRANS_M, MAX_ROT_DEG = 0.15, 1.5  # E2
X_VARIANCE = (1e-6, 0.01)  # E3
YAW_VARIANCE = (1e-8, 1e-4)  # E3
INPUT_MAX_TRANS_M, INPUT_MAX_ROT_DEG = 0.1, 1.0  # E5
REFUSED = ('was zero', 'will be ignored')  # E4
COVARIANCE = {  # the example of docs/ros2.md
    'pose_covariance_diagonal': [0.01, 0.01, 0.04, 0.0001, 0.0001, 0.0001],
    'twist_covariance_diagonal': [0.01, 0.01, 0.01, 0.001, 0.001, 0.001],
    'degraded_covariance_scale': 4.0}


def make_config_dir():
    """Copy the config (r2_helpers.make_config_dir) with tf_mode none and the covariance."""
    config_dir = r2_helpers.make_config_dir()
    path = os.path.join(config_dir, 'config_ros.json')
    config = r2_helpers.strip_comments(path)
    config['localization_ros'].update({'tf_mode': 'none', **COVARIANCE})
    with open(path, 'w') as f:
        json.dump(config, f)
    return config_dir


@pytest.mark.launch_test
@launch_testing.markers.keep_alive
def generate_test_description():
    r2_helpers.require_env('GLIM_R1_BAG')
    r2_helpers.require_env('GLIM_R1_DATA')
    proc = r2_helpers.node_process(make_config_dir(), r2_helpers.require_env('GLIM_R1_MAP'))
    here = os.path.dirname(os.path.abspath(__file__))
    filters = [
        Node(
            package='robot_localization', executable='ekf_node', name='ekf_filter_node',
            namespace=namespace, parameters=[os.path.join(here, yaml)], output='screen')
        for namespace, yaml in FILTERS.items()]
    return (
        launch.LaunchDescription([proc, *filters, launch_testing.actions.ReadyToTest()]),
        {'proc': proc})


def interpolate(gt, stamps, t):
    """Return (position, quaternion) of the ground truth at t; None outside it."""
    if not stamps[0] <= t <= stamps[-1]:
        return None
    k = max(bisect.bisect_left(stamps, t), 1)
    a, b = gt[k - 1], gt[k]
    r = (t - a[0]) / (b[0] - a[0])
    return ([u + r * (v - u) for u, v in zip(a[1:4], b[1:4])],
            integration_helpers._slerp(a[4:8], b[4:8], r))


def error(gt, stamps, message):
    """Return (stamp, translation error [m], rotation error [deg]) of a pose-bearing message."""
    stamp = r2_helpers.stamp_s(message.header.stamp)
    truth = interpolate(gt, stamps, stamp)
    if truth is None:
        raise AssertionError(f'no ground truth at {stamp}')
    p, q = message.pose.pose.position, message.pose.pose.orientation
    return (
        stamp, math.dist((p.x, p.y, p.z), truth[0]),
        r2_helpers.rot_angle_deg((q.x, q.y, q.z, q.w), truth[1]))


class TestR2Ekf(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.client = r2_helpers.R2Client('r2_ekf_client', r2_helpers.require_env('GLIM_R1_DATA'))
        qos = QoSProfile(depth=5000, reliability=ReliabilityPolicy.RELIABLE)
        node = cls.client.node
        cls.odometry = []
        node.create_subscription(Odometry, '/glim_localization/odometry', cls.odometry.append, qos)
        cls.outputs = {name: [] for name in FILTERS}
        for name, messages in cls.outputs.items():
            node.create_subscription(Odometry, OUTPUT_TOPIC.format(name), messages.append, qos)
        # The latency of ~/pose (sim clock at arrival minus stamp), printed, not a criterion. A
        # node of its own, spun in a thread: the client's spin_once loop lags the 100 Hz /clock.
        cls.latency_node = rclpy.create_node(
            'r2_ekf_latency', parameter_overrides=[Parameter('use_sim_time', value=True)])
        cls.latency = []
        cls.latency_node.create_subscription(
            PoseWithCovarianceStamped, '/glim_localization/pose',
            lambda m: cls.latency.append((
                r2_helpers.stamp_s(m.header.stamp),
                r2_helpers.stamp_s(cls.latency_node.get_clock().now().to_msg()) -
                r2_helpers.stamp_s(m.header.stamp))), qos)
        cls.latency_executor = SingleThreadedExecutor()
        cls.latency_executor.add_node(cls.latency_node)
        cls.latency_thread = threading.Thread(target=cls.latency_executor.spin, daemon=True)
        cls.latency_thread.start()
        cls.diagnostics = []
        node.create_subscription(DiagnosticArray, '/diagnostics', cls.diagnostics.append, qos)

    @classmethod
    def tearDownClass(cls):
        cls.latency_executor.shutdown()
        cls.latency_thread.join(5.0)
        cls.latency_node.destroy_node()
        cls.client.destroy()
        rclpy.shutdown()

    def counts(self):
        node = self.client.node
        return (
            f'~/pose subscribers {node.count_subscribers("/glim_localization/pose")}, '
            f'~/odometry subscribers {node.count_subscribers("/glim_localization/odometry")}, '
            f'poses {len(self.client.poses)}, odometry {len(self.odometry)}, filter outputs '
            + ', '.join(f'{n} {len(m)}' for n, m in self.outputs.items()))

    def test_ekf(self, proc_info, proc_output, proc):
        c = self.client
        self.assertTrue(c.transition(Transition.TRANSITION_CONFIGURE))
        self.assertTrue(c.transition(Transition.TRANSITION_ACTIVATE))
        self.assertEqual(c.state(), State.PRIMARY_STATE_ACTIVE)
        c.wait_for_subscribers(['/imu', '/points'])
        # The filters create their output topic with the first measurement; their nodes exist now
        c.wait_until(
            lambda: {f'/{n}' for n in FILTERS} <= {
                ns for _, ns in c.node.get_node_names_and_namespaces()},
            'a filter node is not in the graph')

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
        # The filters consume the node's output, not the bag. With sim time an ekf_node waits for a
        # clock above 0 before it subscribes, and a paused player publishes 0, so the filters
        # subscribe within milliseconds after the player resumes, while the node publishes its
        # first pose no earlier than INIT_AT_S of bag time later. A pose sent before a filter has
        # matched would be lost; counting starts SETTLE_S after the first pose, and E1 fails if the
        # filter did not follow from there on.
        try:
            c.play_and_wait(
                r2_helpers.require_env('GLIM_R1_BAG'), ['/imu', '/points'],
                node_matched=r2_helpers.wait_for_node_matched(proc_output))
            c.spin_for(1.0)
        except AssertionError as error_:
            raise AssertionError(f'{error_} ({self.counts()})') from error_

        self.check(c)
        self.assertTrue(c.transition(Transition.TRANSITION_DEACTIVATE))

    def check(self, c):
        self.assertTrue(c.poses, 'no pose')
        first_pose = r2_helpers.stamp_s(c.poses[0].header.stamp)
        last_pose = r2_helpers.stamp_s(c.poses[-1].header.stamp)
        after = first_pose + SETTLE_S
        problems, lines = [], []

        # E5, on the inputs of the filters
        pose_errors = [e for e in (error(c.gt, c.gt_stamps, m) for m in c.poses) if e[0] >= after]
        odometry_errors = [
            e for e in (error(c.gt, c.gt_stamps, m) for m in self.odometry) if e[0] >= after]
        for name, errors in (('~/pose', pose_errors), ('~/odometry', odometry_errors)):
            worst_t, worst_r = max(e[1] for e in errors), max(e[2] for e in errors)
            lines.append(
                f'{name}: {len(errors)} compared, worst {worst_t:.4f} m {worst_r:.3f} deg')
            if worst_t > INPUT_MAX_TRANS_M or worst_r > INPUT_MAX_ROT_DEG:
                problems.append(f'E5: {name} worst {worst_t:.4f} m {worst_r:.3f} deg')

        for name, messages in self.outputs.items():
            stamps = [r2_helpers.stamp_s(m.header.stamp) for m in messages]
            window = [m for m, s in zip(messages, stamps) if after <= s <= last_pose]
            needed = MIN_RATE * (last_pose - after)
            errors = [error(c.gt, c.gt_stamps, m) for m in window]
            x_var = [m.pose.covariance[0] for m in window]
            yaw_var = [m.pose.covariance[35] for m in window]
            vx_var = [m.twist.covariance[0] for m in window]
            wz_var = [m.twist.covariance[35] for m in window]
            worst_t, worst_r = max((e[1] for e in errors), default=math.nan), \
                max((e[2] for e in errors), default=math.nan)
            lines.append(
                f'{name}: {len(window)} outputs in {after:.2f}..{last_pose:.2f} (need '
                f'{needed:.0f}, {len(messages)} in all), worst {worst_t:.4f} m {worst_r:.3f} deg, '
                f'x variance {min(x_var, default=math.nan):.3e}..'
                f'{max(x_var, default=math.nan):.3e}, yaw variance '
                f'{min(yaw_var, default=math.nan):.3e}..{max(yaw_var, default=math.nan):.3e}, '
                f'twist variance of vx {min(vx_var, default=math.nan):.3e}..'
                f'{max(vx_var, default=math.nan):.3e}, of yaw rate '
                f'{min(wz_var, default=math.nan):.3e}..{max(wz_var, default=math.nan):.3e}')
            if len(window) < needed:
                problems.append(f'E1 {name}: {len(window)} outputs < {needed:.0f}')
            frames = {(m.header.frame_id, m.child_frame_id) for m in messages}
            if frames != {('map', 'base_link')}:
                problems.append(f'E1 {name}: frames {sorted(frames)}')
            if any(b < a for a, b in zip(stamps, stamps[1:])):
                problems.append(f'E1 {name}: stamps decrease')
            if window and (worst_t > MAX_TRANS_M or worst_r > MAX_ROT_DEG):
                bad = [f'{s:.2f}: {t:.3f} m {r:.3f} deg' for s, t, r in errors
                       if t > MAX_TRANS_M or r > MAX_ROT_DEG]
                problems.append(
                    f'E2 {name}: {len(bad)} outputs over {MAX_TRANS_M} m or {MAX_ROT_DEG} deg: '
                    + ', '.join(bad[:10]))
            if any(not X_VARIANCE[0] < v <= X_VARIANCE[1] for v in x_var):
                problems.append(f'E3 {name}: x variance outside {X_VARIANCE}')
            if any(not YAW_VARIANCE[0] < v <= YAW_VARIANCE[1] for v in yaw_var):
                problems.append(f'E3 {name}: yaw variance outside {YAW_VARIANCE}')
            if name == 'ekf_odometry':
                if any(not VX_VARIANCE[0] < v <= VX_VARIANCE[1] for v in vx_var):
                    problems.append(f'E6 {name}: vx variance outside {VX_VARIANCE}')
                if any(not YAW_RATE_VARIANCE[0] < v <= YAW_RATE_VARIANCE[1] for v in wz_var):
                    problems.append(f'E6 {name}: yaw rate variance outside {YAW_RATE_VARIANCE}')

        statuses = [s for array in self.diagnostics for s in array.status]
        ekf = [s for s in statuses if 'ekf_filter_node' in s.name]
        refused = sorted({
            f'{s.name}: {s.message}' for s in ekf
            if any(text in ' '.join([s.message] + [kv.key + kv.value for kv in s.values])
                   for text in REFUSED)})
        first = ', '.join(
            f'{n} {r2_helpers.stamp_s(m[0].header.stamp) - first_pose:+.2f}'
            for n, m in self.outputs.items() if m)
        lines.append(f'first output relative to the first pose (s): {first or "none"}')
        lines.append(
            f'diagnostics: {len(statuses)} statuses, {len(ekf)} of the filters '
            f'({sorted({s.name for s in ekf})}), {len(refused)} refusing')
        if not ekf:
            problems.append('E4: no diagnostics status of a filter (the check would be empty)')
        if refused:
            problems.append(f'E4: {refused[:5]}')

        latency = [lat for stamp, lat in self.latency if after <= stamp <= last_pose]
        lines.append(
            f'~/pose latency (sim clock at arrival minus stamp): max '
            f'{max(latency, default=math.nan):.3f} s, median '
            f'{integration_helpers.median(latency):.3f} s over {len(latency)}')
        print('EKF: ' + '; '.join(lines))
        self.assertEqual(problems, [], '; '.join(problems))


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_exit_code(self, proc_info):
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=[launch_testing.asserts.EXIT_OK, -2, 130])
