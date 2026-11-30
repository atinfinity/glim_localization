# Copyright (c) 2026 atinfinity
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
R1 clamp of an /initialpose far ahead of the received IMU data, through a live glim_rosnode.

Headless; no display.

Inputs come from scripts/test_colcon.sh (see test_r1_extension.py): GLIM_R1_BAG, GLIM_R1_DATA and
GLIM_R1_MAP. The /imu and /points messages of the bag are published by the test itself, in real
time, once every subscriber has matched the test's publishers (counted on the publishers, so
GLIM's reliable readers lose nothing at the start; the extension's best-effort /imu reader still
may: `ros2 bag play` against a node that matches it late lost the first
second of the bag, and with it the first frames). The test also sends the /initialpose messages:
  1. before the first IMU sample, a pose stamped with a clock that is years ahead of the data (as
     RViz stamps with the wall clock under a bag played without --clock). The extension cannot
     check it yet and holds it; the first IMU sample re-issues it for the next frame, with a
     warning. Frames must come out from the first frame on, and the pose must have been applied.
  2. while the frames are published, a pose stamped with the frame time of a frame about 1 s ahead
     (the same clock as the data): it must not be clamped and must not produce a warning.
  3. later, a pose with the wall-clock stamp again, now with a fresh reference: it is clamped at
     once, with a warning, and frames keep coming.
imu_time_offset = points_time_offset = OFFSET_S puts the data stamps far from the bag's header
stamps: a check that used the wrong sign of the offset would see the correct pose of 2. as far
ahead. No assertion depends on how fast the node runs: the data are lossless and in order, and the
checks are on stamps, counts and bounds in data time. Only the deadlines are wall time, and they
fail the test.
"""
import atexit
import json
import os
import re
import shutil
import sys
import tempfile
import time
import unittest

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from geometry_msgs.msg import PoseWithCovarianceStamped
from glim_localization_msgs.msg import LocalizationStatus
import launch
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import launch_testing.markers
import pytest
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
import rosbag2_py
from sensor_msgs.msg import Imu, PointCloud2

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import r2_helpers  # noqa: E402, I100

NODE = '/glim_ros'
OFFSET_S = 100.0
FAR_STAMP_S = 1.7e9  # a wall-clock stamp
SECOND_POSE_AFTER_S = 3.0  # of data, from the first frame
SECOND_POSE_LEAD_S = 1.0  # of data, ahead of the newest pose
THIRD_POSE_AFTER_S = 6.0  # of data, from the first frame
THIRD_POSE_LEAD_S = 0.1  # of data, ahead of the newest pose
SETTLE_S = 3.0
MAX_TRANS_M = 0.2
MAX_ROT_DEG = 2.0
WARNING = 'ahead of the newest received IMU sample'
# GLIM subscribes to /imu itself and the extension subscribes to it for the reference
IMU_SUBSCRIBERS = 2
# A frame period is 0.1 s (10 Hz). The frames the test drops on purpose: the correct pose of 2.
# is stamped SECOND_POSE_LEAD_S ahead of the newest pose, so the frames in between are dropped
# (9 seen), and feeding stops once the newest pose is near the end, so the last 2 frames are not
# published. That makes 11; 2 are spare
FRAME_PERIOD_S = 0.1
DROPPED_FRAMES = round(SECOND_POSE_LEAD_S / FRAME_PERIOD_S) + 3
# The first pose is the first frame the odometry can take: its IMU data have arrived. A frame is
# published at most this far (in data time) after the first IMU sample received
FIRST_POSE_SLACK_S = 0.15


def read_bag(path):
    """Return the serialized /imu and /points messages of the bag: [(t_ns, topic, bytes)]."""
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=path, storage_id=''),
        rosbag2_py.ConverterOptions('', ''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=['/imu', '/points']))
    messages = []
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        messages.append((t_ns, topic, data))
    return messages


def reset_history(statuses):
    """Return the status stamps (data time) at which reset_count grew, with the reason."""
    history, count = [], 0
    for status in statuses:
        if status.reset_count != count:
            count = status.reset_count
            history.append(
                (round(r2_helpers.stamp_s(status.header.stamp) - OFFSET_S, 2), count,
                 status.last_reset_reason))
    return history


def edit_config(path, section, values):
    config = r2_helpers.strip_comments(path)
    config[section].update(values)
    with open(path, 'w') as f:
        json.dump(config, f)


def make_config_dir(dst, map_path):
    """Copy config/r1 with the map path, the time offsets and loss-free input queues."""
    shutil.copytree(
        os.path.join(get_package_share_directory('glim_localization_ros2'), 'config', 'r1'), dst)
    edit_config(
        os.path.join(dst, 'config_odometry_localization_cpu.json'), 'odometry_estimation',
        {'map_path': map_path})
    # A test must not lose a message in DDS: a lost IMU sample is an IMU gap and a reset
    edit_config(
        os.path.join(dst, 'config_ros.json'), 'glim_ros',
        {'imu_time_offset': OFFSET_S, 'points_time_offset': OFFSET_S,
         'imu_qos': {'profile': 'default', 'reliability': 'reliable', 'depth': 10000},
         'points_qos': {'profile': 'default', 'reliability': 'reliable', 'depth': 1000}})
    return dst


@pytest.mark.launch_test
@launch_testing.markers.keep_alive
def generate_test_description():
    r2_helpers.require_env('GLIM_R1_BAG')
    r2_helpers.require_env('GLIM_R1_DATA')
    work_dir = tempfile.mkdtemp(prefix='glim_r1_lead_')
    atexit.register(shutil.rmtree, work_dir, ignore_errors=True)
    config_dir = make_config_dir(
        os.path.join(work_dir, 'config'), r2_helpers.require_env('GLIM_R1_MAP'))
    glim_rosnode = os.path.join(get_package_prefix('glim_ros'), 'lib', 'glim_ros', 'glim_rosnode')
    proc = launch.actions.ExecuteProcess(
        # stdbuf: the node logs through stdio, which a pipe buffers; the test reads the warning
        # while the node runs
        cmd=['stdbuf', '-oL', '-eL', glim_rosnode, '--ros-args',
             '-p', f'config_path:={config_dir}',
             '-p', f"dump_path:={os.path.join(work_dir, 'dump')}"],
        output='screen',
    )
    return launch.LaunchDescription([proc, launch_testing.actions.ReadyToTest()]), {'proc': proc}


def make_pose(gt_row, stamp):
    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = 'map'
    msg.header.stamp.sec = int(stamp)
    msg.header.stamp.nanosec = int(round((stamp - int(stamp)) * 1e9))
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    p.x, p.y, p.z = gt_row[1:4]
    q.x, q.y, q.z, q.w = gt_row[4:8]
    return msg


class TestR1InitialposeLead(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.client = r2_helpers.R2Client(
            'r1_lead_test_client', r2_helpers.require_env('GLIM_R1_DATA'), target=NODE)
        cls.pub = cls.client.node.create_publisher(
            PoseWithCovarianceStamped, '/initialpose',
            QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))

    @classmethod
    def tearDownClass(cls):
        cls.client.destroy()
        rclpy.shutdown()

    def feed(self, messages, during):
        """
        Publish the messages in real time (their bag times), until the last pose arrives.

        `during` is called after every spin. Fails when a deadline is reached, or when the bag is
        out and no pose came for PLAYER_GRACE_S.
        """
        c = self.client
        imu_pub = c.node.create_publisher(
            Imu, '/imu', QoSProfile(depth=10000, reliability=ReliabilityPolicy.RELIABLE))
        points_pub = c.node.create_publisher(
            PointCloud2, '/points', QoSProfile(depth=1000, reliability=ReliabilityPolicy.RELIABLE))
        publishers = {'/imu': imu_pub, '/points': points_pub}
        # Counted on the publishers: a reliable publisher sends to the readers it has matched, so
        # with these counts GLIM's reliable subscriptions lose nothing at the start of the bag.
        # The extension's best-effort /imu subscription may still miss the first samples
        c.wait_until(
            lambda: imu_pub.get_subscription_count() >= IMU_SUBSCRIBERS and
            points_pub.get_subscription_count() >= 1,
            'the node did not match the /imu and /points publishers')
        last = c.gt_stamps[-1] + OFFSET_S
        t_first = messages[0][0]
        start = time.monotonic()
        index = 0
        deadline = start + r2_helpers.DEADLINE_S
        ended_at, pose_count = None, 0
        while time.monotonic() < deadline:
            elapsed_ns = (time.monotonic() - start) * 1e9
            while index < len(messages) and messages[index][0] - t_first <= elapsed_ns:
                publishers[messages[index][1]].publish(messages[index][2])
                index += 1
            rclpy.spin_once(c.node, timeout_sec=0.005)
            during()
            if c.poses and r2_helpers.stamp_s(c.poses[-1].header.stamp) >= last - 0.25:
                c.spin_for(1.0)  # status and TF follow the pose
                return
            if index == len(messages):
                if ended_at is None or len(c.poses) != pose_count:
                    ended_at, pose_count = time.monotonic(), len(c.poses)
                elif time.monotonic() - ended_at > r2_helpers.PLAYER_GRACE_S:
                    raise AssertionError(
                        f'the data are out and no pose came for {r2_helpers.PLAYER_GRACE_S} s: '
                        f'{len(c.poses)} poses; {c.coverage_report(OFFSET_S)}')
        raise AssertionError(
            f'the last pose (stamp {last:.2f}) did not arrive within {r2_helpers.DEADLINE_S} s; '
            f'{len(c.poses)} poses; {c.coverage_report(OFFSET_S)}')

    def test_far_pose_is_clamped_and_a_correct_one_is_not(self, proc_info, proc_output, proc):
        c = self.client
        t0 = c.gt_stamps[0]
        messages = read_bag(r2_helpers.require_env('GLIM_R1_BAG'))
        first_imu = next(
            deserialize_message(data, Imu).header.stamp for _, topic, data in messages
            if topic == '/imu')
        first_imu_stamp = r2_helpers.stamp_s(first_imu) + OFFSET_S
        # The pose goes out only when the extension's subscription has matched this publisher
        # (reliable, so it is delivered), before any sensor data
        c.wait_until(lambda: self.pub.get_subscription_count() >= 1,
                     'the extension did not subscribe to /initialpose')
        self.pub.publish(make_pose(c.gt[0], FAR_STAMP_S))

        sent = []
        resets_before_second = []  # reset_count when the second pose is sent

        def row_at(stamp):
            return min(c.gt, key=lambda r: abs(r[0] + OFFSET_S - stamp))

        def send_later():
            if len(sent) >= 2 or not c.poses:
                return
            newest = r2_helpers.stamp_s(c.poses[-1].header.stamp)
            if len(sent) == 0 and newest >= t0 + OFFSET_S + SECOND_POSE_AFTER_S:
                resets_before_second.append(c.statuses[-1].reset_count if c.statuses else 0)
                row = row_at(newest + SECOND_POSE_LEAD_S)
                self.pub.publish(make_pose(row, row[0] + OFFSET_S))
                sent.append(row[0] + OFFSET_S)
            elif len(sent) == 1 and newest >= t0 + OFFSET_S + THIRD_POSE_AFTER_S:
                self.pub.publish(make_pose(row_at(newest + THIRD_POSE_LEAD_S), FAR_STAMP_S))
                sent.append(FAR_STAMP_S)

        self.feed(messages, send_later)
        self.assertEqual(len(sent), 2, 'the later poses were not sent')

        output = b''.join(chunk.text for chunk in proc_output[proc]).decode(errors='replace')
        warnings = re.findall(rf'/initialpose stamp is ([0-9.]+) s {WARNING}', output)
        # Exactly two: the far poses. The correct one (same clock as the data) is not clamped
        self.assertEqual(len(warnings), 2, f'warnings: {warnings}')
        self.assertTrue(all(float(w) > 1e8 for w in warnings), f'warnings: {warnings}')

        # The first warning is the re-issue of the first pose at the first IMU sample the
        # extension received: its stamp is the far stamp minus the amount. The extension's own
        # subscription is best effort with depth 10, so under load it may miss the first samples
        # (GLIM's, reliable and deep, does not): this is not an error, but it can never be earlier
        # than the bag, and the checks below are relative to it
        received_first = FAR_STAMP_S - float(warnings[0])
        self.assertGreaterEqual(
            received_first, first_imu_stamp - 0.001,
            'the extension received an IMU sample from before the bag')

        # The pose is applied at the next frame after that re-issue: no later than the first
        # frame after the first sample received (and a frame period of slack), whatever the speed
        # of the node: stamps are data time
        first = r2_helpers.stamp_s(c.poses[0].header.stamp)
        print(f'R1LEAD first_pose={first - OFFSET_S:.3f} received_first='
              f'{received_first - OFFSET_S:.3f} bag_first={first_imu_stamp - OFFSET_S:.3f}')
        self.assertGreaterEqual(first, t0 + OFFSET_S - 1e-6, 'a pose before the first frame')
        self.assertLessEqual(
            first, max(received_first, t0 + OFFSET_S) + FIRST_POSE_SLACK_S,
            f'the first pose is late: first pose {first - OFFSET_S:.3f}, first IMU sample '
            f'received {received_first - OFFSET_S:.3f}, first frame {t0:.3f} (data time); '
            + c.coverage_report(OFFSET_S))

        # Coverage from the first pose on; the frames dropped on purpose are DROPPED_FRAMES
        frames = sum(1 for s in c.gt_stamps if s + OFFSET_S >= first - 1e-6)
        self.assertGreaterEqual(
            len(c.poses), frames - DROPPED_FRAMES,
            f'{len(c.poses)} poses for {frames} frames from the first pose '
            f'(at most {DROPPED_FRAMES} dropped on purpose); ' + c.coverage_report(OFFSET_S))
        worst_trans, worst_rot, checked = c.pose_errors(t0 + SETTLE_S, OFFSET_S)
        self.assertGreater(checked, 0)
        self.assertLessEqual(worst_trans, MAX_TRANS_M, f'translation error {worst_trans:.3f} m')
        self.assertLessEqual(worst_rot, MAX_ROT_DEG, f'rotation error {worst_rot:.3f} deg')

        # External resets: the first pose, then the correct and the clamped one. The data are
        # lossless and in order, so there is no IMU gap (a self-reset) whatever the speed of the
        # node. The first pose is one reset, unless the core took the held far-stamped pose at a
        # frame before the extension received its first IMU sample (the extension's own
        # subscription is best effort and can be behind GLIM's): the re-issue is then a second
        # reset, a known limit. That case has no pose on the first frame, which the core consumed
        # for the held pose; any other extra reset fails
        first_resets = resets_before_second[0]
        deadline = time.monotonic() + 10.0
        while c.statuses[-1].reset_count < first_resets + 2 and time.monotonic() < deadline:
            c.spin_for(0.2)
        final = c.statuses[-1]
        self.assertIn(first_resets, (1, 2), f'resets before the second pose: {first_resets}')
        if first_resets == 2:
            self.assertGreater(
                first, t0 + OFFSET_S + 1e-6,
                'the first pose was reset twice but it is on the first frame')
        self.assertEqual(
            final.reset_count, first_resets + 2,
            f'resets (data s, count, reason): {reset_history(c.statuses)}; '
            f'{first_resets} before the second pose; ' + c.coverage_report(OFFSET_S))
        self.assertEqual(final.last_reset_reason, LocalizationStatus.RESET_EXTERNAL)
        self.assertEqual(final.state, LocalizationStatus.TRACKING)


@launch_testing.post_shutdown_test()
class TestR1InitialposeLeadShutdown(unittest.TestCase):
    def test_exit_code(self, proc_info):
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=[launch_testing.asserts.EXIT_OK, -2, 130])
