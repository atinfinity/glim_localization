# Copyright (c) 2026 atinfinity
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
R1 clamp of an /initialpose far ahead of the received IMU data, through a live glim_rosnode.

Headless; no display.

Inputs come from scripts/test_colcon.sh (see test_r1_extension.py): GLIM_R1_BAG, GLIM_R1_DATA and
GLIM_R1_MAP. Only /imu and /points of the bag are played, in real time. The test sends the
/initialpose messages itself:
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
ahead. Assertions are on stamps, counts and bounds, not on timing; deadlines fail the test.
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

    def test_far_pose_is_clamped_and_a_correct_one_is_not(self, proc_info, proc_output, proc):
        c = self.client
        t0 = c.gt_stamps[0]
        # The pose goes out only when the extension's subscription has matched this publisher
        # (reliable, so it is delivered), before any sensor data
        c.wait_until(lambda: self.pub.get_subscription_count() >= 1,
                     'the extension did not subscribe to /initialpose')
        self.pub.publish(make_pose(c.gt[0], FAR_STAMP_S))

        sent = []

        def row_at(stamp):
            return min(c.gt, key=lambda r: abs(r[0] + OFFSET_S - stamp))

        def send_later():
            if len(sent) >= 2 or not c.poses:
                return
            newest = r2_helpers.stamp_s(c.poses[-1].header.stamp)
            if len(sent) == 0 and newest >= t0 + OFFSET_S + SECOND_POSE_AFTER_S:
                row = row_at(newest + SECOND_POSE_LEAD_S)
                self.pub.publish(make_pose(row, row[0] + OFFSET_S))
                sent.append(row[0] + OFFSET_S)
            elif len(sent) == 1 and newest >= t0 + OFFSET_S + THIRD_POSE_AFTER_S:
                self.pub.publish(make_pose(row_at(newest + THIRD_POSE_LEAD_S), FAR_STAMP_S))
                sent.append(FAR_STAMP_S)

        c.wait_for_subscribers(['/imu', '/points'])
        c.play_and_wait(
            r2_helpers.require_env('GLIM_R1_BAG'), ['/imu', '/points'], during=send_later,
            time_offset=OFFSET_S)
        self.assertEqual(len(sent), 2, 'the later poses were not sent')

        output = b''.join(chunk.text for chunk in proc_output[proc]).decode(errors='replace')
        warnings = re.findall(rf'/initialpose stamp is ([0-9.]+) s {WARNING}', output)
        # Exactly two: the far poses. The correct one (same clock as the data) is not clamped
        self.assertEqual(len(warnings), 2, f'warnings: {warnings}')
        self.assertTrue(all(float(w) > 1e8 for w in warnings), f'warnings: {warnings}')

        # The far pose was applied at the first frame: the poses start there, and keep coverage
        first = r2_helpers.stamp_s(c.poses[0].header.stamp)
        self.assertAlmostEqual(first, t0 + OFFSET_S, delta=0.15)
        self.assertGreaterEqual(len(c.poses), 0.8 * len(c.gt), c.coverage_report())
        worst_trans, worst_rot, checked = c.pose_errors(t0 + SETTLE_S, OFFSET_S)
        self.assertGreater(checked, 0)
        self.assertLessEqual(worst_trans, MAX_TRANS_M, f'translation error {worst_trans:.3f} m')
        self.assertLessEqual(worst_rot, MAX_ROT_DEG, f'rotation error {worst_rot:.3f} deg')

        # Three external resets: the two clamped poses and the correct one
        deadline = time.monotonic() + 10.0
        while c.statuses[-1].reset_count < 3 and time.monotonic() < deadline:
            c.spin_for(0.2)
        final = c.statuses[-1]
        self.assertEqual(final.reset_count, 3, c.coverage_report())
        self.assertEqual(final.last_reset_reason, LocalizationStatus.RESET_EXTERNAL)
        self.assertEqual(final.state, LocalizationStatus.TRACKING)


@launch_testing.post_shutdown_test()
class TestR1InitialposeLeadShutdown(unittest.TestCase):
    def test_exit_code(self, proc_info):
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=[launch_testing.asserts.EXIT_OK, -2, 130])
