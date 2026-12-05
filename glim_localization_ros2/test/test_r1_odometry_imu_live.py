# Copyright (c) 2026 atinfinity
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
R1 with localization_ros.publish_odometry_imu on, through a live glim_rosnode.

Headless; no display. Live only: under glim_rosbag the IMU stream runs ahead of the estimate, so
the output would be off most of the time (see docs/ros2.md).

Inputs come from scripts/test_colcon.sh (see test_r1_extension.py): GLIM_R1_BAG, GLIM_R1_DATA and
GLIM_R1_MAP. The test publishes the /imu and /points messages of the bag itself, in real time (as
test_r1_initialpose_lead.py does), with the acceleration of every IMU sample converted to [g] and
both time offsets (glim_ros.imu_time_offset, points_time_offset) at 100 s. The config leaves
glim_ros.acc_scale at 0, so GLIM and the extension both detect the unit from the first sample; an
extension that did not apply it would integrate an acceleration 9.8 times too small (the mutant
drifted by 0.10 m). The checks are those of test_r2_odometry_imu.py
(integration_helpers.imu_rate_problems), counted from SETTLE_S after the first pose, with the same
bounds, since the estimate is the same data. The extension's own best-effort IMU subscription
(depth 10) may drop samples under load: an IMU gap suspends the output until the next frame, so the
count rule is the one that can fail on a slow runner (a finding to report, not a rule to loosen).
"""
import atexit
import json
import os
import shutil
import sys
import tempfile
import time
import unittest

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from geometry_msgs.msg import PoseWithCovarianceStamped
import launch
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import launch_testing.markers
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu, PointCloud2

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import integration_helpers  # noqa: E402, I100
import r2_helpers  # noqa: E402, I100

NODE = '/glim_ros'
OFFSET_S = 100.0  # glim_ros.imu_time_offset and points_time_offset: the output must add it too
FAR_STAMP_S = 1.7e9  # a wall-clock stamp, replaced at the first IMU sample (see the lead test)
G = 9.80665
SETTLE_S = 3.0
MAX_TRANS_M = 0.0121  # as test_r2_odometry_imu.py (R1 runs: 0.00398 m, 0.0692 deg at worst)
MAX_ROT_DEG = 0.259
# GLIM subscribes to /imu itself, and the extension once (reference of /initialpose, output)
IMU_SUBSCRIBERS = 2


def edit_config(path, section, values):
    config = r2_helpers.strip_comments(path)
    config[section].update(values)
    with open(path, 'w') as f:
        json.dump(config, f)


def make_config_dir(dst, map_path):
    """Copy config/r1 with the map path, loss-free queues and publish_odometry_imu on."""
    shutil.copytree(
        os.path.join(get_package_share_directory('glim_localization_ros2'), 'config', 'r1'), dst)
    edit_config(
        os.path.join(dst, 'config_odometry_localization_cpu.json'), 'odometry_estimation',
        {'map_path': map_path})
    config_ros = os.path.join(dst, 'config_ros.json')
    edit_config(
        config_ros, 'glim_ros',
        {'imu_time_offset': OFFSET_S, 'points_time_offset': OFFSET_S,
         'imu_qos': {'profile': 'default', 'reliability': 'reliable', 'depth': 10000},
         'points_qos': {'profile': 'default', 'reliability': 'reliable', 'depth': 1000}})
    edit_config(config_ros, 'localization_ros', {'publish_odometry_imu': True})
    return dst


@pytest.mark.launch_test
@launch_testing.markers.keep_alive
def generate_test_description():
    r2_helpers.require_env('GLIM_R1_BAG')
    r2_helpers.require_env('GLIM_R1_DATA')
    work_dir = tempfile.mkdtemp(prefix='glim_r1_odometry_imu_')
    atexit.register(shutil.rmtree, work_dir, ignore_errors=True)
    config_dir = make_config_dir(
        os.path.join(work_dir, 'config'), r2_helpers.require_env('GLIM_R1_MAP'))
    glim_rosnode = os.path.join(get_package_prefix('glim_ros'), 'lib', 'glim_ros', 'glim_rosnode')
    proc = launch.actions.ExecuteProcess(
        cmd=['stdbuf', '-oL', '-eL', glim_rosnode, '--ros-args',
             '-p', f'config_path:={config_dir}',
             '-p', f"dump_path:={os.path.join(work_dir, 'dump')}"],
        output='screen',
    )
    return launch.LaunchDescription([proc, launch_testing.actions.ReadyToTest()]), {'proc': proc}


def in_grams(data):
    """Return the serialized Imu message with the acceleration divided by g."""
    msg = deserialize_message(data, Imu)
    a = msg.linear_acceleration
    a.x, a.y, a.z = a.x / G, a.y / G, a.z / G
    return msg


def make_pose(gt_row, stamp):
    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = 'map'
    msg.header.stamp.sec = int(stamp)
    msg.header.stamp.nanosec = int(round((stamp - int(stamp)) * 1e9))
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    p.x, p.y, p.z = gt_row[1:4]
    q.x, q.y, q.z, q.w = gt_row[4:8]
    return msg


class TestR1OdometryImuLive(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.client = r2_helpers.R2Client(
            'r1_odometry_imu_client', r2_helpers.require_env('GLIM_R1_DATA'), target=NODE)
        node = cls.client.node
        cls.pose_pub = node.create_publisher(
            PoseWithCovarianceStamped, '/initialpose',
            QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
        qos = QoSProfile(depth=20000, reliability=ReliabilityPolicy.RELIABLE)
        cls.odometry, cls.odometry_imu = [], []
        node.create_subscription(Odometry, f'{NODE}/odometry', cls.odometry.append, qos)
        node.create_subscription(Odometry, f'{NODE}/odometry_imu', cls.odometry_imu.append, qos)

    @classmethod
    def tearDownClass(cls):
        cls.client.destroy()
        rclpy.shutdown()

    def feed(self, messages):
        """Publish the messages in real time (their bag times) until the last pose arrives."""
        c = self.client
        imu_pub = c.node.create_publisher(
            Imu, '/imu', QoSProfile(depth=10000, reliability=ReliabilityPolicy.RELIABLE))
        points_pub = c.node.create_publisher(
            PointCloud2, '/points', QoSProfile(depth=1000, reliability=ReliabilityPolicy.RELIABLE))
        publishers = {'/imu': imu_pub, '/points': points_pub}
        # Counted on the publishers, so that GLIM's reliable readers lose nothing at the start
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
            if c.poses and r2_helpers.stamp_s(c.poses[-1].header.stamp) >= last - 0.25:
                c.spin_for(1.0)  # status and TF follow the pose
                return
            if index == len(messages):
                if ended_at is None or len(c.poses) != pose_count:
                    ended_at, pose_count = time.monotonic(), len(c.poses)
                elif time.monotonic() - ended_at > r2_helpers.PLAYER_GRACE_S:
                    raise AssertionError(
                        f'the data are out and no pose came for {r2_helpers.PLAYER_GRACE_S} s: '
                        f'{len(c.poses)} poses; {c.coverage_report()}')
        raise AssertionError(
            f'the last pose (stamp {last:.2f}) did not arrive within {r2_helpers.DEADLINE_S} s; '
            f'{len(c.poses)} poses; {c.coverage_report()}')

    def test_odometry_imu_in_grams(self, proc_info, proc_output, proc):
        c = self.client
        raw = r2_helpers.read_bag(r2_helpers.require_env('GLIM_R1_BAG'), ['/imu', '/points'])
        messages = [
            (t, topic, in_grams(data) if topic == '/imu' else data) for t, topic, data in raw]
        c.wait_until(lambda: self.pose_pub.get_subscription_count() >= 1,
                     'the extension did not subscribe to /initialpose')
        # A far stamp, as the lead test sends: the first IMU sample re-issues it for the next frame
        self.pose_pub.publish(make_pose(c.gt[0], FAR_STAMP_S))
        self.feed(messages)

        self.assertTrue(c.poses, 'no pose')
        after = r2_helpers.stamp_s(c.poses[0].header.stamp) + SETTLE_S
        before = r2_helpers.stamp_s(c.poses[-1].header.stamp)
        output = b''.join(chunk.text for chunk in proc_output[proc]).decode(errors='replace')
        self.assertIn('acc_scale=9.80665', output, 'the extension did not detect [g]')
        problems, description = integration_helpers.imu_rate_problems(
            c.poses, self.odometry, self.odometry_imu, c.transforms, after, before,
            MAX_TRANS_M, MAX_ROT_DEG)
        print('ODOMETRY_IMU_R1: ' + description)
        self.assertEqual(problems, [], f'{"; ".join(problems)} ({description})')


@launch_testing.post_shutdown_test()
class TestR1OdometryImuLiveShutdown(unittest.TestCase):
    def test_exit_code(self, proc_info):
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=[launch_testing.asserts.EXIT_OK, -2, 130])
