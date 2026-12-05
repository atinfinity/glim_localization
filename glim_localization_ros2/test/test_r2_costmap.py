# Copyright (c) 2026 atinfinity
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
R2 in tf_mode external_odom next to a real nav2_costmap_2d node (the image's apt package).

Headless; no display. Everything runs on sim time (the bag player publishes /clock) at the bag's
own rate 1.0.

Inputs come from scripts/test_colcon.sh (see there), through environment variables:
  GLIM_R1_BAG   the bag made by scripts/replay_to_bag.py; only /imu and /points are played
  GLIM_R1_DATA  the replay dataset the bag was made from (traj_gt.txt is the ground truth)
  GLIM_R1_MAP   the map dump of the same scene

The node runs with map_odom_transform_tolerance 1.0 and nothing else changed. test/costmap.yaml is
a minimal rolling global costmap (frame map, base_link) with one obstacle layer on /points. The
tf2_consumer_probe of test_r2_tf_consumer.py is used only as the source of odom->base_link (the
ground truth after a fixed offset, so that map->odom is not the identity), and a static transform
places the cloud frame lidar at base_link (the config of the node has T_base_imu and T_lidar_imu
at the identity). The criteria are frozen (issue comment 7433077211, posted before anything was
written or run); a failure is a finding to report, not a threshold to retune.
  C1 the costmap activates through its lifecycle within 60 s (from the request to ACTIVE).
  C2 a published costmap has at least one lethal cell.
  C3 after SETTLE_S from the first pose, no log line contains "Message Filter dropping" or
     "Could not get robot pose".

The costmap blocks its activation until map->base_link exists, which needs the node to publish,
so the bag is played while the activation is pending. Its obstacle layer subscribes to /points
when it activates, so its match with the player cannot be waited for before the bag resumes;
the node and the probe (the source of odom->base_link) are.

On this synthetic data the costmap cannot tell the tolerance 0 from 1.0 (a drop needs a latency of
about 0.2 s), which test_r2_tf_consumer.py measures. This test only shows that a real navigation
consumer accepts the transforms.
"""
import json
import os
import sys
import time
import unittest

from ament_index_python.packages import get_package_prefix
from diagnostic_msgs.msg import DiagnosticArray
import launch
from launch_ros.actions import Node
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import launch_testing.markers
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from nav_msgs.msg import OccupancyGrid
import pytest
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import integration_helpers  # noqa: E402, I100
import r2_helpers  # noqa: E402, I100
from glim_localization_msgs.srv import Initialize  # noqa: E402, I100

TOLERANCE = 1.0
SETTLE_S = 3.0
INIT_AT_S = 2.0  # from the first frame (see test_r2_imu_gap.py for why not the bag's pose)
ACTIVATE_TIMEOUT_S = 60.0  # C1
LETHAL = 100  # a lethal cell in an OccupancyGrid made by the costmap publisher
FORBIDDEN = ('Message Filter dropping', 'Could not get robot pose')  # C3
REPORT_TIMEOUT_S = 30.0
COSTMAP = '/costmap'


def make_config_dir():
    """Copy the config (r2_helpers.make_config_dir), with external_odom and the tolerance."""
    config_dir = r2_helpers.make_config_dir()
    path = os.path.join(config_dir, 'config_ros.json')
    config = r2_helpers.strip_comments(path)
    config['localization_ros'].update({
        'tf_mode': 'external_odom', 'map_odom_transform_tolerance': TOLERANCE})
    with open(path, 'w') as f:
        json.dump(config, f)
    return config_dir


@pytest.mark.launch_test
@launch_testing.markers.keep_alive
def generate_test_description():
    r2_helpers.require_env('GLIM_R1_BAG')
    data = r2_helpers.require_env('GLIM_R1_DATA')
    here = os.path.dirname(os.path.abspath(__file__))
    proc = r2_helpers.node_process(make_config_dir(), r2_helpers.require_env('GLIM_R1_MAP'))
    probe = launch.actions.ExecuteProcess(
        cmd=[
            os.path.join(
                get_package_prefix('glim_localization_ros2'), 'lib', 'glim_localization_ros2',
                'tf_consumer_probe'),
            '--ros-args', '-p', 'use_sim_time:=true',
            '-p', f'gt_path:={os.path.join(data, "traj_gt.txt")}'],
        output='screen')
    lidar = Node(
        package='tf2_ros', executable='static_transform_publisher', output='screen',
        arguments=[
            '--x', '0', '--y', '0', '--z', '0', '--roll', '0', '--pitch', '0', '--yaw', '0',
            '--frame-id', 'base_link', '--child-frame-id', 'lidar'])
    costmap = Node(
        package='nav2_costmap_2d', executable='nav2_costmap_2d', name='costmap',
        parameters=[os.path.join(here, 'costmap.yaml')], output='screen')
    return (
        launch.LaunchDescription(
            [proc, probe, lidar, costmap, launch_testing.actions.ReadyToTest()]),
        {'proc': proc, 'probe': probe, 'lidar': lidar, 'costmap': costmap})


class TestR2Costmap(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.client = r2_helpers.R2Client(
            'r2_costmap_client', r2_helpers.require_env('GLIM_R1_DATA'))
        cls.reports = []
        cls.client.node.create_subscription(
            DiagnosticArray, '/tf_consumer_probe/report',
            cls.reports.append, 10)
        # The costmap publishes with transient local, reliable, depth 1
        cls.grids = []
        cls.client.node.create_subscription(
            OccupancyGrid, COSTMAP, cls.grids.append,
            QoSProfile(
                depth=10, reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL))

    @classmethod
    def tearDownClass(cls):
        cls.client.destroy()
        rclpy.shutdown()

    def costmap_transition(self, transition_id):
        c = self.client
        request = ChangeState.Request()
        request.transition.id = transition_id
        return c.call(
            c.node.create_client(ChangeState, f'{COSTMAP}/change_state'), request,
            REPORT_TIMEOUT_S).success

    def test_costmap(self, proc_info, proc_output, proc):
        c = self.client
        self.assertTrue(c.transition(Transition.TRANSITION_CONFIGURE))
        self.assertTrue(c.transition(Transition.TRANSITION_ACTIVATE))
        self.assertEqual(c.state(), State.PRIMARY_STATE_ACTIVE)
        c.wait_for_subscribers(['/imu', '/points'])
        c.wait_until(lambda: self.reports, 'the probe published no report')
        self.assertTrue(self.costmap_transition(Transition.TRANSITION_CONFIGURE))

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

        # The activation waits for map->base_link, so it is only requested here and completes
        # while the bag plays
        change = ChangeState.Request()
        change.transition.id = Transition.TRANSITION_ACTIVATE
        activate = c.node.create_client(ChangeState, f'{COSTMAP}/change_state')
        self.assertTrue(activate.wait_for_service(timeout_sec=REPORT_TIMEOUT_S))
        requested = time.monotonic()
        future = activate.call_async(change)
        state = {'activated_s': None, 'mark': None}

        def during():
            if state['activated_s'] is None and future.done():
                state['activated_s'] = time.monotonic() - requested
            if (state['mark'] is None and c.poses and r2_helpers.stamp_s(
                    c.poses[-1].header.stamp) >= r2_helpers.stamp_s(
                        c.poses[0].header.stamp) + SETTLE_S):
                state['mark'] = len(list(proc_output))

        node_matched = r2_helpers.wait_for_node_matched(proc_output)

        def all_matched(topics):
            node_matched(topics)
            self.reports.clear()
            c.wait_until(
                lambda: self.reports and all(
                    int(integration_helpers.parse_report(self.reports[-1])[key]) >= 1
                    for key in ('imu_publishers', 'points_publishers')),
                'the probe did not match the player', REPORT_TIMEOUT_S)

        c.play_and_wait(
            r2_helpers.require_env('GLIM_R1_BAG'), ['/imu', '/points'], during=during,
            node_matched=all_matched)
        c.spin_for(2.0)
        during()
        if state['activated_s'] is None:
            c.wait_until(
                future.done, 'C1: the costmap did not activate (the time left of its 60 s)',
                max(requested + ACTIVATE_TIMEOUT_S - time.monotonic(), 0.1))
            state['activated_s'] = time.monotonic() - requested

        self.check(c, proc_output, future, state)

    def check(self, c, proc_output, future, state):
        lethal = [sum(1 for v in g.data if v == LETHAL) for g in self.grids]
        mark = state['mark']
        late = [] if mark is None else list(proc_output)[mark:]
        lines = [
            line for io in late for line in io.text.decode(errors='replace').splitlines()
            if any(text in line for text in FORBIDDEN)]
        print(
            f'Costmap: activated {state["activated_s"]:.2f} s after the request '
            f'(limit {ACTIVATE_TIMEOUT_S} s); {len(self.grids)} costmaps published, lethal cells '
            f'min {min(lethal, default=0)} max {max(lethal, default=0)} last '
            f'{lethal[-1] if lethal else 0}, {self.grids[-1].info.width if self.grids else 0} x '
            f'{self.grids[-1].info.height if self.grids else 0} cells; {len(late)} outputs after '
            f'the settle mark, {len(lines)} forbidden lines')
        problems = []
        if not future.result() or not future.result().success:
            problems.append('C1: the activation was refused')
        elif state['activated_s'] > ACTIVATE_TIMEOUT_S:
            problems.append(f'C1: activated after {state["activated_s"]:.1f} s')
        if self.costmap_state(c) != State.PRIMARY_STATE_ACTIVE:
            problems.append('C1: the costmap is not ACTIVE')
        if not lethal or max(lethal) < 1:
            problems.append(f'C2: {len(lethal)} costmaps published, no lethal cell')
        if mark is None:
            problems.append('C3: the settle mark was never reached')
        if lines:
            problems.append(f'C3: {len(lines)} forbidden log lines, for example {lines[:3]}')
        self.assertEqual(problems, [], '; '.join(problems))
        self.assertTrue(self.costmap_transition(Transition.TRANSITION_DEACTIVATE))
        self.assertTrue(self.costmap_transition(Transition.TRANSITION_CLEANUP))
        self.assertTrue(c.transition(Transition.TRANSITION_DEACTIVATE))

    def costmap_state(self, c):
        return c.call(
            c.node.create_client(GetState, f'{COSTMAP}/get_state'),
            GetState.Request()).current_state.id


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_exit_code(self, proc_info, proc, probe, lidar, costmap):
        ok = [launch_testing.asserts.EXIT_OK, -2, 130]
        for process in (proc, probe, lidar):
            launch_testing.asserts.assertExitCodes(
                proc_info, allowable_exit_codes=ok, process=process)
        # nav2_costmap_2d 1.3.14 (the Jazzy apt package) crashes with SIGSEGV in its preshutdown
        # callback when it receives SIGINT after any configure, with or without a bond, after
        # deactivate and cleanup, and after shutdown (checked outside this test, with the node
        # alone); an unconfigured node exits with 0. It happens after the checks above.
        # This allows -11 only here, at shutdown: a crash during the run still fails, before
        # activation by C1 (the activation never completes) and after it by the get_state,
        # DEACTIVATE and CLEANUP calls of the test, which raise when the node is gone.
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=ok + [-11], process=costmap)
