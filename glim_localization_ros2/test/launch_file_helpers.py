# Copyright (c) 2026 atinfinity
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
Shared parts of the tests of the installed launch files (test_launch_*.py).

Not a test module itself.
"""
import os
import time

from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import r2_helpers  # the test files put this directory on sys.path
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2

MAP_TIMEOUT_S = 60.0  # fails the test; not a success path
MIN_POSE_RATIO = 0.9  # as in the R1 and R2 tests
# Points of ~/map for the synthetic fixture map of scripts/test_colcon.sh (5 tiles) at the shipped
# map_cloud_voxel 3.0: 232 with the measurement harness on amd64 (#310; at 0.5 it was 9245 on arm64
# and 9246 on amd64). The fixture floor (z = 0) lies on a voxel plane with 1 cm noise, so a point
# within float rounding of the boundary can move to the neighbouring voxel where GCC contracts to
# FMA (aarch64, not baseline x86-64). Hence a band: 1% (2 points) is far below the change from
# another voxel size (2.0 m gives 529 points, 4.0 m 144) or from the raw map, and still catches
# another map.
EXPECTED_MAP_POINTS = 232
MAP_POINTS_TOLERANCE = 0.01


def include_launch(file_name, arguments):
    """
    Include the installed launch/<file_name> of glim_localization_ros2, headless.

    `arguments` is {name: str}.
    """
    path = os.path.join(get_package_share_directory('glim_localization_ros2'), 'launch', file_name)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path),
        launch_arguments=dict(arguments, rviz='false').items())


def wait_for_latched_map(node, topic, timeout=MAP_TIMEOUT_S):
    """
    Subscribe to `topic` as RViz does (reliable, transient local) and return the first cloud.

    Raises on timeout. Called after the map was published: only a latched publisher delivers it.
    """
    received = []
    qos = QoSProfile(
        depth=1, reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL)
    sub = node.create_subscription(PointCloud2, topic, received.append, qos)
    try:
        end = time.monotonic() + timeout
        while not received:
            if time.monotonic() > end:
                raise AssertionError(f'no latched map on {topic} within {timeout} s')
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_subscription(sub)
    return received[0]


def check_map(test, cloud):
    """Check the latched ~/map of the fixture map at the shipped map_cloud_voxel (3.0 m)."""
    test.assertEqual(cloud.header.frame_id, 'map')
    test.assertAlmostEqual(
        cloud.width * cloud.height, EXPECTED_MAP_POINTS,
        delta=EXPECTED_MAP_POINTS * MAP_POINTS_TOLERANCE,
        msg='not the fixture map at map_cloud_voxel 3.0')
    test.assertEqual([f.name for f in cloud.fields], ['x', 'y', 'z'])
    test.assertEqual(len(cloud.data), cloud.row_step * cloud.height)


def local_map_publishers(node, topic):
    """Return the publishers on `topic` (as the graph reports them)."""
    return node.get_publishers_info_by_topic(topic)


def subscribe_local_map(node, topic):
    """
    Subscribe to `topic` with the QoS of ~/local_map (reliable, volatile, depth 1).

    Returns the list that collects the clouds. ~/local_map is built only while it has a subscriber.
    """
    received = []
    qos = QoSProfile(
        depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
    node.create_subscription(PointCloud2, topic, received.append, qos)
    return received


def wait_for_local_map(node, received, timeout=MAP_TIMEOUT_S):
    """Spin until `received` (see subscribe_local_map) has a cloud and return it."""
    end = time.monotonic() + timeout
    while not received:
        if time.monotonic() > end:
            raise AssertionError(f'no ~/local_map cloud within {timeout} s')
        rclpy.spin_once(node, timeout_sec=0.1)
    return received[-1]


def check_local_map(test, cloud):
    """Check a ~/local_map cloud of the fixture map: not empty, in the map frame, x y z."""
    test.assertEqual(cloud.header.frame_id, 'map')
    test.assertGreater(cloud.width * cloud.height, 0)
    test.assertEqual([f.name for f in cloud.fields], ['x', 'y', 'z'])
    test.assertEqual(len(cloud.data), cloud.row_step * cloud.height)


def r2_launch(use_composition, container_executable=None, local_map=True):
    """
    Include the installed R2 launch file.

    With the test config (reliable inputs), the fixture map, /clock and autostart.
    `container_executable`, if given, is passed on (the launch file's default otherwise).
    `local_map`: False switches localization_ros.publish_local_map off (on in the shipped config).
    """
    r2_helpers.require_env('GLIM_R1_BAG')
    r2_helpers.require_env('GLIM_R1_DATA')
    arguments = {
        'config_path': r2_helpers.make_config_dir(
            localization_ros_overrides=None if local_map else {'publish_local_map': False}),
        'map_path': r2_helpers.require_env('GLIM_R1_MAP'),
        'use_sim_time': 'true',
        'autostart': 'true',
        'use_composition': 'true' if use_composition else 'false',
    }
    if container_executable:
        arguments['container_executable'] = container_executable
    return include_launch('localization.launch.py', arguments)


def check_r2_launch(test, client, proc_output, during=None):
    """
    Check that autostart reaches active and publishes ~/map, and the bag gives ~/pose and TF.

    The TF composes to the pose.

    The bag is resumed only after the node has logged a matched publisher on each bag topic: the
    first pose comes from the bag's /initialpose at 0 s, and when it was lost the node localized
    only from the next one at 5 s (issue #20). `during`: see R2Client.play_and_wait.
    """
    client.wait_until(
        lambda: client.state() == r2_helpers.State.PRIMARY_STATE_ACTIVE,
        'the node did not become active (autostart)')
    # Published at configure, before this subscription
    check_map(test, wait_for_latched_map(client.node, f'{r2_helpers.NODE}/map'))

    client.wait_for_subscribers(['/imu', '/points', '/initialpose'])
    client.play_and_wait(
        r2_helpers.require_env('GLIM_R1_BAG'), r2_helpers.BAG_TOPICS, during=during,
        node_matched=r2_helpers.wait_for_node_matched(proc_output))
    num_frames = len(client.gt)
    print(f'{len(client.poses)} poses for {num_frames} frames', flush=True)
    test.assertGreaterEqual(
        len(client.poses), MIN_POSE_RATIO * num_frames,
        f'{len(client.poses)} poses for {num_frames} frames; {client.coverage_report()}')
    test.assertTrue(all(p.header.frame_id == 'map' for p in client.poses))
    pairs = client.tf_pairs()
    test.assertGreaterEqual(
        len(pairs), MIN_POSE_RATIO * num_frames,
        f'{len(pairs)} stamps with map->odom and odom->base_link')
    test.assertTrue(
        client.tf_composes_to_pose(pairs, client.poses[-1]),
        'TF does not compose to the last pose')
