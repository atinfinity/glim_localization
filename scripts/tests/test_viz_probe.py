import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "sim", "scripts"))
import viz_probe  # noqa: E402


def make_map(seed=0, n=20000):
    # Points on a 20 m x 20 m floor and a wall, so that a 5 m shift leaves most of the cloud off the map
    rng = np.random.default_rng(seed)
    floor = np.column_stack([rng.uniform(0, 20, n), rng.uniform(0, 20, n), np.zeros(n)])
    wall = np.column_stack([np.zeros(n), rng.uniform(0, 20, n), rng.uniform(0, 3, n)])
    return np.vstack([floor, wall]).astype(np.float32)


def test_lineup_share_of_the_map_itself_is_one():
    points = make_map()
    assert viz_probe.MapIndex(points).share(points) == 1.0


def test_lineup_share_of_a_cloud_shifted_by_5_m_is_small():
    points = make_map()
    shifted = points + np.array([0.0, 0.0, 5.0], dtype=np.float32)  # above the floor and the wall
    assert viz_probe.MapIndex(points).share(shifted) < 0.1


def make_street(seed=0):
    # A 40 m x 40 m ground plane with two walls (the second one short, so that a shift along x does not slide it along itself), like a map in which the ground dominates
    rng = np.random.default_rng(seed)
    n = 60000
    ground = np.column_stack([rng.uniform(0, 40, n), rng.uniform(0, 40, n), np.zeros(n)])
    wall_a = np.column_stack([np.full(3000, 20.25), rng.uniform(0, 40, 3000), rng.uniform(1.5, 3, 3000)])
    wall_b = np.column_stack([rng.uniform(0, 4, 3000), np.full(3000, 20.25), rng.uniform(1.5, 3, 3000)])
    return np.vstack([ground, wall_a, wall_b]).astype(np.float32)


def test_off_ground_share_is_1_unshifted_and_small_shifted_by_5_m_while_the_all_points_share_is_not():
    points = make_street()
    index = viz_probe.MapIndex(points)
    shifted = points + np.array(viz_probe.SHIFT, dtype=np.float32)
    # the weakness of the share over all points: the ground stays on the ground
    assert index.share(shifted) > 0.5
    assert index.share_off_ground(points)[0] == 1.0
    share, count = index.share_off_ground(shifted)
    assert count > 0 and share < 0.1


def test_off_ground_removes_the_ground_and_keeps_points_without_map():
    index = viz_probe.MapIndex(make_street())
    cloud = np.array([[5.0, 5.0, 0.2], [5.0, 5.0, 0.6], [100.0, 100.0, 0.0]], dtype=np.float32)
    assert index.off_ground(cloud).tolist() == [[5.0, 5.0, pytest.approx(0.6)], [100.0, 100.0, 0.0]]
    assert len(index.off_ground(np.zeros((0, 3), dtype=np.float32))) == 0


def test_lineup_share_needs_the_neighbouring_voxels():
    # A wall inside the voxels x in [0, 0.5); the same wall 0.3 m further is in the next voxels
    rng = np.random.default_rng(1)
    wall = np.column_stack([np.full(5000, 0.25), rng.uniform(0, 5, 5000), rng.uniform(0, 3, 5000)]).astype(np.float32)
    moved = wall + np.array([0.3, 0.0, 0.0], dtype=np.float32)
    assert viz_probe.MapIndex(wall).share(moved) == 1.0
    assert viz_probe.MapIndex(wall, neighbours=False).share(moved) == 0.0
    assert viz_probe.MapIndex(wall, neighbours=False).share(wall) == 1.0


def test_lineup_share_of_an_empty_cloud_is_zero():
    assert viz_probe.MapIndex(make_map()).share(np.zeros((0, 3), dtype=np.float32)) == 0.0


def test_lineup_keys_of_negative_coordinates_do_not_collide():
    points = np.array([[-0.1, -0.1, -0.1], [0.1, 0.1, 0.1]], dtype=np.float32)
    index = viz_probe.MapIndex(points, neighbours=False)
    assert index.share(points) == 1.0
    assert index.share(np.array([[-0.6, 0.1, 0.1]], dtype=np.float32)) == 0.0


def test_perturb_pose_moves_and_turns():
    pos, quat = viz_probe.perturb_pose([1.0, 2.0, 3.0], [0.0, 0.0, 0.0, 1.0])
    assert pos == pytest.approx([1.3, 2.0, 3.0])
    assert quat == pytest.approx([0.0, 0.0, math.sin(math.radians(2.5)), math.cos(math.radians(2.5))])
    # Turning a pose that already has a yaw adds the angle
    half = math.radians(30) / 2
    _, quat = viz_probe.perturb_pose([0, 0, 0], [0.0, 0.0, math.sin(half), math.cos(half)])
    assert 2 * math.atan2(quat[2], quat[3]) == pytest.approx(math.radians(35))


def test_ref_pose_interpolates_and_stops_at_the_ends():
    ref = np.array([[10.0, 0, 0, 0, 0, 0, 0, 1], [12.0, 2, 0, 0, 0, 0, 0.6, 0.8]])
    pos, quat = viz_probe.ref_pose(ref, 11.0)
    assert pos == pytest.approx([1.0, 0, 0])
    assert viz_probe.ref_pose(ref, 9.9) is None
    assert viz_probe.ref_pose(ref, 12.1) is None
    assert viz_probe.ref_pose(ref, 12.0)[0] == pytest.approx([2.0, 0, 0])


STATUS = """header:
  stamp:
    sec: {sec}
    nanosec: 500000000
  frame_id: map
state: {state}
reset_count: {count}
last_reset_reason: {reason}
num_tiles: 3
---
"""


def status_log(rows):
    # (sec, state, reset_count[, last_reset_reason]); the reason is 1 where the count is above 0
    return "".join(STATUS.format(sec=row[0], state=row[1], count=row[2], reason=row[3] if len(row) > 3 else min(row[2], 1))
                   for row in rows)


def records_of(rows):
    records, incomplete = viz_probe.parse_status_log(status_log(rows))
    assert incomplete == 0
    return records


def test_parse_status_log():
    records, incomplete = viz_probe.parse_status_log(status_log([(10, 1, 0), (11, 2, 1)]))
    assert records == [{"stamp": 10.5, "state": 1, "reset_count": 0, "reason": 0},
                       {"stamp": 11.5, "state": 2, "reset_count": 1, "reason": 1}]
    assert incomplete == 0
    assert viz_probe.parse_status_log("") == ([], 0)
    # a document that lacks a field (or is cut off) is counted, not silently dropped
    text = status_log([(10, 1, 0)]) + status_log([(11, 1, 0)]).replace("last_reset_reason: 0\n", "")
    assert viz_probe.parse_status_log(text)[1] == 1 and len(viz_probe.parse_status_log(text)[0]) == 1


def failed(checks):
    return [name for name, ok, _ in checks if not ok]


def test_check_status_without_a_message_needs_reset_count_and_reason_zero():
    records = records_of([(10, 0, 0), (11, 1, 0), (12, 1, 0)])
    assert failed(viz_probe.check_status(records, 0, 3)) == []
    # [1] alone and [0, 1] fail: the values must be exactly [0]
    assert failed(viz_probe.check_status(records_of([(10, 1, 1), (11, 1, 1)]), 0, 2)) == ["reset_count 0"]
    assert failed(viz_probe.check_status(records_of([(10, 1, 0), (11, 1, 1)]), 0, 2)) == ["reset_count 0"]
    # a count above 0 with the reason 0 fails on the count alone
    assert failed(viz_probe.check_status(records_of([(10, 1, 0), (11, 1, 1, 0)]), 0, 2)) == ["reset_count 0"]
    # a reset by an IMU gap that left the count at 0 cannot happen, but the reason alone also fails
    assert failed(viz_probe.check_status(records_of([(10, 1, 0, 2), (11, 1, 0, 0)]), 0, 2)) == ["reset_count 0"]


def test_check_status_needs_the_share_of_the_frames_and_no_incomplete_document():
    records = records_of([(10, 1, 0)] * 9)
    assert failed(viz_probe.check_status(records, 0, 10)) == []  # 9 >= 0.9 x 10
    assert failed(viz_probe.check_status(records, 0, 11)) == ["status messages"]  # 9 < 9.9
    assert failed(viz_probe.check_status(records, 0, 10, incomplete=1)) == ["status messages"]
    assert failed(viz_probe.check_status([], 0, 10)) == ["status messages"]


def test_check_status_with_a_message():
    rows = [(58, 1, 0), (59, 1, 0), (60, 1, 1), (61, 2, 1), (62, 1, 1)]
    assert failed(viz_probe.check_status(records_of(rows), 1, 5, sent_stamp=59.9)) == []
    # reset_count stays 0: the message was ignored
    result = failed(viz_probe.check_status(records_of([(58, 1, 0), (62, 1, 0)]), 1, 2, sent_stamp=59.9))
    assert "reset_count 1 at the end" in result and "reset from the message" in result
    # TRACKING only 7 s after the reset
    rows = [(58, 1, 0), (60, 2, 1), (67, 1, 1)]
    assert failed(viz_probe.check_status(records_of(rows), 1, 3, sent_stamp=59.0)) == ["TRACKING after the reset"]
    # the reset record itself being TRACKING does not count: a later one must be (here none)
    rows = [(58, 1, 0), (60, 1, 1)]
    assert failed(viz_probe.check_status(records_of(rows), 1, 2, sent_stamp=59.0)) == ["TRACKING after the reset"]
    # TRACKING later, but the last status is not
    rows = [(58, 1, 0), (60, 2, 1), (61, 1, 1), (62, 2, 1)]
    assert failed(viz_probe.check_status(records_of(rows), 1, 4, sent_stamp=59.0)) == ["TRACKING after the reset"]
    # LOST anywhere fails, an empty log fails
    rows = [(58, 1, 0), (60, 1, 1), (61, 3, 1), (62, 1, 1)]
    assert failed(viz_probe.check_status(records_of(rows), 1, 4, sent_stamp=59.0)) == ["no LOST"]
    assert "status messages" in failed(viz_probe.check_status([], 1, 4))


def test_check_status_ties_the_reset_to_the_message():
    rows = [(58, 1, 0), (59, 1, 0), (60, 1, 1), (61, 1, 1)]
    # the reset came from an IMU gap
    assert failed(viz_probe.check_status(records_of([r + ((2,) if r[2] else ()) for r in rows]), 1, 4,
                                         sent_stamp=59.9)) == ["reset from the message"]
    # the first reset is 2.5 s after the message (limit 2 s), 1.6 s is fine, and 0 s is the bound from below
    early = [(57, 1, 0)] + rows
    assert failed(viz_probe.check_status(records_of(early), 1, 5, sent_stamp=58.0)) == ["reset from the message"]
    assert failed(viz_probe.check_status(records_of(early), 1, 5, sent_stamp=58.9)) == []
    # the reset before the message was sent: reset_count 1 is seen before it
    assert failed(viz_probe.check_status(records_of(rows), 1, 4, sent_stamp=60.9)) == [
        "reset_count 1 at the end", "reset from the message"]
    # reset_count 1 before the message while later still 1: not "0 before the message"
    rows = [(58, 1, 0), (59, 1, 1), (60, 1, 1), (61, 1, 1)]
    assert "reset_count 1 at the end" in failed(viz_probe.check_status(records_of(rows), 1, 4, sent_stamp=60.5))
    # [0, 1, 2] and a count that never was 0 fail the same check
    rows = [(58, 1, 0), (59, 1, 0), (60, 1, 1), (61, 1, 2)]
    assert "reset_count 1 at the end" in failed(viz_probe.check_status(records_of(rows), 1, 4, sent_stamp=59.9))
    rows = [(60, 1, 1), (61, 1, 1), (62, 1, 1), (63, 1, 1)]
    assert "reset_count 1 at the end" in failed(viz_probe.check_status(records_of(rows), 1, 4, sent_stamp=59.9))
    # the counts [0, 1, 2] with the last one 1 (a second reset in between), and no status before the message
    rows = [(58, 1, 0), (59, 1, 0), (60, 1, 2), (61, 1, 1)]
    assert failed(viz_probe.check_status(records_of(rows), 1, 4, sent_stamp=59.9)) == ["reset_count 1 at the end"]
    rows = [(60, 1, 0), (61, 1, 1), (62, 1, 1), (63, 1, 1)]
    assert failed(viz_probe.check_status(records_of(rows), 1, 4, sent_stamp=59.9)) == ["reset_count 1 at the end"]


def test_screen_diff_fraction():
    a = np.zeros((10, 10), dtype=np.uint8)
    b = a.copy()
    b[:2, :] = 255  # 20 % of the pixels
    assert viz_probe.screen_diff_fraction(a, b) == pytest.approx(0.2)
    b = a + 10  # below the threshold
    assert viz_probe.screen_diff_fraction(a, b) == 0.0
    with pytest.raises(ValueError):
        viz_probe.screen_diff_fraction(a, np.zeros((5, 5), dtype=np.uint8))


def test_screen_check_needs_more_than_the_change_limit():
    assert viz_probe.screen_check(0.0201)[0] and not viz_probe.screen_check(0.02)[0]
    assert not viz_probe.screen_check(0.0)[0] and viz_probe.screen_check(0.5)[0]


def test_error_lines():
    log = "[INFO] [rviz2]: Stereo is NOT SUPPORTED\n[ERROR] [rviz2]: boom\nError: no display\nno errors here\n"
    assert viz_probe.error_lines(log) == ["[ERROR] [rviz2]: boom", "Error: no display"]
    assert viz_probe.error_lines("[FATAL] [rviz2]: x\n  fatal: y\n[INFO] fatality of nothing\n") == [
        "[FATAL] [rviz2]: x", "  fatal: y"]


def test_qos_lines_find_an_incompatible_qos_warning():
    line = ("[WARN] [1796029299.98] [rviz2]: New publisher discovered on topic '/glim_localization/aligned_points', "
            "offering incompatible QoS. No messages will be sent to it. Last incompatible policy: RELIABILITY_QOS_POLICY")
    assert viz_probe.qos_lines("[INFO] [rviz2]: fine\n" + line + "\n") == [line]
    assert viz_probe.qos_lines("[WARN] [rviz2]: INCOMPATIBLE qos on x\n") != []
    assert viz_probe.qos_lines("[WARN] [rviz2]: some other warning\n") == []


def good_probe():
    return {"map_messages": 1, "map_points": 50000, "aligned_count": 1150, "aligned_frames": ["map"],
            "pose_count": 1150, "odometry_count": 1150, "tf_map_odom": True, "lineup_frames": 1150,
            "lineup_median": 0.95, "lineup_shifted_median": 0.1, "pose_error_frames": 1100,
            "pose_error_max": 0.2, "errors": [],
            "rviz_subscribers": {"first": {"/a/map": ["rviz2"], "/a/pose": ["rviz2"]},
                                 "last": {"/a/map": ["rviz2"], "/a/pose": ["rviz2"]}}}


def test_evaluate_probe():
    assert failed(viz_probe.evaluate_probe(good_probe(), 1153)) == []
    for key, value, name in [("map_points", 10000, "~/map"), ("map_messages", 2, "~/map"),
                             ("aligned_count", 1037, "~/aligned_points"), ("aligned_frames", ["odom"], "~/aligned_points"),
                             ("pose_count", 0, "~/pose"), ("odometry_count", 0, "~/odometry"),
                             ("tf_map_odom", False, "TF map -> odom"), ("lineup_median", 0.79, "line-up"),
                             ("lineup_median", None, "line-up"), ("lineup_frames", 1034, "line-up frames"),
                             ("lineup_shifted_median", 0.5, "line-up, cloud shifted 5 m"),
                             ("pose_error_max", 0.5, "pose against the reference"),
                             ("pose_error_frames", 1037, "pose against the reference"),
                             ("errors", ["map: boom"], "probe has no error")]:
        probe = good_probe()
        probe[key] = value
        assert failed(viz_probe.evaluate_probe(probe, 1153)) == [name], (key, value)
    # An empty run fails every count
    empty = {"map_messages": 0, "map_points": 0, "aligned_count": 0, "aligned_frames": [], "pose_count": 0,
             "odometry_count": 0, "tf_map_odom": False, "lineup_frames": 0, "lineup_median": None,
             "lineup_shifted_median": None, "pose_error_frames": 0, "pose_error_max": None}
    # the "errors" and "rviz_subscribers" keys are missing too: the latter fails, the former counts as an error
    assert len(failed(viz_probe.evaluate_probe(empty, 1153))) == 11
    # RViz2 must subscribe to every topic, at the first aligned cloud and at the end
    for when in ("first", "last"):
        probe = good_probe()
        probe["rviz_subscribers"][when]["/a/pose"] = []
        assert failed(viz_probe.evaluate_probe(probe, 1153)) == ["RViz2 subscribes"], when
    probe = good_probe()
    probe["rviz_subscribers"] = {"first": {}, "last": {}}
    assert failed(viz_probe.evaluate_probe(probe, 1153)) == ["RViz2 subscribes"]
    # a probe.json without the key (the probe ran without --rviz-config) fails; so does a null or an empty one
    for value in (None, {}):
        probe = good_probe()
        probe["rviz_subscribers"] = value
        assert failed(viz_probe.evaluate_probe(probe, 1153)) == ["RViz2 subscribes"]
    probe = good_probe()
    del probe["rviz_subscribers"]
    assert failed(viz_probe.evaluate_probe(probe, 1153)) == ["RViz2 subscribes"]


def test_rviz_topics_are_taken_from_the_config_under_the_prefix():
    text = "  Topic:\n    Value: /glim_localization/map\n    Depth: 1\n  Topic:\n    Value: /glim_localization/pose\n" \
           "  Value: true\n    Value: /other/topic\n"
    assert viz_probe.rviz_topics(text, "/glim_ros") == ["/glim_ros/map", "/glim_ros/pose"]
    assert viz_probe.rviz_topics(text, "/glim_localization") == ["/glim_localization/map", "/glim_localization/pose"]
    assert viz_probe.rviz_endpoints(["viz_probe", "rviz2", "glim_ros", "rviz"]) == ["rviz", "rviz2"]


def test_rviz_topics_accept_quoted_values_and_find_none_in_a_config_without_them():
    text = "    Value: \"/glim_localization/map\"\n    Value: '/glim_localization/pose'\n    Value: /glim_localization/odometry  \n"
    assert viz_probe.rviz_topics(text, "/x") == ["/x/map", "/x/odometry", "/x/pose"]
    assert viz_probe.rviz_topics("Value: true\n", "/x") == []


BAG_INFO = {'first_imu_stamp': 508.592119, 'first_frame_stamp': 508.6658}
NODE_LOG = '[n] acc_scale=1.000000 (from the first IMU sample, stamp 508.592)\n'


def node_log(stamp):
    return f'[n] acc_scale=1.000000 (from the first IMU sample, stamp {stamp})\n'


def rec(stamp):
    return [{'stamp': stamp, 'state': 1, 'reset_count': 0, 'reason': 0}]


def test_check_start_passes_when_the_node_got_the_start_of_the_data():
    checks = viz_probe.check_start('r2', BAG_INFO, NODE_LOG, rec(508.666))
    assert [c[0] for c in checks] == ['first IMU at the node', 'first status at the first frame']
    assert all(c[1] for c in checks), checks


def test_check_start_fails_when_the_node_missed_the_first_second():
    # the failed r2 run: the player published before the subscriptions matched
    checks = viz_probe.check_start('r2', BAG_INFO, node_log('509.782'), rec(509.868))
    assert [c[1] for c in checks] == [False, False]


def test_check_start_limits_and_lower_bounds():
    # the IMU offset: limit 0.1 s, never negative (a stamp before the first one of the bag is a wrong bag)
    for stamp, ok in [(508.592, True), (508.690, True), (508.700, False), (508.742, False), (509.0, False),
                      (508.560, False)]:
        assert viz_probe.check_start('r2', BAG_INFO, node_log(stamp), rec(508.666))[0][1] is ok, stamp
    # the status offset against the first frame: the same limits
    for stamp, ok in [(508.6658, True), (508.76, True), (508.78, False), (508.9, False), (509.1, False), (509.2, False),
                      (508.60, False)]:
        assert viz_probe.check_start('r2', BAG_INFO, NODE_LOG, rec(stamp))[1][1] is ok, stamp


def test_check_start_needs_the_observable_values():
    assert not viz_probe.check_start('r2', BAG_INFO, 'no such line', rec(508.666))[0][1]
    assert not viz_probe.check_start('r2', BAG_INFO, NODE_LOG, [])[1][1]
    # GLIM's node (r1-live, r1-bag) logs no IMU stamp, and nothing else says what it got: only the status check
    for mode in ('r1-live', 'r1-bag'):
        checks = viz_probe.check_start(mode, BAG_INFO, '', rec(508.666))
        assert [c[0] for c in checks] == ['first status at the first frame'] and checks[0][1]


class FakeCloud:
    def __init__(self, rows):
        self.fields = [type('F', (), {'name': n, 'offset': 4 * i, 'datatype': 7})() for i, n in enumerate('xyz')]
        self.point_step = 16
        array = np.zeros((len(rows), 4), dtype='<f4')
        array[:, :3] = rows
        self.data = array.tobytes()


def test_cloud_xyz_drops_points_that_are_not_finite():
    rows = [[1, 2, 3], [np.nan, 0, 0], [0, np.inf, 0], [0, 0, -np.inf], [4, 5, 6]]
    xyz = viz_probe.cloud_xyz(FakeCloud(rows))
    assert xyz.tolist() == [[1, 2, 3], [4, 5, 6]]
    cloud = FakeCloud(rows)
    cloud.fields[2].datatype = 8  # FLOAT64
    with pytest.raises(ValueError):
        viz_probe.cloud_xyz(cloud)


def test_wait_graph_conditions():
    import wait_graph
    assert wait_graph.parse_condition('pub:/os_cloud_node/imu:rosbag2_player') == ('pub', '/os_cloud_node/imu', 'rosbag2_player')
    with pytest.raises(ValueError):
        wait_graph.parse_condition('pub:imu:player')
    graph = {('pub', '/imu'): ['/rosbag2_player'], ('sub', '/imu'): ['glim_localization']}
    conditions = [wait_graph.parse_condition(c) for c in
                  ('pub:/imu:rosbag2_player', 'sub:/imu:glim_localization', 'sub:/imu:rviz', 'sub:/clock:rviz')]
    missing = wait_graph.unmet(conditions, lambda kind, topic: graph.get((kind, topic), []))
    assert missing == ['sub:/imu:rviz', 'sub:/clock:rviz']
