#!/usr/bin/env python3
"""Checks of the RViz2 capture of scripts/bag_viz.sh (docs/sim_eval.md, "Real bag").

  viz_probe.py bag-info <bag dir> <config dir> <out json>
  viz_probe.py run --prefix /glim_localization --ref <TUM> --out <probe.json> [--send-initialpose]
                   [--rviz-config <file>]
  viz_probe.py verdict --mode M --out-dir <dir> --frames N

`run` subscribes to the topics RViz2 shows (<prefix>/map, aligned_points, pose, odometry and /tf), beside rviz2
in the capture container, and writes what it saw. With --send-initialpose it publishes the message of RViz's
2D Pose Estimate tool once (/initialpose, stamp 0, the reference pose at that time moved by 0.3 m and 5 deg)
when the data time (the stamp of the poses) is 60 s after the first pose. `verdict` applies the pass criteria
to probe.json, the ~/status log (ros2 topic echo), the screen recording and rviz2.log, prints one line per
criterion and exits 1 when one fails. The pure functions are tested by scripts/tests/test_viz_probe.py; rclpy
is imported only by `run`, numpy only where it is needed.
"""
import argparse
import json
import math
import os
import re
import subprocess
import sys
import time

VOXEL = 0.5          # [m] of the line-up check
SHIFT = (5.0, 0.0, 0.0)       # [m] of the negative control of the line-up check
GROUND_CELL = 1.0    # [m] edge of the (x, y) cells of the ground estimate
GROUND_HEIGHT = 0.5  # [m] above the lowest map point of a cell: a cloud point below it is ground
MIN_OFF_GROUND = 500  # off-ground points a frame needs to count in the line-up check
OFFSET = 1 << 20     # voxel index offset: keeps the encoded keys non-negative
MIN_MAP_POINTS = 10000
MIN_FRAME_SHARE = 0.9
MIN_LINEUP = 0.8
MAX_SHIFTED_LINEUP = 0.5
MAX_POSE_ERROR = 0.5     # [m]
POSE_SKIP = 3.0          # [s] after the first pose
RESET_TRACKING_WITHIN = 5.0   # [s] of data
RESET_AFTER_MESSAGE = 2.0     # [s] of data: the reset status has the stamp of the last frame, so a lag of 0 s is
#                               normal; 2 s (20 frames) leaves room for the delivery of the message and for processing
RESET_EXTERNAL, RESET_IMU_GAP = 1, 2   # LocalizationStatus.last_reset_reason
MIN_SCREEN_CHANGE = 0.02
MAX_START_OFFSET = 0.1   # [s] one LiDAR period: how much of the start of the data the node may miss
PIXEL_THRESHOLD = 16     # gray levels
INITIALPOSE_DX = 0.3
INITIALPOSE_YAW_DEG = 5.0
INITIALPOSE_AFTER = 60.0


# ---------------------------------------------------------------- pure functions

def read_tum(path):
    """The rows of a TUM file (stamp x y z qx qy qz qw) as an (N, 8) array."""
    import numpy as np
    rows = [line.split() for line in open(path) if line.strip() and not line.startswith('#')]
    return np.array([[float(v) for v in row[:8]] for row in rows])


def ref_pose(ref, stamp):
    """(position, quaternion xyzw) of the reference at a stamp: linear position, nearest quaternion.

    None outside the stamps of the reference."""
    import numpy as np
    if stamp < ref[0, 0] or stamp > ref[-1, 0]:
        return None
    i = int(np.searchsorted(ref[:, 0], stamp))
    i = min(max(i, 1), len(ref) - 1)
    t0, t1 = ref[i - 1, 0], ref[i, 0]
    a = 0.0 if t1 == t0 else (stamp - t0) / (t1 - t0)
    pos = (1 - a) * ref[i - 1, 1:4] + a * ref[i, 1:4]
    quat = ref[i - 1, 4:8] if a < 0.5 else ref[i, 4:8]
    return pos, quat


def perturb_pose(pos, quat, dx=INITIALPOSE_DX, yaw_deg=INITIALPOSE_YAW_DEG):
    """The pose moved by dx along the map x axis and turned by yaw_deg about the map z axis."""
    half = math.radians(yaw_deg) / 2.0
    zx, zy, zz, zw = 0.0, 0.0, math.sin(half), math.cos(half)
    x, y, z, w = (float(v) for v in quat)
    # Hamilton product of the yaw rotation and the pose rotation
    out = (zw * x + zx * w + zy * z - zz * y,
           zw * y - zx * z + zy * w + zz * x,
           zw * z + zx * y - zy * x + zz * w,
           zw * w - zx * x - zy * y - zz * z)
    return [float(pos[0]) + dx, float(pos[1]), float(pos[2])], list(out)


def point_keys(points, size):
    """The int64 key of the voxel (edge `size`) of every point."""
    import numpy as np
    idx = np.floor(np.asarray(points, dtype=np.float64) / size).astype(np.int64) + OFFSET
    return (idx[:, 0] << 42) | (idx[:, 1] << 21) | idx[:, 2]


def voxel_keys(points, size):
    """Sorted unique keys of the voxels that contain a point."""
    import numpy as np
    return np.unique(point_keys(points, size))


def with_neighbours(keys):
    """The keys with those of the 26 neighbouring voxels."""
    import numpy as np
    shifts = [(dx << 42) + (dy << 21) + dz
              for dx in (-1, 0, 1) for dy in (-1, 0, 1) for dz in (-1, 0, 1)]
    return np.unique(np.concatenate([keys + s for s in shifts]))


def cell_keys(points):
    """The int64 key of the (x, y) cell (edge GROUND_CELL) of every point."""
    import numpy as np
    idx = np.floor(np.asarray(points[:, :2], dtype=np.float64) / GROUND_CELL).astype(np.int64) + OFFSET
    return (idx[:, 0] << 21) | idx[:, 1]


class MapIndex:
    """The voxels of the map, for the line-up share of a cloud, and its lowest z per (x, y) cell (the ground)."""

    def __init__(self, points, size=VOXEL, neighbours=True):
        import numpy as np
        self.size = size
        keys = voxel_keys(points, size)
        self.keys = with_neighbours(keys) if neighbours else keys
        points = np.asarray(points)
        cells = cell_keys(points)
        order = np.argsort(cells, kind='stable')
        cells, z = cells[order], points[order, 2]
        self.cells, first = np.unique(cells, return_index=True)
        self.ground_z = np.minimum.reduceat(z, first)

    def share(self, points):
        """The share of the points whose voxel is a voxel of the map (or next to one)."""
        import numpy as np
        if len(points) == 0:
            return 0.0
        keys = point_keys(points, self.size)
        pos = np.searchsorted(self.keys, keys)
        pos[pos == len(self.keys)] = 0
        return float(np.mean(self.keys[pos] == keys))

    def off_ground(self, points):
        """The points that are not ground: z at least GROUND_HEIGHT above the lowest map point of their cell.

        A point in a cell without map points is kept."""
        import numpy as np
        if len(points) == 0:
            return points
        cells = cell_keys(points)
        pos = np.searchsorted(self.cells, cells)
        pos[pos == len(self.cells)] = 0
        known = self.cells[pos] == cells
        ground = known & (points[:, 2] < self.ground_z[pos] + GROUND_HEIGHT)
        return points[~ground]

    def share_off_ground(self, points):
        """(share, number of off-ground points): the share of the off-ground points that line up."""
        rest = self.off_ground(points)
        return self.share(rest), len(rest)


def cloud_xyz(msg):
    """The finite xyz of a PointCloud2 with float32 x, y and z, as an (N, 3) float32 array."""
    import numpy as np
    offsets = {}
    for field in msg.fields:
        if field.name in ('x', 'y', 'z'):
            if field.datatype != 7:  # FLOAT32
                raise ValueError(f'field {field.name} is not float32')
            offsets[field.name] = field.offset
    if len(offsets) != 3:
        raise ValueError('the cloud has no x, y, z')
    raw = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(-1, msg.point_step)
    cols = [np.ascontiguousarray(raw[:, offsets[n]:offsets[n] + 4]).view('<f4')[:, 0] for n in 'xyz']
    xyz = np.stack(cols, axis=1)
    return xyz[np.isfinite(xyz).all(axis=1)]


STATUS_KEYS = ('sec', 'nanosec', 'state', 'reset_count', 'last_reset_reason')


def parse_status_log(text):
    """The documents of `ros2 topic echo <prefix>/status` as (records, incomplete): dicts (stamp [s], state,
    reset_count, reason = last_reset_reason) and the number of documents that have some but not all of the fields
    (a cut-off last document is one)."""
    records = []
    incomplete = 0
    for doc in text.split('\n---'):
        fields = {}
        for key in STATUS_KEYS:
            match = re.search(rf'^\s*{key}: (-?\d+)\s*$', doc, re.MULTILINE)
            if match:
                fields[key] = int(match.group(1))
        if len(fields) == len(STATUS_KEYS):
            records.append({'stamp': fields['sec'] + fields['nanosec'] * 1e-9, 'state': fields['state'],
                            'reset_count': fields['reset_count'], 'reason': fields['last_reset_reason']})
        elif fields:
            incomplete += 1
    return records, incomplete


TRACKING, LOST = 1, 3


def first_imu_at_node(mode, node_log):
    """(stamp, source) of the first IMU sample the node got, or (None, why). Only R2 logs it ("acc_scale=... first
    IMU sample, stamp S"). GLIM's node (r1-live) logs no stamp, and a subscriber of another process would only say
    what that subscriber got; glim_rosbag reads the file itself."""
    if mode == 'r2':
        match = re.search(r'first IMU sample, stamp (\d+\.\d+)', node_log)
        return (float(match.group(1)), 'node.log') if match else (None, 'no "first IMU sample" line in node.log')
    return None, 'the node does not log the stamp'


def check_start(mode, bag_info, node_log, records):
    """The start of the data reaches the node. Returns a list of (name, ok, detail).

    "first IMU at the node" (R2 only, from its log): the first IMU stamp the node got minus the first IMU stamp of
    the bag is below MAX_START_OFFSET. The R1 modes have no such check: nothing observable says what GLIM's node got.
    "first status at the first frame": the first status stamp minus the stamp of the first LiDAR frame of the
    (filtered) bag is below MAX_START_OFFSET: a node that missed the start only answers later frames."""
    checks = []
    stamp, source = first_imu_at_node(mode, node_log)
    if stamp is None:
        if mode == 'r2':
            checks.append(('first IMU at the node', False, source))
    else:
        offset = stamp - bag_info['first_imu_stamp']
        checks.append(('first IMU at the node', 0.0 - 1e-3 <= offset < MAX_START_OFFSET,
                       f'{offset:.3f} s after the first IMU stamp of the bag ({source}; need < {MAX_START_OFFSET} s)'))
    if not records:
        checks.append(('first status at the first frame', False, 'no status message'))
    else:
        offset = records[0]['stamp'] - bag_info['first_frame_stamp']
        checks.append(('first status at the first frame', 0.0 - 1e-3 <= offset < MAX_START_OFFSET,
                       f'{offset:.3f} s after the first frame of the bag (need < {MAX_START_OFFSET} s)'))
    return checks


def check_status(records, expect_reset, frames, sent_stamp=None, incomplete=0, within=RESET_TRACKING_WITHIN,
                 after=RESET_AFTER_MESSAGE):
    """Check the status sequence of `frames` LiDAR frames. Returns a list of (name, ok, detail).

    At least MIN_FRAME_SHARE x frames complete status messages. No LOST. expect_reset 0: reset_count and
    last_reset_reason never leave 0. expect_reset 1 (a /initialpose message was published at data time
    sent_stamp): reset_count is 0 before the message and 1 at the end; the first status with reset_count 1 has
    last_reset_reason RESET_EXTERNAL and a stamp within `after` s of the message (not before it); a later status is
    TRACKING within `within` s of it, and so is the last one."""
    need = MIN_FRAME_SHARE * frames
    checks = [('status messages', len(records) >= need and incomplete == 0,
               f'{len(records)} complete messages, {incomplete} incomplete (need >= {need:.0f})')]
    if not records:
        return checks
    counts = sorted({r['reset_count'] for r in records})
    last = records[-1]
    lost = sum(1 for r in records if r['state'] == LOST)
    checks.append(('no LOST', lost == 0, f'{lost} of {len(records)} status messages are LOST'))
    if expect_reset == 0:
        reasons = sorted({r['reason'] for r in records})
        checks.append(('reset_count 0', counts == [0] and reasons == [0],
                       f'reset_count values {counts}, last_reset_reason values {reasons} in {len(records)} messages'))
        return checks
    before = [r for r in records if sent_stamp is not None and r['stamp'] < sent_stamp]
    checks.append(('reset_count 1 at the end', last['reset_count'] == 1 and counts == [0, 1] and bool(before)
                   and all(r['reset_count'] == 0 for r in before),
                   f'values {counts}, last {last["reset_count"]}, {len(before)} messages before the message'))
    first = next((r for r in records if r['reset_count'] >= 1), None)
    if first is None:
        checks.append(('reset from the message', False, 'reset_count never became 1'))
        checks.append(('TRACKING after the reset', False, 'reset_count never became 1'))
        return checks
    lag = None if sent_stamp is None else first['stamp'] - sent_stamp
    checks.append(('reset from the message', first['reason'] == RESET_EXTERNAL and lag is not None and 0 <= lag <= after,
                   f'first reset_count 1: last_reset_reason {first["reason"]} (need {RESET_EXTERNAL}), '
                   f'{"no message" if lag is None else f"{lag:.2f} s"} after the message (need 0 to {after} s)'))
    later = records[records.index(first) + 1:]
    tracking = next((r for r in later if r['state'] == TRACKING), None)
    delay = None if tracking is None else tracking['stamp'] - first['stamp']
    checks.append(('TRACKING after the reset', delay is not None and delay <= within and last['state'] == TRACKING,
                   f'first status with reset_count 1 at {first["stamp"]:.2f}; a later TRACKING after '
                   f'{"never" if delay is None else f"{delay:.2f} s"} (limit {within} s); last state {last["state"]}'))
    return checks


def screen_diff_fraction(a, b, threshold=PIXEL_THRESHOLD):
    """The share of pixels of two gray frames (equal shapes) that differ by more than `threshold`."""
    import numpy as np
    a = np.asarray(a, dtype=np.int16)
    b = np.asarray(b, dtype=np.int16)
    if a.shape != b.shape or a.size == 0:
        raise ValueError('the frames have different shapes or are empty')
    return float(np.mean(np.abs(a - b) > threshold))


def rviz_topics(text, prefix):
    """The /glim_localization/... topics of an RViz config, under `prefix` instead."""
    found = re.findall(r'^\s*Value:\s*["\']?(/glim_localization/[^\s"\']+)["\']?\s*$', text, re.MULTILINE)
    return sorted({prefix + topic[len('/glim_localization'):] for topic in found})


def rviz_endpoints(infos):
    """The names of the nodes of rviz2 among the endpoints (name strings) of a topic."""
    return sorted(name for name in infos if name.lstrip('/').startswith('rviz'))


def error_lines(text):
    """The lines of a log that report an error."""
    pattern = re.compile(r'\[(ERROR|FATAL)\]|^\s*(error|fatal)\b', re.IGNORECASE)
    return [line for line in text.splitlines() if pattern.search(line)]


def qos_lines(text):
    """The lines of a log that say a publisher and a subscription have incompatible QoS: no message flows."""
    return [line for line in text.splitlines() if 'incompatible qos' in line.lower()]


def screen_check(fraction):
    """(ok, detail) of the screen change between the first and the last frame of the recording."""
    return (fraction > MIN_SCREEN_CHANGE,
            f'{100 * fraction:.1f} % of the pixels differ between the first and the last frame '
            f'(need > {100 * MIN_SCREEN_CHANGE:.0f} %)')


def evaluate_probe(probe, frames):
    """The pass criteria on probe.json. Returns a list of (name, ok, detail)."""
    need = MIN_FRAME_SHARE * frames
    checks = [
        ('~/map', probe['map_messages'] == 1 and probe['map_points'] > MIN_MAP_POINTS,
         f'{probe["map_messages"]} message(s), {probe["map_points"]} points (need 1 and > {MIN_MAP_POINTS})'),
        ('~/aligned_points', probe['aligned_count'] >= need and probe['aligned_frames'] == ['map'],
         f'{probe["aligned_count"]} messages (need >= {need:.0f}), frames {probe["aligned_frames"]} (need map)'),
        ('~/pose', probe['pose_count'] >= need, f'{probe["pose_count"]} messages (need >= {need:.0f})'),
        ('~/odometry', probe['odometry_count'] >= need,
         f'{probe["odometry_count"]} messages (need >= {need:.0f})'),
        ('TF map -> odom', bool(probe['tf_map_odom']), f'seen: {probe["tf_map_odom"]}'),
    ]
    lineup, shifted = probe['lineup_median'], probe['lineup_shifted_median']
    counted = probe['lineup_frames']
    checks.append(('line-up frames', counted >= MIN_FRAME_SHARE * probe['aligned_count'] and counted > 0,
                   f'{counted} of {probe["aligned_count"]} frames have >= {MIN_OFF_GROUND} off-ground points '
                   f'(need >= {MIN_FRAME_SHARE} of them)'))
    checks.append(('line-up', lineup is not None and lineup >= MIN_LINEUP,
                   f'median share of the off-ground points {lineup} over {counted} frames (need >= {MIN_LINEUP}; '
                   f'all points: {probe.get("lineup_all_median")})'))
    checks.append(('line-up, cloud shifted 5 m', shifted is not None and shifted < MAX_SHIFTED_LINEUP,
                   f'median share of the off-ground points {shifted} with the cloud moved by {SHIFT} m (need < '
                   f'{MAX_SHIFTED_LINEUP}; negative control; all points: {probe.get("lineup_all_shifted_median")})'))
    subscribers = probe.get('rviz_subscribers')
    if not subscribers or not subscribers.get('last'):
        checks.append(('RViz2 subscribes', False, 'no topic of the RViz config was sampled (rviz_subscribers is '
                       'missing or empty: no --rviz-config, or its topics were not found)'))
    else:
        topics = sorted(subscribers['last'])
        missing = [f'{when}: {topic}' for when in ('first', 'last') for topic in topics
                   if not subscribers.get(when, {}).get(topic)]
        checks.append(('RViz2 subscribes', not missing,
                       f'{len(topics)} topic(s): {", ".join(topics)}; without an rviz subscriber: '
                       f'{", ".join(missing) or "none"}'))
    err = probe['pose_error_max']
    checks.append(('pose against the reference', err is not None and probe['pose_error_frames'] >= need
                   and err < MAX_POSE_ERROR,
                   f'max {err} m over {probe["pose_error_frames"]} poses after {POSE_SKIP} s '
                   f'(need < {MAX_POSE_ERROR} m and >= {need:.0f} poses)'))
    errors = probe.get('errors', ['no "errors" in probe.json'])
    checks.append(('probe has no error', not errors, f'{len(errors)} error(s)' + (f': {errors[0]}' if errors else '')))
    return checks


# ---------------------------------------------------------------- commands

def header_stamps(bag, topic):
    """The header stamps [ns] of a topic of a bag, in file order."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from restamp_bag import storage_of
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id=storage_of(bag)),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    stamps = []
    while reader.has_next():
        _, data, _ = reader.read_next()
        stamp = deserialize_message(data, types[topic]).header.stamp
        stamps.append(stamp.sec * 1000000000 + stamp.nanosec)
    return stamps


def cmd_bag_info(args):
    import yaml
    with open(os.path.join(args.bag, 'metadata.yaml')) as handle:
        info = yaml.safe_load(handle)['rosbag2_bagfile_information']
    with open(os.path.join(args.config, 'config_ros.json')) as handle:
        topics = json.load(handle)['glim_ros']
    points_topic, imu_topic = topics['points_topic'], topics['imu_topic']
    total = next(t['message_count'] for t in info['topics_with_message_count']
                 if t['topic_metadata']['name'] == points_topic)
    # frames older than the first IMU sample are left out of the restamped bag (restamp_bag.py --not-before-topic)
    first_imu = min(header_stamps(args.bag, imu_topic))
    cloud_stamps = header_stamps(args.bag, points_topic)
    before = sum(1 for s in cloud_stamps if s < first_imu)
    first_frame = min(s for s in cloud_stamps if s >= first_imu)
    out = {'points_topic': points_topic, 'imu_topic': imu_topic, 'frames_in_bag': total,
           'frames_before_imu': before, 'frames': total - before,
           'first_imu_stamp': first_imu * 1e-9, 'first_frame_stamp': first_frame * 1e-9,
           'duration_s': info['duration']['nanoseconds'] * 1e-9}
    with open(args.out, 'w') as handle:
        json.dump(out, handle)
    print(f'bag-info: {total} messages on {points_topic}, {before} older than the first on {imu_topic}, '
          f'{total - before} frames, {out["duration_s"]:.1f} s')


def cmd_run(args):
    import numpy as np
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from sensor_msgs.msg import PointCloud2
    from tf2_msgs.msg import TFMessage

    ref = read_tum(args.ref)

    class Probe(Node):

        def __init__(self):
            super().__init__('viz_probe')
            self.map_index = None
            self.map_messages = 0
            self.map_points = 0
            self.aligned_count = 0
            self.aligned_frames = set()
            self.lineup, self.shifted = [], []
            self.lineup_all, self.shifted_all = [], []
            self.rviz_subscribers = {}
            self.poses = []
            self.odometry_count = 0
            self.tf_map_odom = False
            self.sent_stamp = None
            self.last_aligned = None
            self.errors = []
            self.rviz_topics = []
            if args.rviz_config:
                with open(args.rviz_config) as handle:
                    self.rviz_topics = rviz_topics(handle.read(), args.prefix)
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 reliability=ReliabilityPolicy.RELIABLE)
            best_effort = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.create_subscription(PointCloud2, f'{args.prefix}/map', self.on_map, latched)
            self.create_subscription(PointCloud2, f'{args.prefix}/aligned_points', self.on_aligned,
                                     qos_profile_sensor_data)
            self.create_subscription(PoseWithCovarianceStamped, f'{args.prefix}/pose', self.on_pose, best_effort)
            self.create_subscription(Odometry, f'{args.prefix}/odometry', self.on_odometry, best_effort)
            self.create_subscription(TFMessage, '/tf', self.on_tf, 100)
            self.initialpose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)

        def on_map(self, msg):
            self.map_messages += 1
            if self.map_index is None:
                try:
                    xyz = cloud_xyz(msg)
                    self.map_points = len(xyz)
                    self.map_index = MapIndex(xyz)
                except Exception as exc:  # reported in probe.json
                    self.errors.append(f'map: {exc!r}')

        def on_aligned(self, msg):
            self.aligned_count += 1
            self.aligned_frames.add(msg.header.frame_id)
            self.last_aligned = time.monotonic()
            if 'first' not in self.rviz_subscribers:
                self.rviz_subscribers['first'] = self.sample_rviz()
            if self.map_index is None:
                return
            try:
                xyz = cloud_xyz(msg)
                moved = xyz + np.array(SHIFT, dtype=np.float32)
                self.lineup_all.append(self.map_index.share(xyz))
                self.shifted_all.append(self.map_index.share(moved))
                share, count = self.map_index.share_off_ground(xyz)
                if count >= MIN_OFF_GROUND:
                    self.lineup.append(share)
                    # the moved cloud is classified again: the ground is where the map's ground is
                    self.shifted.append(self.map_index.share_off_ground(moved)[0])
            except Exception as exc:
                self.errors.append(f'aligned_points: {exc!r}')

        def sample_rviz(self):
            """{topic: names of the rviz nodes subscribed to it} for the topics of the RViz config."""
            return {topic: rviz_endpoints(i.node_name for i in self.get_subscriptions_info_by_topic(topic))
                    for topic in self.rviz_topics}

        def on_pose(self, msg):
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            p = msg.pose.pose.position
            self.poses.append((stamp, p.x, p.y, p.z))
            if (args.send_initialpose and self.sent_stamp is None
                    and stamp >= self.poses[0][0] + INITIALPOSE_AFTER):
                self.send_initialpose(stamp)

        def on_odometry(self, msg):
            self.odometry_count += 1

        def on_tf(self, msg):
            for tf in msg.transforms:
                if tf.header.frame_id.lstrip('/') == 'map' and tf.child_frame_id.lstrip('/') == 'odom':
                    self.tf_map_odom = True

        def send_initialpose(self, stamp):
            at = ref_pose(ref, stamp)
            if at is None:
                self.errors.append(f'no reference pose at {stamp}')
                return
            pos, quat = perturb_pose(*at)
            msg = PoseWithCovarianceStamped()  # stamp 0, like RViz's tool without a clock
            msg.header.frame_id = 'map'
            msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z = pos
            o = msg.pose.pose.orientation
            o.x, o.y, o.z, o.w = quat
            msg.pose.covariance[0] = msg.pose.covariance[7] = 0.25
            msg.pose.covariance[35] = 0.06853891909122467
            self.initialpose_pub.publish(msg)
            self.sent_stamp = stamp
            self.get_logger().info(f'/initialpose published at data time {stamp:.3f}')

        def summary(self):
            errs = []
            if self.poses:
                t0 = self.poses[0][0]
                for stamp, x, y, z in self.poses:
                    if stamp < t0 + POSE_SKIP:
                        continue
                    at = ref_pose(ref, stamp)
                    if at is not None:
                        errs.append(float(np.linalg.norm(np.array([x, y, z]) - at[0])))
            return {
                'map_messages': self.map_messages, 'map_points': self.map_points,
                'aligned_count': self.aligned_count, 'aligned_frames': sorted(self.aligned_frames),
                'lineup_frames': len(self.lineup),
                'lineup_median': float(np.median(self.lineup)) if self.lineup else None,
                'lineup_shifted_median': float(np.median(self.shifted)) if self.shifted else None,
                'lineup_all_median': float(np.median(self.lineup_all)) if self.lineup_all else None,
                'lineup_all_shifted_median': float(np.median(self.shifted_all)) if self.shifted_all else None,
                'pose_count': len(self.poses), 'odometry_count': self.odometry_count,
                'tf_map_odom': self.tf_map_odom,
                'first_pose_stamp': self.poses[0][0] if self.poses else None,
                'last_pose_stamp': self.poses[-1][0] if self.poses else None,
                'pose_error_frames': len(errs), 'pose_error_max': max(errs) if errs else None,
                'pose_error_median': float(np.median(errs)) if errs else None,
                'initialpose_sent_stamp': self.sent_stamp, 'errors': self.errors[:10],
                **({'rviz_subscribers': {'first': self.rviz_subscribers.get('first', {}),
                                         'last': self.sample_rviz()}} if self.rviz_topics else {}),
            }

    rclpy.init()
    probe = Probe()
    start = time.monotonic()
    try:
        while rclpy.ok():
            rclpy.spin_once(probe, timeout_sec=0.5)
            now = time.monotonic()
            if probe.last_aligned is not None and now - probe.last_aligned > args.idle:
                break
            if now - start > args.timeout:
                print('viz_probe: timeout', file=sys.stderr)
                break
    finally:
        result = probe.summary()
        with open(args.out, 'w') as handle:
            json.dump(result, handle, indent=1)
        probe.destroy_node()
        rclpy.shutdown()
    print(f'viz_probe: {result["aligned_count"]} aligned_points, {result["pose_count"]} poses, '
          f'line-up median {result["lineup_median"]}, wrote {args.out}')


def frame_gray(video, crop, seconds_from_end=None):
    """A frame of the recording as a gray (H, W) array: the first one, or the one that far from the end."""
    import numpy as np
    w, h = (int(v) for v in crop.split(':')[:2])
    cmd = ['ffmpeg', '-loglevel', 'error']
    if seconds_from_end is not None:
        cmd += ['-sseof', str(-seconds_from_end)]
    cmd += ['-i', video, '-vf', f'crop={crop}', '-frames:v', '1', '-f', 'rawvideo', '-pix_fmt', 'gray', '-']
    data = subprocess.run(cmd, check=True, capture_output=True).stdout
    return np.frombuffer(data, dtype=np.uint8).reshape(h, w)


def cmd_verdict(args):
    out = args.out_dir
    with open(os.path.join(out, 'probe.json')) as handle:
        probe = json.load(handle)
    checks = evaluate_probe(probe, args.frames)
    status_path = os.path.join(out, 'viz', 'logs', 'status.log')
    with open(status_path) as handle:
        records, incomplete = parse_status_log(handle.read())
    expect = 1 if args.mode in ('r2', 'r1-live') else 0
    if expect == 1 and probe['initialpose_sent_stamp'] is None:
        checks.append(('/initialpose published', False, 'the probe did not publish the message'))
    checks += check_status(records, expect, args.frames, probe['initialpose_sent_stamp'], incomplete)
    with open(os.path.join(out, 'bag_info.json')) as handle:
        bag_info = json.load(handle)
    with open(os.path.join(out, 'viz', 'logs', 'node.log')) as handle:
        node_log = handle.read()
    checks += check_start(args.mode, bag_info, node_log, records)
    video = os.path.join(out, 'viz', 'raw.mp4')
    fraction = screen_diff_fraction(frame_gray(video, args.crop), frame_gray(video, args.crop, 0.5))
    checks.append(('screen changed', *screen_check(fraction)))
    with open(os.path.join(out, 'viz', 'logs', 'rviz2.log')) as handle:
        rviz_log = handle.read()
    bad = error_lines(rviz_log)
    checks.append(('rviz2.log has no error line', not bad, f'{len(bad)} error line(s)' + (f': {bad[0]}' if bad else '')))
    play_path = os.path.join(out, 'viz', 'logs', 'play.log')
    play_log = open(play_path).read() if os.path.exists(play_path) else ''
    qos = qos_lines(rviz_log) + qos_lines(play_log)
    checks.append(('no incompatible QoS (rviz2.log, play.log)', not qos,
                   f'{len(qos)} line(s)' + (f': {qos[0]}' if qos else '')))
    ok = all(c[1] for c in checks)
    for name, passed, detail in checks:
        print(f'{"PASS" if passed else "FAIL"}: {name}: {detail}')
    with open(os.path.join(out, 'result.json'), 'w') as handle:
        json.dump({'mode': args.mode, 'pass': ok, 'frames': args.frames, 'probe': probe,
                   'status_messages': len(records), 'screen_change': fraction,
                   'checks': [{'name': n, 'pass': p, 'detail': d} for n, p, d in checks]}, handle, indent=1)
    print(f'{"PASS" if ok else "FAIL"}: {args.mode}')
    return 0 if ok else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest='command', required=True)
    p = sub.add_parser('bag-info')
    p.add_argument('bag')
    p.add_argument('config')
    p.add_argument('out')
    p.set_defaults(func=cmd_bag_info)
    p = sub.add_parser('run')
    p.add_argument('--prefix', required=True)
    p.add_argument('--ref', required=True)
    p.add_argument('--out', required=True)
    p.add_argument('--send-initialpose', action='store_true')
    p.add_argument('--rviz-config', default=None,
                   help='RViz config: check that rviz2 subscribes to its /glim_localization topics (under --prefix)')
    p.add_argument('--idle', type=float, default=20.0, help='stop this many wall seconds after the last aligned cloud')
    p.add_argument('--timeout', type=float, default=3600.0, help='stop after this many wall seconds')
    p.set_defaults(func=cmd_run)
    p = sub.add_parser('verdict')
    p.add_argument('--mode', required=True, choices=['r2', 'r1-bag', 'r1-live'])
    p.add_argument('--out-dir', required=True)
    p.add_argument('--frames', type=int, required=True)
    p.add_argument('--crop', default='960:720:0:0')
    p.set_defaults(func=cmd_verdict)
    args = parser.parse_args()
    return args.func(args) or 0


if __name__ == '__main__':
    sys.exit(main())
