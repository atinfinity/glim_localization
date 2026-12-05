# Copyright (c) 2026 atinfinity
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
Helpers of the integration tests that run a consumer of glim_localization next to the R2 node.

Not a test module itself. r2_helpers.py holds the parts every R2 test shares; this file holds what
only the consumer tests need (the report of test/tf_consumer_probe.cpp, and the arithmetic on the
transforms that the node and the probe publish on /tf).
"""
import bisect
import math
import statistics

from r2_helpers import matmul, quat_to_matrix, rot_angle_deg

NS = 1_000_000_000


def stamp_ns(stamp):
    return stamp.sec * NS + stamp.nanosec


def median(values):
    return statistics.median(values) if values else float('nan')


def frame_period(stamps):
    """Return the median distance of consecutive frame stamps."""
    return median([b - a for a, b in zip(stamps, stamps[1:])])


def parse_report(array):
    """Return the key-value pairs of the probe's status in a DiagnosticArray, as a dict."""
    status = next(s for s in array.status if s.name == 'tf_consumer_probe')
    return {kv.key: kv.value for kv in status.values}


def parse_lookups(text):
    """
    Parse the lookup samples of the probe: [(sim time, kind, lag)].

    kind is o (a result), f (failed) or x (discarded: a new odom->base arrived during the call).
    """
    rows = []
    for item in text.split(';'):
        if item:
            t, kind, lag = item.split(',')
            rows.append((float(t), kind, float(lag)))
    return rows


def parse_events(text):
    """Parse the passed messages of the probe's message filter: [(stamp, wait in s)]."""
    rows = []
    for item in text.split(';'):
        if item:
            stamp, _, wait = item.split(',')
            rows.append((float(stamp), float(wait)))
    return rows


def slerp(qa, qb, r):
    dot = sum(a * b for a, b in zip(qa, qb))
    if dot < 0.0:
        qb, dot = [-v for v in qb], -dot
    if dot > 0.9995:
        q = [a + r * (b - a) for a, b in zip(qa, qb)]
    else:
        theta = math.acos(dot)
        wa = math.sin((1.0 - r) * theta) / math.sin(theta)
        wb = math.sin(r * theta) / math.sin(theta)
        q = [wa * a + wb * b for a, b in zip(qa, qb)]
    n = math.sqrt(sum(v * v for v in q))
    return [v / n for v in q]


class TransformTrack:
    """The transforms of one (parent, child) pair on /tf, interpolated like a tf2 buffer does."""

    def __init__(self, transforms, parent, child):
        rows = sorted(
            (stamp_ns(t.header.stamp), t.transform) for t in transforms
            if t.header.frame_id == parent and t.child_frame_id == child)
        self.stamps = [r[0] for r in rows]
        self.values = [r[1] for r in rows]
        self.by_stamp = dict(rows)

    def __len__(self):
        return len(self.stamps)

    def at(self, ns):
        """Return (translation, quaternion) at `ns`; None outside the samples."""
        if not self.stamps or ns < self.stamps[0] or ns > self.stamps[-1]:
            return None
        k = bisect.bisect_left(self.stamps, ns)
        hi = self.values[k]
        lo = self.values[max(k - 1, 0)]
        span = self.stamps[k] - self.stamps[max(k - 1, 0)]
        r = 0.0 if span == 0 else (ns - self.stamps[max(k - 1, 0)]) / span

        def parts(v):
            return (
                [v.translation.x, v.translation.y, v.translation.z],
                [v.rotation.x, v.rotation.y, v.rotation.z, v.rotation.w])
        (ta, qa), (tb, qb) = parts(lo), parts(hi)
        return [a + r * (b - a) for a, b in zip(ta, tb)], slerp(qa, qb, r)


def compose(a, b):
    """Return a * b as (translation, rotation matrix); a and b are (translation, quaternion)."""
    ra, rb = quat_to_matrix(*a[1]), quat_to_matrix(*b[1])
    t = [sum(ra[i][k] * b[0][k] for k in range(3)) + a[0][i] for i in range(3)]
    return t, matmul(ra, rb)


def map_base_errors(transforms, poses, tolerance, after, before):
    """
    Compare map->odom * odom->base_link at each pose stamp in [after, before] with the pose.

    map->odom of a pose is the message stamped at the pose stamp + `tolerance`; odom->base_link is
    interpolated at the pose stamp from the samples of the probe. Returns (worst translation error
    [m], worst rotation matrix element error, number compared, stamps with no map->odom or no
    odom->base_link).
    """
    map_odom = TransformTrack(transforms, 'map', 'odom')
    odom_base = TransformTrack(transforms, 'odom', 'base_link')
    shift = int(round(tolerance * NS))
    worst_t, worst_r, compared, missing = 0.0, 0.0, 0, []
    for pose in poses:
        ns = stamp_ns(pose.header.stamp)
        if not after * NS <= ns <= before * NS:
            continue
        m = map_odom.by_stamp.get(ns + shift)
        o = odom_base.at(ns)
        if m is None or o is None:
            missing.append(ns / NS)
            continue
        composed_t, composed_r = compose(
            ([m.translation.x, m.translation.y, m.translation.z],
             [m.rotation.x, m.rotation.y, m.rotation.z, m.rotation.w]), o)
        p, q = pose.pose.pose.position, pose.pose.pose.orientation
        rp = quat_to_matrix(q.x, q.y, q.z, q.w)
        worst_t = max(worst_t, math.dist(composed_t, (p.x, p.y, p.z)))
        worst_r = max(
            worst_r, max(abs(composed_r[i][j] - rp[i][j]) for i in range(3) for j in range(3)))
        compared += 1
    return worst_t, worst_r, compared, missing


# ~/odometry_imu (publish_odometry_imu) against ~/pose. The bounds are 3 x the worst of 3 runs of
# the synthetic bag (docs/progress/2026-12-05-odometry-imu-topic.md); a failure is a finding, not a
# value to retune. The count rule and the stamp rules are fixed beforehand.
IMU_MIN_PER_FRAME = 3.0  # messages of ~/odometry_imu per message of ~/odometry


def _pose_parts(message):
    p, q = message.pose.pose.position, message.pose.pose.orientation
    return [p.x, p.y, p.z], [q.x, q.y, q.z, q.w]


def imu_rate_errors(poses, odometry_imu, after, before):
    """
    Return (worst translation [m], worst rotation [deg], compared) of ~/odometry_imu to ~/pose.

    ~/pose is interpolated (linear position, slerp) at each ~/odometry_imu stamp in [after,
    before] (seconds), as tf2 does between two samples.
    """
    stamps = [stamp_ns(m.header.stamp) for m in poses]
    worst_t = worst_r = 0.0
    compared = 0
    for message in odometry_imu:
        ns = stamp_ns(message.header.stamp)
        if not after * NS <= ns <= before * NS:
            continue
        k = bisect.bisect_left(stamps, ns)
        if k == 0 or k == len(stamps):
            continue
        (ta, qa), (tb, qb) = _pose_parts(poses[k - 1]), _pose_parts(poses[k])
        r = (ns - stamps[k - 1]) / (stamps[k] - stamps[k - 1])
        t = [a + r * (b - a) for a, b in zip(ta, tb)]
        q = slerp(qa, qb, r)
        mt, mq = _pose_parts(message)
        worst_t = max(worst_t, math.dist(t, mt))
        worst_r = max(worst_r, rot_angle_deg(q, mq))
        compared += 1
    return worst_t, worst_r, compared


def imu_rate_problems(
        poses, odometry, odometry_imu, transforms, after, before, max_m, max_deg,
        base='base_link'):
    """
    Return (problems, description) of the ~/odometry_imu and odom->base streams.

    Counted in [after, before] (seconds): at least IMU_MIN_PER_FRAME x the messages of ~/odometry;
    the stamps of ~/odometry_imu and of odom->base strictly increase (no duplicate) and are the
    same set (the LiDAR-rate odom->base is not sent next to it); the pose is within max_m and
    max_deg of the interpolated ~/pose.
    """
    problems = []
    imu_stamps = [stamp_ns(m.header.stamp) for m in odometry_imu]
    tf_stamps = [
        stamp_ns(t.header.stamp) for t in transforms
        if t.header.frame_id == 'odom' and t.child_frame_id == base]
    for name, stamps in (('~/odometry_imu', imu_stamps), (f'odom->{base}', tf_stamps)):
        bad = sum(1 for a, b in zip(stamps, stamps[1:]) if b <= a)
        if bad:
            problems.append(f'{name}: {bad} stamps not strictly increasing')
    window = {s for s in imu_stamps if after * NS <= s <= before * NS}
    tf_window = {s for s in tf_stamps if after * NS <= s <= before * NS}
    if window != tf_window:
        problems.append(
            f'odom->{base} stamps differ from ~/odometry_imu: {len(tf_window - window)} only on '
            f'/tf, {len(window - tf_window)} only on the topic')
    frames = sum(1 for m in odometry if after * NS <= stamp_ns(m.header.stamp) <= before * NS)
    if len(window) < IMU_MIN_PER_FRAME * frames:
        problems.append(
            f'{len(window)} ~/odometry_imu < {IMU_MIN_PER_FRAME} x {frames} ~/odometry')
    frame_ids = {(m.header.frame_id, m.child_frame_id) for m in odometry_imu}
    if frame_ids != {('map', base)}:
        problems.append(f'~/odometry_imu frames {sorted(frame_ids)}')
    worst_t, worst_r, compared = imu_rate_errors(poses, odometry_imu, after, before)
    if not compared:
        problems.append('no ~/odometry_imu message compared with ~/pose')
    if worst_t > max_m or worst_r > max_deg:
        problems.append(f'worst {worst_t:.5f} m {worst_r:.4f} deg > {max_m} m {max_deg} deg')
    return problems, (
        f'{len(window)} ~/odometry_imu and {len(tf_window)} odom->{base} against {frames} '
        f'~/odometry in {after:.2f}..{before:.2f}; {compared} compared with ~/pose, worst '
        f'{worst_t:.5f} m {worst_r:.4f} deg (bound {max_m} m {max_deg} deg)')


def imu_step_report(odometry, odometry_imu, after, before, neighbours=5):
    """
    Return a one-line description of the steps of ~/odometry_imu; nothing is asserted.

    The step of a sample is its translation from the previous sample; its neighbouring motion is
    the median step of the neighbours samples on each side. The largest step and the largest ratio
    (step over neighbouring motion) are given with their time after the newest ~/odometry stamp,
    which is where a correction by a new frame shows.
    """
    window = [m for m in odometry_imu if after * NS <= stamp_ns(m.header.stamp) <= before * NS]
    frame_ns = sorted(stamp_ns(m.header.stamp) for m in odometry)
    steps = []
    for a, b in zip(window, window[1:]):
        (ta, qa), (tb, qb) = _pose_parts(a), _pose_parts(b)
        steps.append((math.dist(ta, tb), rot_angle_deg(qa, qb), stamp_ns(b.header.stamp)))
    if len(steps) < 2 * neighbours + 1:
        return 'too few ~/odometry_imu messages for the step report'

    def median(values):
        values = sorted(values)
        return values[len(values) // 2]

    best = None
    for i in range(neighbours, len(steps) - neighbours):
        around = steps[i - neighbours:i] + steps[i + 1:i + 1 + neighbours]
        near = median([x[0] for x in around])
        ratio = steps[i][0] / near if near > 0 else float('inf')
        since = steps[i][2] - max((f for f in frame_ns if f <= steps[i][2]), default=0)
        if best is None or ratio > best[0]:
            best = (ratio, steps[i][0], near, steps[i][1], since / 1e6)
    biggest = max(steps)
    return (
        f'step between samples: median {median([x[0] for x in steps]) * 1000:.3f} mm, largest '
        f'{biggest[0] * 1000:.3f} mm ({biggest[1]:.4f} deg); largest step over its neighbours: '
        f'{best[1] * 1000:.3f} mm against {best[2] * 1000:.3f} mm (x{best[0]:.2f}, '
        f'{best[3]:.4f} deg, {best[4]:.0f} ms after the newest ~/odometry stamp)')
