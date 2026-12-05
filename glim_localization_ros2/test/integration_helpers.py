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

from r2_helpers import matmul, quat_to_matrix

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


def _slerp(qa, qb, r):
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
        return [a + r * (b - a) for a, b in zip(ta, tb)], _slerp(qa, qb, r)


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
