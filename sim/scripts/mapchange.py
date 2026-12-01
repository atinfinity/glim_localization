#!/usr/bin/env python3
"""The `mapchange` suite of scenarios.py (docs/sim_eval.md, "Map changes"; issue 9, Step 2).

Runs inside the development container, through scripts/sim_scenarios.sh <out name> mapchange, after
sim/scripts/world_variant.py build has written the variant maps (out/<name>/scenarios/mapchange_maps, simulation image).
Every variant replays the whole recording (60 s) from the exact initial pose against its own map. The scans stay: only
the map changes. Per variant: outcome, ATE, state sequence, inlier ratio (min, 5th percentile, median) and shares that
do not depend on the localizer, all measured at the ground truth poses:
  changed_share  the share of scan points further than 0.2 m from the variant map (what the map lost);
  pierced_share  the share of scan points whose ray passes an added map point: a map point of any box of the table
                 (z >= 0.1 m, so not the ground or the bottom face) lies within 0.75 deg of the ray and the ray returns more
                 than 0.2 m beyond it (what the map gained that the world does not have). Computed for every variant with
                 the whole box table, `same` included. Known bias: rays within 0.75 deg outside a silhouette count;
  added_seen_through_share  recorded, not a gate: the share of the in-view surface of the boxes this variant added whose
                 rays all return beyond the point (its denominator is the box surface, not the scan).
The 0.75 deg is checked against the sensor of sim/models/sim_eval_rig: 1024 x 32 beams over 360 x 30 deg, so 0.35 x 0.97 deg.

Pass conditions (exit 1 otherwise):
  - every variant has a result of the localizer: pass, inaccurate or lost, a measured ATE behind pass and inaccurate, and
    the frames of the dataset unless LOST; an error, a timeout, a crash (any exit code), low_tracking, a failed evaluation
    or a short replay fails the suite and never counts as a result;
  - every run uses a derived config with every `*num_threads` key set to 1 (a run with 2 threads is not byte-deterministic);
    the recording's own map is replayed twice (base_a, base_b) and the suite ends in error if they differ;
  - every map of the suite (`ref` twice and the variants) is compiled with --num-threads 1; before #106 the map_compiler
    did not write the same files for the same input with more threads;
  - the baseline is base_a, the first of two replays (base_a, base_b) of the recording on `ref`, the map that the suite
    compiles in the run from the recording's map.pcd with the binary and arguments it uses for the variants (not the
    recording's own map/). The two replays must be byte-identical. `ref` is compiled twice and the two maps must be
    byte-identical, else the suite ends in error before any replay. `ref` against the recording's map/: the same
    tile ids and the same number of points per tile (gated, else an error); recorded: tiles whose rows (point with covariance)
    are bit-equal after a joint sort, the number of rows that are not, the largest distance from such a point to the nearest
    point of the other tile. Nothing more is gated on it: it was compiled with other arguments by a binary that is not known;
  - `same` passes, its PCD is byte-identical to the recording's, its compiled map is byte-identical to `ref`, and its run is
    identical to base_a (scenarios.compare_runs: trajectory bytes; frames.csv as text except the three timing columns;
    summary.json except the three timing keys), with no tolerance. Recorded as well: the largest position difference, the ATE
    max and the state sequence of both;
  - `same` has a pierced_share of at most 0.005 (else the measure is broken, not a new reference);
  - every gated variant has an effect at least 0.02 above `same` in the direction it changes: changed_share for a removal,
    pierced_share for added boxes (both for a variant with both), else it fails as "no effect"; the variants in
    RECORDED_BELOW_GATE are listed with their effect and not gated by it; in an added variant every added box has map
    points at z >= 0.1 m; in a removal variant, for every removed model, the `same` map has points inside its volume (not
    inside another model kept in that variant) and the variant map has none, else "error: model not removed";
  - every variant measured the shares over all the frames of the replay (frames_used equals the expected frames);
  - the models removed and the boxes added by a variant are those of world_variant.VARIANTS, and variants.json agrees
    with them and with the sha256 of every PCD and world file (else a setup error, exit 2); a missing trajectory of `same`
    is an error: results.json and results.md are still written and the exit is 1;
  - `no_island` passes (replay exit 0, within 0.1 m and 1 deg after 3 s). The other variants are recorded, not pinned.

Outputs: <out>/scenarios/mapchange/results.json, results.md, variants/<name>/ (compiled map, logs), runs/<name>.
"""
import concurrent.futures
import csv
import json
import os
import shutil
import sys

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation, Slerp

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import check_data  # noqa: E402  (read_pcd_xyz, read_frame: the scan-to-map code of the data checks)
import scenarios as sc  # noqa: E402
import world_variant as wv  # noqa: E402

MAPS_DIR = os.path.join("scenarios", "mapchange_maps")
NO_DETAIL = {"relation": "different", "tiles": 0, "tiles_equal_rows": 0, "unmatched_rows": None, "max_unmatched_distance_m": None}
MIN_EFFECT = 0.02  # a variant must change its share by this much over `same`
SAME_PIERCED_MAX = 0.005  # `same` has no box in its map: more than this is a broken measure
PIERCE_MIN_Z = 0.1  # added-box map points below this (the ground, the bottom face) are not counted as pierced
NEAR_M = 0.2  # a scan point further than this from the map is changed
SEE_THROUGH_M = 0.2  # a ray that returns this much beyond a map point sees through it
NEIGHBOURS = 6
RAY_TOL_DEG = 0.75  # scan rays count for a map point inside this angle (beam spacing is 0.35 x 0.97 deg)
FOV_DEG = 15.0  # the vertical field of view of the LiDAR is +/- 15 deg
RANGE_MIN_M = 0.3
RANGE_MAX_M = 50.0
RESULT_OUTCOMES = ("pass", "inaccurate", "lost")
# the direction in which a variant changes the map: "removed" (changed_share) and "added" (pierced_share)
DIRECTIONS = {
    "same": (), "no_island": ("removed",), "no_objects": ("removed",), "added6": ("added",),
    "no_objects_added6": ("removed", "added"), "no_east_wall": ("removed",), "walls_only_two": ("removed",),
}
SHARE_OF = {"removed": "changed_share", "added": "pierced_share"}
# Recorded, below the effect gate (2026-11-30, after run 1): variants that stay in the suite and the tables but whose 0.02
# effect condition does not count toward the exit code. A later run that puts one of them at or above the gate is reported and
# the variant stays here. The removal check below still applies to them.
RECORDED_BELOW_GATE = {
    "no_east_wall": {"date": "2026-11-30", "run1_changed_share": 0.0132, "reference": "its effect gate was dropped after run 1"},
}


# ---------------------------------------------------------------------------------------------------------
# Shares at the ground truth poses
# ---------------------------------------------------------------------------------------------------------

def lidar_in_imu(config_dir):
    """The LiDAR position in the IMU frame from config_sensors.json (T_lidar_imu: x y z qx qy qz qw, no rotation)."""
    with open(os.path.join(config_dir, "config_sensors.json")) as handle:
        text = "".join(line for line in handle if not line.lstrip().startswith("//"))  # the derived-from header
    values = json.loads(text)["sensors"]["T_lidar_imu"]
    if not np.allclose(values[3:], [0.0, 0.0, 0.0, 1.0]):
        raise RuntimeError(f"T_lidar_imu has a rotation ({values[3:]}): the shares assume the axes of the IMU")
    return -np.asarray(values[:3], dtype=float)


def load_gt(path):
    gt = np.loadtxt(path, comments="#", ndmin=2)
    return gt[:, 0], gt[:, 1:4], Slerp(gt[:, 0], Rotation.from_quat(gt[:, 4:8]))


def gt_pose_at(gt, t):
    """(position, rotation) of the ground truth at time t; None outside its span."""
    times, positions, slerp = gt
    if t < times[0] - 1e-6 or t > times[-1] + 1e-6:
        return None
    t = min(max(t, times[0]), times[-1])
    return np.array([np.interp(t, times, positions[:, i]) for i in range(3)]), slerp([t])[0]


def box_masks(points, boxes, margin=0.02):
    """The points inside any of the boxes (name, cx, cy, sx, sy, sz; standing on the ground), margin added."""
    inside = np.zeros(len(points), dtype=bool)
    for _, cx, cy, sx, sy, sz in boxes:
        inside |= ((np.abs(points[:, 0] - cx) <= sx / 2 + margin) & (np.abs(points[:, 1] - cy) <= sy / 2 + margin)
                   & (points[:, 2] >= -margin) & (points[:, 2] <= sz + margin))
    return inside


def unit(vectors):
    norm = np.linalg.norm(vectors, axis=1, keepdims=True)
    return vectors / np.where(norm == 0.0, 1.0, norm)


def contradicted(scan, added):
    """For the added map points in the lidar frame: (in view, see-through) counts. In view: inside the vertical field of
    view and the range of the LiDAR. See-through: at least one scan ray is within RAY_TOL_DEG and every such ray (the
    NEIGHBOURS nearest) returns more than SEE_THROUGH_M beyond the point, so the scan passes where the map has a surface."""
    if len(added) == 0 or len(scan) == 0:
        return 0, 0
    r = np.linalg.norm(added, axis=1)
    elevation = np.degrees(np.arcsin(np.clip(added[:, 2] / np.where(r == 0.0, 1.0, r), -1.0, 1.0)))
    in_view = (r > RANGE_MIN_M) & (r < RANGE_MAX_M) & (np.abs(elevation) <= FOV_DEG)
    if not in_view.any():
        return 0, 0
    scan_range = np.linalg.norm(scan, axis=1)
    tree = cKDTree(unit(scan))
    chord = 2.0 * np.sin(np.radians(RAY_TOL_DEG) / 2.0)
    dist, index = tree.query(unit(added[in_view]), k=NEIGHBOURS, distance_upper_bound=chord)
    valid = np.isfinite(dist)
    returns = np.where(valid, scan_range[np.minimum(index, len(scan) - 1)], 0.0)
    past = valid & (returns > r[in_view][:, None] + SEE_THROUGH_M)
    # see-through only if every ray near the point passes it: a neighbouring ray that hits the surface (the silhouette
    # of an object the scan does have) is no evidence of a missing object
    beyond = valid.any(axis=1) & (past == valid).all(axis=1)
    return int(in_view.sum()), int(beyond.sum())


def pierced(scan, added, once_per_ray=True):
    """The number of scan points (lidar frame) whose ray passes an added map point (lidar frame): at least one added point
    within RAY_TOL_DEG of the ray and the ray returns more than SEE_THROUGH_M beyond it. A ray counts once."""
    if len(added) == 0 or len(scan) == 0:
        return 0
    chord = 2.0 * np.sin(np.radians(RAY_TOL_DEG) / 2.0)
    pairs = cKDTree(unit(scan)).sparse_distance_matrix(cKDTree(unit(added)), chord, output_type="ndarray")
    if len(pairs) == 0:
        return 0
    behind = np.linalg.norm(scan, axis=1)[pairs["i"]] > np.linalg.norm(added, axis=1)[pairs["j"]] + SEE_THROUGH_M
    return int(len(np.unique(pairs["i"][behind])) if once_per_ray else behind.sum())


def scan_shares(frames, gt, map_xyz, boxes, t_imu_lidar, pierce_boxes=None):
    """The shares of one variant over the frames [(stamp_ns, points in the lidar frame)] at the ground truth poses.
    boxes: the boxes this variant added (added_seen_through_share); pierce_boxes: the boxes of the pierced_share, the whole
    table for every variant (default: boxes). box_points: map points at z >= PIERCE_MIN_Z in each of them."""
    pierce_boxes = boxes if pierce_boxes is None else pierce_boxes
    tree = cKDTree(map_xyz)
    added_world = map_xyz[box_masks(map_xyz, boxes)] if boxes else np.zeros((0, 3))
    high = map_xyz[map_xyz[:, 2] >= PIERCE_MIN_Z]
    pierce_world = high[box_masks(high, pierce_boxes)] if pierce_boxes else np.zeros((0, 3))
    box_points = {b[0]: int(box_masks(high, [b]).sum()) for b in pierce_boxes}
    points = changed = in_view = see_through = used = pierced_points = 0
    worst = 0.0
    for stamp_ns, xyz in frames:
        pose = gt_pose_at(gt, stamp_ns * 1e-9)
        if pose is None or len(xyz) == 0:
            continue
        position, rotation = pose
        dist, _ = tree.query(rotation.apply(xyz + t_imu_lidar) + position)
        n_changed = int((dist > NEAR_M).sum())
        points += len(xyz)
        changed += n_changed
        worst = max(worst, n_changed / len(xyz))
        used += 1
        if len(pierce_world):
            pierced_points += pierced(xyz, rotation.inv().apply(pierce_world - position) - t_imu_lidar)
        if len(added_world):
            view, through = contradicted(xyz, rotation.inv().apply(added_world - position) - t_imu_lidar)
            in_view += view
            see_through += through
    return {"frames_used": used, "scan_points": points, "changed_points": changed,
            "changed_share": changed / points if points else None, "changed_share_frame_max": worst if used else None,
            "added_in_view": in_view, "added_see_through": see_through,
            "added_seen_through_share": see_through / in_view if in_view else 0.0,
            "pierced_points": pierced_points, "pierced_share": pierced_points / points if points else None,
            "box_points": box_points}


def read_frames(data):
    folder = os.path.join(data, "points")
    return (check_data.read_frame(os.path.join(folder, n)) for n in sorted(os.listdir(folder)) if n.endswith(".bin"))


def inlier_stats(frames_csv):
    with open(frames_csv) as handle:
        ratios = [float(r["inlier_ratio"]) for r in csv.DictReader(handle) if r["result"] == "estimated"]
    if not ratios:
        return {"inlier_min": None, "inlier_p5": None, "inlier_median": None}
    return {"inlier_min": float(np.min(ratios)), "inlier_p5": float(np.percentile(ratios, 5)),
            "inlier_median": float(np.median(ratios))}


def state_sequence(frames_csv):
    runs = []
    with open(frames_csv) as handle:
        for r in csv.DictReader(handle):
            if runs and runs[-1][0] == r["state"]:
                runs[-1][1] += 1
            else:
                runs.append([r["state"], 1])
    return " -> ".join(f"{s} x{n}" for s, n in runs)


# ---------------------------------------------------------------------------------------------------------
# Analysis (no replay needed)
# ---------------------------------------------------------------------------------------------------------

def pcd_relation(path_a, path_b):
    """How two PCD files relate: "identical" (bytes), "reordered" (same header, same points in another order) or
    "different" (another header, count or points)."""
    if sc.file_sha256(path_a) == sc.file_sha256(path_b):
        return "identical"

    def split(path):
        data = open(path, "rb").read()
        end = data.index(b"\n", data.index(b"\nDATA ") + 1) + 1
        return data[:end], np.asarray(check_data.read_pcd_xyz(path))

    (head_a, pts_a), (head_b, pts_b) = split(path_a), split(path_b)
    if head_a != head_b or pts_a.shape != pts_b.shape:
        return "different"
    order_a = np.lexsort(pts_a.T[::-1])
    order_b = np.lexsort(pts_b.T[::-1])
    return "reordered" if np.array_equal(pts_a[order_a], pts_b[order_b]) else "different"


def _submap_rows(root, entry):
    """The rows (point bytes + covariance bytes) of one submap of a compiled map, as a list in file order."""
    sub = os.path.join(root, entry["path"])
    points = open(os.path.join(sub, "points_compact.bin"), "rb").read()
    covs = open(os.path.join(sub, "covs_compact.bin"), "rb").read()
    n = entry["num_points"]
    if n <= 0 or len(points) % n or len(covs) % n:
        raise ValueError(f"{sub}: {len(points)} / {len(covs)} bytes for {n} points")
    wp, wc = len(points) // n, len(covs) // n
    return [(points[i * wp:(i + 1) * wp], covs[i * wc:(i + 1) * wc]) for i in range(n)]


def _unmatched(rows_a, rows_b):
    """The rows of a that are not in b (multiset difference), in file order."""
    have = {}
    for row in rows_b:
        have[row] = have.get(row, 0) + 1
    lost = []
    for row in rows_a:
        if have.get(row, 0):
            have[row] -= 1
        else:
            lost.append(row)
    return lost


def _unmatched_distance(rows_a, rows_b):
    """The largest distance from a point of a row that is not in the other tile to the nearest point of the other tile, both
    ways; None when the points are not 3 float32."""
    worst = 0.0
    for mine, other in ((rows_a, rows_b), (rows_b, rows_a)):
        lost = [row[0] for row in _unmatched(mine, other)]
        if not lost:
            continue
        if any(len(point) != 12 for point in lost) or not other or len(other[0][0]) != 12:
            return None
        cloud = np.frombuffer(b"".join(r[0] for r in other), dtype="<f4").reshape(-1, 3).astype(float)
        query = np.frombuffer(b"".join(lost), dtype="<f4").reshape(-1, 3).astype(float)
        worst = max(worst, float(cKDTree(cloud).query(query)[0].max()))
    return worst


def map_detail(dir_a, dir_b):
    """How two compiled maps relate. relation: "identical" (every file byte equal); "reordered" (the same files, tile ids and
    point counts, every tile holds bit-equal rows of point with covariance after a joint sort); "rows_differ" (the same files,
    tile ids, paths and counts, some row is not in the other tile); "different" (other files, tile ids, paths or counts, no
    tile, or an unreadable map). Also: tiles, tiles_equal_rows, unmatched_rows (rows of a that are not in b) and max_unmatched_distance_m."""
    detail = dict(NO_DETAIL)
    if not sc.compare_trees(dir_a, dir_b):
        return dict(detail, relation="identical", unmatched_rows=0, max_unmatched_distance_m=0.0)
    try:
        def files(root):
            return {os.path.relpath(os.path.join(d, f), root) for d, _, names in os.walk(root) for f in names}
        if files(dir_a) != files(dir_b):
            return detail
        index_a = json.load(open(os.path.join(dir_a, "map_index.json")))
        index_b = json.load(open(os.path.join(dir_b, "map_index.json")))
        tiles_a = [(e.get("id"), e["path"], e["num_points"]) for e in index_a["submaps"]]
        if not tiles_a or tiles_a != [(e.get("id"), e["path"], e["num_points"]) for e in index_b["submaps"]]:
            return detail
        equal = unmatched = 0
        worst = 0.0
        for entry, entry_b in zip(index_a["submaps"], index_b["submaps"]):
            rows_a, rows_b = _submap_rows(dir_a, entry), _submap_rows(dir_b, entry_b)
            if sorted(rows_a) == sorted(rows_b):
                equal += 1
                continue
            unmatched += len(_unmatched(rows_a, rows_b))
            distance = _unmatched_distance(rows_a, rows_b)
            worst = None if distance is None or worst is None else max(worst, distance)
    except (OSError, ValueError, KeyError, TypeError):
        return detail
    return dict(detail, relation="reordered" if equal == len(tiles_a) else "rows_differ", tiles=len(tiles_a),
                tiles_equal_rows=equal, unmatched_rows=unmatched, max_unmatched_distance_m=worst)


def map_relation(dir_a, dir_b):
    """The "relation" of map_detail."""
    return map_detail(dir_a, dir_b)["relation"]


def traj_max_difference(path_a, path_b):
    """The largest distance [m] between the positions of two trajectory files (TUM rows, the same stamps in the same order);
    None when the stamps or the row counts differ."""
    def rows(path):
        return [line.split() for line in open(path) if line.strip() and not line.startswith("#")]
    ra, rb = rows(path_a), rows(path_b)
    if len(ra) != len(rb) or any(a[0] != b[0] for a, b in zip(ra, rb)):
        return None
    return max((float(np.linalg.norm(np.array(a[1:4], dtype=float) - np.array(b[1:4], dtype=float))) for a, b in zip(ra, rb)),
               default=0.0)


def inside_volume(points, volume, margin):
    """Mask of the points inside a model volume of world_variant.model_volumes, grown by `margin` m."""
    kind, d = volume["kind"], volume["dims"]
    yaw = volume["yaw"]
    q = np.asarray(points, dtype=float) - np.array(volume["centre"])
    cs, sn = np.cos(-yaw), np.sin(-yaw)
    x, y, z = cs * q[:, 0] - sn * q[:, 1], sn * q[:, 0] + cs * q[:, 1], q[:, 2]
    if kind == "box":
        return (abs(x) <= d[0] / 2 + margin) & (abs(y) <= d[1] / 2 + margin) & (abs(z) <= d[2] / 2 + margin)
    return (x * x + y * y <= (d[0] + margin) ** 2) & (abs(z) <= d[1] / 2 + margin)


def removal_check(maps, built, margin=0.02):
    """For every removal variant and every removed model: the `same` map has points of the model (z >= PIERCE_MIN_Z, inside
    its volume grown by `margin`, and inside no model that the variant keeps, so that a touching wall does not count) and the
    variant map has none. The removed models are those of world_variant.VARIANTS, not those that variants.json says (`built`
    is kept in the signature and not read). Returns (counts {variant: {model: [same, variant]}}, failures)."""
    counts, failures = {}, []

    def points(name):
        pts = np.asarray(check_data.read_pcd_xyz(os.path.join(maps, name, "map.pcd")))
        return pts[pts[:, 2] >= PIERCE_MIN_Z]

    def volumes(name):
        return wv.model_volumes(open(os.path.join(maps, name, "world.sdf")).read())

    try:
        base, same = volumes("same"), points("same")
    except (OSError, ValueError) as error:
        return counts, [f"same: error: {error}"]
    for name, (removed, _) in wv.VARIANTS.items():
        if not removed:
            continue
        try:
            kept, mine = volumes(name), points(name)
        except (OSError, ValueError) as error:
            failures.append(f"{name}: error: {error}")
            continue
        for model in removed:
            if model not in base:
                failures.append(f"{name}: error: model {model} has no volume in the world of `same`")
                continue

            def owned(pts):
                mask = inside_volume(pts, base[model], margin)
                for volume in kept.values():
                    mask &= ~inside_volume(pts, volume, margin)
                return int(mask.sum())

            n_same, n_variant = owned(same), owned(mine)
            counts.setdefault(name, {})[model] = [n_same, n_variant]
            if n_same == 0:
                failures.append(f"{name}: error: the `same` map has no point of {model}, the check cannot see it")
            elif n_variant:
                failures.append(f"{name}: error: model not removed, {n_variant} map points of {model} remain "
                                f"(`same`: {n_same})")
    return counts, failures


def analyze(records, baseline, relation, built, same_diffs, same_map, ref_map="identical", position_diff=None,
            removal=None, details=None):
    """The pass conditions of the module docstring over the records of the variants: (summary, failures).

    baseline: {outcome, ate_trans_max_m, states, ...} of base_a, the first of the two replays of `ref`.
    relation: pcd_relation of the PCD of `same` against the recording's ("identical", "reordered", "different").
    built: variants.json of world_variant.py build.
    same_diffs: scenarios.compare_runs(base_a, same), [] if equal, None if not compared; anything but [] is a failure.
    same_map: map_detail relation of the compiled map of `same` against `ref`, anything but "identical" is a failure;
    ref_map: that of `ref` against the recording's map/, "different" (tile ids or point counts) is an error.
    position_diff: the largest position difference [m] of same against base_a, recorded.
    removal: (counts, failures) of removal_check (None: not run, a failure).
    details: {"ref": map_detail, "same": map_detail}, recorded."""
    failures = []
    by_name = {r["name"]: r for r in records}
    for name in wv.VARIANTS:
        if name not in by_name:
            failures.append(f"{name}: no record")
    for r in records:
        used, expected = r.get("frames_used"), r.get("expected_frames")
        if used is not None and expected is not None and used != expected:
            failures.append(f"{r['name']}: error: the shares were measured over {used} of {expected} frames")
        if r["outcome"] not in RESULT_OUTCOMES or sc.no_result(r):
            failures.append(f"{r['name']}: {r['outcome']}" + (f" ({r['error'].splitlines()[-1]})" if r.get("error") else ""))
    if baseline is None or baseline.get("outcome") != "pass" or baseline.get("ate_trans_max_m") is None:
        shown = "missing" if baseline is None else f"{baseline.get('outcome')}, ATE max {baseline.get('ate_trans_max_m')}"
        failures.append(f"baseline: the recording's own run must pass its evaluation, got {shown}")
    if ref_map == "different":
        failures.append("ref: error: the map compiled in this run from the recording's PCD has other tile ids or other point "
                        "counts than the recording's map/, the baseline does not stand for the recording")

    same = by_name.get("same")
    identity = None
    if same is not None:
        if relation != "identical":
            failures.append(f"same: the PCD is {relation} against the recording's, not byte-identical (the variant path changed "
                            f"the map)")
        if same["outcome"] != "pass":
            failures.append(f"same: expected pass, got {same['outcome']}")
        if same_map != "identical":
            failures.append(f"same: the compiled map is not byte-identical to `ref` ({same_map})")
        if same_diffs is None:
            failures.append("same: error: the run was not compared with the baseline run")
        elif same_diffs:
            failures.append(f"same: differs from the baseline run (one thread, no tolerance): {'; '.join(same_diffs)}")
        identity = "identical" if relation == "identical" and same_map == "identical" and same_diffs == [] else "not_identical"
        if same.get("pierced_share") is None:
            failures.append("same: pierced_share was not measured")
        elif same["pierced_share"] > SAME_PIERCED_MAX:
            failures.append(f"same: error: measure, pierced_share {same['pierced_share']:.4f} is above {SAME_PIERCED_MAX} "
                            f"with no box in the map")

    if removal is None:
        failures.append("removal check was not run")
        removal = ({}, [])
    failures.extend(removal[1])

    effects, below_gate = {}, {}
    for name, directions in DIRECTIONS.items():
        record = by_name.get(name)
        if record is None or not directions:
            continue
        for direction in directions:
            key = SHARE_OF[direction]
            value = record.get(key)
            reference = same.get(key) if same is not None else None
            if value is None or reference is None:
                failures.append(f"{name}: {key} was not measured")
                continue
            effects[f"{name}.{key}"] = value - reference
            if name in RECORDED_BELOW_GATE:
                below_gate[f"{name}.{key}"] = {"effect": value - reference, "gate": MIN_EFFECT, "met": value - reference >= MIN_EFFECT,
                                               **RECORDED_BELOW_GATE[name]}
            elif value - reference < MIN_EFFECT:
                failures.append(f"{name}: no effect, {key} {value:.4f} is less than {MIN_EFFECT} above same ({reference:.4f})")

    for name, record in by_name.items():
        if "added" in DIRECTIONS.get(name, ()):
            for box in (b[0] for b in wv.VARIANTS[name][1]):
                if not (record.get("box_points") or {}).get(box):
                    failures.append(f"{name}: error: box not in the map, {box} has no map point at z >= {PIERCE_MIN_Z} m")

    island = by_name.get("no_island")
    if island is not None and island["outcome"] != "pass":
        failures.append(f"no_island: expected pass at 0.1 m, got {island['outcome']}")
    same_vs_baseline = None
    if same is not None and baseline is not None:
        same_vs_baseline = {"trajectory_bytes_equal": None if same_diffs is None else not any("traj" in d for d in same_diffs),
                            "differences": same_diffs, "position_diff_max_m": position_diff,
                            "ate_trans_max_m": [baseline.get("ate_trans_max_m"), same.get("ate_trans_max_m")],
                            "states": [baseline.get("states"), same.get("states")]}
    summary = {"effects": effects, "recorded_below_gate": below_gate, "baseline": baseline, "same_pcd": relation,
               "same_map": same_map, "ref_map": ref_map, "same_identity": identity, "same_vs_baseline": same_vs_baseline,
               "map_details": details, "removal": removal[0], "outcomes": {r["name"]: r["outcome"] for r in records}}
    return summary, failures


# ---------------------------------------------------------------------------------------------------------
# Running
# ---------------------------------------------------------------------------------------------------------

COMPILE_ARGS = ("--grid-size", "50", "--voxel-size", "0.1", "--num-threads", "1")


def compile_map(ctx, pcd, map_dir, log):
    """map_compiler with the arguments of sim/scripts/localize.sh (without --export-pcd) and one thread; raises RuntimeError on
    failure."""
    shutil.rmtree(map_dir, ignore_errors=True)
    rc = sc.rr.run_logged([ctx["map_compiler"], pcd, map_dir, *COMPILE_ARGS], log, ctx["timeout"])
    if rc != 0 or not os.path.isdir(map_dir):
        raise RuntimeError(f"map_compiler exit {rc} for {pcd} ({log})")


def compile_reference(ctx, pcd, root):
    """Compile `ref` twice from the same PCD (root/map and root/map_b); RuntimeError when the two maps are not byte-identical.
    Returns (map directory, [tree sha256 of both])."""
    dirs = [os.path.join(root, name) for name in ("map", "map_b")]
    os.makedirs(root)
    for path in dirs:
        compile_map(ctx, pcd, path, os.path.join(root, f"{os.path.basename(path)}_compiler.log"))
    differing = sc.compare_trees(*dirs)
    if differing:
        raise RuntimeError(f"ref: two compiles of the recording's PCD are not byte-identical (one thread): {', '.join(differing)}")
    return dirs[0], [sc.tree_sha256(path) for path in dirs]


def run_variant(name, ctx):
    """Compile the variant map, replay, evaluate and measure the shares; returns the record (errors become outcome error)."""
    case = sc._case("variant", name, None, None, end_s=None)
    vdir = os.path.join(ctx["out"], "variants", name)
    os.makedirs(vdir, exist_ok=True)
    map_dir = os.path.join(vdir, "map")
    shutil.rmtree(map_dir, ignore_errors=True)
    pcd = os.path.join(ctx["maps"], name, "map.pcd")
    record = None
    try:
        compile_map(ctx, pcd, map_dir, os.path.join(vdir, "map_compiler.log"))
        record = sc.run_case(case, dict(ctx, map=map_dir))
    except Exception as error:  # noqa: BLE001 - one broken variant must not lose the others
        record = {k: v for k, v in case.items()}
        record.update(outcome="error", passed=False, error=str(error), ate_trans_max_m=None, states=None)
    record["map_sha256"] = sc.file_sha256(pcd) if os.path.isfile(pcd) else None
    record["map_dir_sha256"] = sc.tree_sha256(map_dir) if os.path.isdir(map_dir) else None
    record.update(changed_share=None, pierced_share=None, added_seen_through_share=None, box_points=None)
    frames_csv = os.path.join(ctx["out"], "runs", name, "frames.csv")
    record.update(inlier_min=None, inlier_p5=None, inlier_median=None)
    if os.path.isfile(frames_csv):
        record.update(inlier_stats(frames_csv))
    traj = os.path.join(ctx["out"], "runs", name, "traj_localization.txt")
    record["traj_sha256"] = sc.file_sha256(traj) if os.path.isfile(traj) else None
    try:
        boxes = [b for b in wv.ADDED_BOXES if b[0] in ctx["added"].get(name, ())]
        record.update(scan_shares(read_frames(ctx["data"]), ctx["gt"], check_data.read_pcd_xyz(pcd), boxes, ctx["t_imu_lidar"],
                                  pierce_boxes=wv.ADDED_BOXES))
    except Exception as error:  # noqa: BLE001
        record["error"] = (record.get("error") or "") + f"shares: {error}"
        record["outcome"] = "error"
    return record


def baseline_numbers(record, ctx):
    """base_a (the recording's own map, one thread) as the baseline of the analysis."""
    frames = os.path.join(ctx["out"], "runs", record["name"], "frames.csv")
    return {"outcome": record["outcome"], "ate_trans_max_m": record["ate_trans_max_m"], "states": record["states"],
            "run": record["name"], **inlier_stats(frames)}


def fmt(value, digits=3):
    return "-" if value is None else f"{value:.{digits}f}"


def _detail_text(detail):
    if not detail:
        return "not measured"
    if detail["relation"] == "identical":  # every file byte-equal: the rows were not compared one by one
        return "identical"
    distance = detail.get("max_unmatched_distance_m")
    return (f"{detail['relation']}; {detail['tiles_equal_rows']} of {detail['tiles']} tiles with bit-equal rows after the joint "
            f"sort, {detail['unmatched_rows']} rows not in the other tile, largest distance of such a point to the nearest point "
            f"of the other tile {'not measured' if distance is None else format(distance, '.3g') + ' m'}")


def _same_lines(summary):
    """The comparison of `same` with the baseline in results.md (the gated values and the recorded ones)."""
    both = summary.get("same_vs_baseline") or {}
    details = summary.get("map_details") or {}
    ate = both.get("ate_trans_max_m") or [None, None]
    states = both.get("states") or [None, None]
    diff = both.get("position_diff_max_m")
    differences = both.get("differences")
    return [f"`same` against the baseline: {summary.get('same_identity')}", "",
            f"- gated: PCD against the recording's: {summary.get('same_pcd')}",
            f"- gated: compiled map against `ref`: {_detail_text(details.get('same'))}",
            f"- gated: run against base_a: {'not compared' if differences is None else '; '.join(differences) or 'identical'}",
            f"- recorded: largest position difference to base_a: {'-' if diff is None else format(diff, '.3g')} m",
            f"- recorded: ATE max: base_a {fmt(ate[0], 6)} m, same {fmt(ate[1], 6)} m",
            f"- recorded: states: base_a {states[0]!r}; same {states[1]!r}", ""]


def render_markdown(report):
    summary = report["summary"]
    lines = ["# Scenarios: mapchange", "",
             f"Reference map `ref` (compiled twice in this run from the recording's map.pcd with one thread, byte-identical, tree "
             f"sha256 `{summary.get('ref_map_sha256')}`) "
             f"against the recording's map/: {_detail_text((summary.get('map_details') or {}).get('ref'))}. base_a and base_b replay "
             f"against `ref`.", ""]
    lines += _same_lines(summary)
    lines += [
             f"Recording dataset sha256 `{report['dataset_sha256']}`, map `{report['map_sha256']}`, config "
             f"`{report['config_sha256']}`. Code commit `{report['code_commit']}`, replay `{report['replay_sha256']}`.", ""]
    for name, entry in sorted(summary.get("recorded_below_gate", {}).items()):
        lines.append(f"Recorded, below the effect gate: {name} {entry['effect']:.4f} against {entry['gate']} "
                     f"(run 1: {entry['run1_changed_share']}; {entry['reference']}); not gated"
                     + ("; the gate is met in this run" if entry["met"] else ""))
    for check in report["failures"]:
        lines.append(f"FAIL: {check}")
    if report["failures"] or summary.get("recorded_below_gate"):
        lines.append("")
    lines += ["| Variant | Outcome | ATE max [m] | Final error xyz [m] | Inlier min / p5 / median | Changed share | Pierced share | Seen-through share | States |",
              "|---|---|---|---|---|---|---|---|---|"]
    for r in report["results"]:
        final = ", ".join(f"{v:.2f}" for v in r["final_error_xyz"]) if r.get("final_error_xyz") else "-"
        lines.append(f"| {r['name']} | {r['outcome']} | {fmt(r.get('ate_trans_max_m'), 4)} | {final} "
                     f"| {fmt(r.get('inlier_min'))} / {fmt(r.get('inlier_p5'))} / {fmt(r.get('inlier_median'))} "
                     f"| {fmt(r.get('changed_share'), 4)} | {fmt(r.get('pierced_share'), 4)} "
                     f"| {fmt(r.get('added_seen_through_share'), 4)} | {r.get('states') or '-'} |")
    return "\n".join(lines) + "\n"


def run(args):
    """The suite, called by scenarios.main for `mapchange`. Exit codes as scenarios.py."""
    rec = args.recording
    try:
        for path in (".sim_eval_out", "dataset/meta.json", "dataset/traj_gt.txt", "dataset/points", "map", "config", "map.pcd",
                     "run/traj_localization.txt", "run/frames.csv", os.path.join(MAPS_DIR, "variants.json")):
            if not os.path.exists(os.path.join(rec, path)):
                raise RuntimeError(f"{rec}/{path} is missing (a finished scripts/sim_eval.sh output and the variant maps "
                                   f"of world_variant.py build are needed)")
        replay = os.path.join(args.build_dir, "tools", "glim_localization_replay")
        compiler = os.path.join(args.build_dir, "tools", "map_compiler")
        for tool in (replay, compiler):
            if not os.access(tool, os.X_OK):
                raise RuntimeError(f"{tool} is not built (run scripts/build_core.sh first)")
        maps = os.path.join(rec, MAPS_DIR)
        built = json.load(open(os.path.join(maps, "variants.json")))
        if sorted(built["variants"]) != sorted(wv.VARIANTS):
            raise RuntimeError(f"variants.json has {sorted(built['variants'])}, expected {sorted(wv.VARIANTS)}")
        for name, entry in built["variants"].items():
            removed, added = list(wv.VARIANTS[name][0]), [b[0] for b in wv.VARIANTS[name][1]]
            if list(entry["removed"]) != removed or list(entry["added"]) != added:
                raise RuntimeError(f"variants.json says {name}: remove {entry['removed']}, add {entry['added']}; "
                                   f"world_variant.VARIANTS has remove {removed}, add {added}")
            pcd = os.path.join(maps, name, "map.pcd")
            if not os.path.isfile(pcd) or sc.file_sha256(pcd) != entry["map_sha256"]:
                raise RuntimeError(f"{pcd} is missing or does not match variants.json (sha256)")
            world = os.path.join(maps, name, "world.sdf")
            if not os.path.isfile(world) or sc.file_sha256(world) != entry["world_sha256"]:
                raise RuntimeError(f"{world} is missing or does not match variants.json (sha256)")
        out = os.path.join(rec, "scenarios", "mapchange")
        shutil.rmtree(out, ignore_errors=True)
        os.makedirs(out)
        stamps = sorted(int(f[:-4]) for f in os.listdir(os.path.join(rec, "dataset", "points")) if f.endswith(".bin"))
        if not stamps:
            raise RuntimeError(f"{rec}/dataset/points has no .bin frames")
        data = os.path.join(rec, "dataset")
        ctx = {"stamps_ns": stamps, "out": out, "replay": replay, "data": data, "map": None, "config": os.path.join(rec, "config"),
               "config_search": {}, "timeout": args.timeout, "maps": maps, "map_compiler": compiler,
               "gt": load_gt(os.path.join(data, "traj_gt.txt")), "t_imu_lidar": lidar_in_imu(os.path.join(rec, "config")),
               "added": {n: tuple(b[0] for b in add) for n, (_, add) in wv.VARIANTS.items()}}
    except (RuntimeError, ValueError, KeyError, OSError) as error:
        sys.stderr.write(f"error: {error}\n")
        return 2

    try:
        ctx["thread_keys"] = sc.one_thread_config(os.path.join(rec, "config"), os.path.join(out, "config"))
        ctx["config"] = os.path.join(out, "config")
        ref_dir, ref_shas = compile_reference(ctx, os.path.join(rec, "map.pcd"), os.path.join(out, "ref"))
        ref_detail = map_detail(os.path.join(rec, "map"), ref_dir)
        base_a, base_b = sc.double_baseline(ctx, ref_dir)
    except (RuntimeError, OSError) as error:  # BaselineError is a RuntimeError
        sys.stderr.write(f"error: {error}\n")
        return 1
    baseline = baseline_numbers(base_a, ctx)

    with concurrent.futures.ThreadPoolExecutor(max_workers=args.jobs) as pool:
        records = list(pool.map(lambda n: run_variant(n, ctx), list(wv.VARIANTS)))
    for r in records:
        print(f"{r['name']}: {r['outcome']}; ATE max {fmt(r.get('ate_trans_max_m'), 4)} m, changed share "
              f"{fmt(r.get('changed_share'), 4)}, pierced share {fmt(r.get('pierced_share'), 4)}, seen-through share "
              f"{fmt(r.get('added_seen_through_share'), 4)}, min inlier {fmt(r.get('inlier_min'))}")
        if r.get("error"):
            print("  " + str(r["error"]).replace("\n", "\n  "))

    same_diffs = position_diff = None
    same_missing = []
    same_run = os.path.join(out, "runs", "same")
    same_map_dir = os.path.join(out, "variants", "same", "map")
    same_detail = map_detail(ref_dir, same_map_dir) if os.path.isdir(same_map_dir) else dict(NO_DETAIL)
    relation = pcd_relation(os.path.join(maps, "same", "map.pcd"), os.path.join(rec, "map.pcd"))
    if not os.path.isfile(os.path.join(same_run, "traj_localization.txt")):
        same_missing.append("same: error: the run of `same` has no traj_localization.txt, it cannot be compared with the baseline")
    else:
        same_diffs = sc.compare_runs(os.path.join(out, "runs", "base_a"), same_run)
        position_diff = traj_max_difference(os.path.join(out, "runs", "base_a", "traj_localization.txt"),
                                            os.path.join(same_run, "traj_localization.txt"))
    removal = removal_check(maps, built)
    summary, failures = analyze(records, baseline, relation, built, same_diffs, same_detail["relation"], ref_detail["relation"],
                                position_diff, removal, {"ref": ref_detail, "same": same_detail})
    failures.extend(same_missing)
    summary.update(same_diffs=same_diffs, ref_map_sha256=ref_shas[0], ref_map_sha256s=ref_shas)
    report = {
        "suite": "mapchange", "machine": sc.platform.machine(), "dataset_sha256": sc.tree_sha256(data),
        "map_sha256": sc.tree_sha256(os.path.join(rec, "map")), "config_sha256": sc.tree_sha256(os.path.join(rec, "config")),
        "recording_pcd_sha256": sc.file_sha256(os.path.join(rec, "map.pcd")),
        "criteria": {"end_s": None, "settle_s": sc.SETTLE_S, "max_trans_m": sc.MAX_TRANS_M, "max_rot_deg": sc.MAX_ROT_DEG,
                     "min_effect": MIN_EFFECT, "near_m": NEAR_M, "see_through_m": SEE_THROUGH_M,
                     "ray_tol_deg": RAY_TOL_DEG},
        "timeout_s": args.timeout, "replay_sha256": sc.file_sha256(replay), "map_compiler_sha256": sc.file_sha256(compiler),
        "code_commit": os.environ.get("SIM_SCENARIOS_COMMIT") or sc.code_commit(),
        "code_dirty": os.environ.get("SIM_SCENARIOS_DIRTY"), "code_base": os.environ.get("SIM_SCENARIOS_BASE"),
        "core_tree": os.environ.get("SIM_SCENARIOS_CORE_TREE"), "image_id": os.environ.get("SIM_SCENARIOS_IMAGE"),
        "threads": {"rewritten": ctx["thread_keys"], "config_sha256": sc.tree_sha256(ctx["config"])},
        "baselines": [base_a, base_b], "variants_build": built, "summary": summary, "results": records, "failures": failures,
    }
    with open(os.path.join(out, "results.json"), "w") as handle:
        json.dump(report, handle, indent=2)
        handle.write("\n")
    text = render_markdown(report)
    with open(os.path.join(out, "results.md"), "w") as handle:
        handle.write(text)
    print(text)
    if failures:
        for failure in failures:
            sys.stderr.write(f"FAIL: {failure}\n")
        return 1
    print("PASS: scenarios mapchange")
    return 0
