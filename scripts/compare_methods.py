#!/usr/bin/env python3
"""Compare localization methods on one bag: accuracy, latency, CPU and memory (docs/benchmark.md).

  compare_methods.py --bench <dir> --gt <traj_gt.txt> [--settle 2] [--svg <file>]

<bench> holds <method>/run<k>/ directories written by sim/scripts/bench_run.sh (clouds.csv, poses.csv,
traj.txt and resources.json of sim/scripts/bench_recorder.py). For every run:
- ATE and RPE against the ground truth with the functions of evaluate.py: no alignment, the window
  starts --settle seconds after the first cloud, RPE over 1 m;
- latency: the receive time of the pose minus the receive time of the cloud with the same stamp
  (within --stamp-tol), both on the monotonic clock of the recorder;
- poses: the fraction of the clouds that got a pose, and the poses that match no cloud;
- CPU: utime + stime of the node between the first and the last cloud, per scan and as a mean percentage
  of one core;
- memory: VmHWM (peak RSS) at the end, and the largest VmRSS sample;
- GPU memory, only for a run with the "gpu" record of sim/scripts/bench_gpu.py: the device memory, peak minus
  before. A run of the method glim_gpu without that record is an error. A Jetson record (source "tegra") has no
  device memory (the GPU shares the system memory, reported as system_memory_* only), so it adds no GPU memory.
Every run also gets an outcome (error, no_pose, diverged, stopped, incomplete, inaccurate, pass; first match
wins, limits in the constants below) and a tracked share: the clouds in the window with a pose within
0.1 m and 1 deg, over ALL clouds in the window, so a missing pose cannot improve it. ATE and RPE are shown
for a cell only when every run of it is pass or inaccurate; otherwise the cell shows the outcome counts.

  compare_methods.py --maps --bench <dir> --gt <traj_gt.txt>

reads <bench>/maps/<variant>/map.json (keys variant, export_sha256, map_tree_sha256) and
<bench>/maps/<variant>/<method>/run<k>/ (with map_ref.json, the same three keys), writes
<bench>/benchmark_maps.json and .md. Exit 1: a run is "error" (also a listed run that is missing, or a
map_ref.json that disagrees with map.json; the session is then "not complete", unless it is also invalid or not
judged) or the shifted control fails; exit 3: the session is invalid, or the
result files do not say enough to judge it (session_check; the rule is in docs/benchmark.md, "Session validity").
A variant with <variant>/traj_gt.txt (sim/scripts/bench_maps.py, prepared maps) is judged against that reference, with
the sha256 of gt_sha256 in map.json and in map_ref.json of every run; a difference, or only one of the two files, is an
error, never --gt instead. With `sdf` and without `same` in the session, `sdf` is the control. ndt_as in map.json: the
lidarloc cells of that map are not run, the table names the map that has them.
A run that host.json records twice as "not run: load" was never started: it is left out and the cell shows its n.
For glim_localization rows "not received" and "received, no pose" come from "input" of resources.json (input_counts).
A run of glim_m2, glim_r or glim_k (the scan loss arms, ros_config.py ARMS) without config/arm_ref.json holding the settings
of its arm is an error, and so is that file in a run of another method.

  compare_methods.py --offsets --bench <dir> --gt <traj_gt.txt>

reads <bench>/offsets/<case>/<method>/run<k>/ (wrong initial poses, sim/scripts/bench_init.py) and writes
<bench>/benchmark_offsets.json and .md. Every run also gets a recovery (first match wins, from the FIRST cloud to the
end of the bag): error, no_pose, stopped, wrong, incomplete, recovered. settled_at_s is the first pose after the last pose
beyond 0.1 m or 1 deg; a run is wrong when there is none or it is later than RECOVER_S. init_ref.json must hold the
pose of the case. last_bad_s and bad_after_25s (report only) tell a late single bad pose from a wrong convergence.
`exact` is the control of the session; exit codes as with --maps. Exit 2: runs with and without an initial offset in
one bench.
Writes <bench>/benchmark.json (every run and the summary) and <bench>/benchmark.md (one row per method:
the median over the runs and the range in brackets; a cell where only k of the n runs have a value, for
example a run without poses, says "[k of n runs]", and "n/a" when none has), and with --svg a bar chart of latency and ATE
(plain SVG, as the other figures of docs/media).
"""
import argparse
import bisect
import copy
import csv
import hashlib
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(1, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "sim", "scripts"))
import bench_init  # noqa: E402
import evaluate  # noqa: E402
import ros_config  # noqa: E402

LABELS = {
    "glim": "glim_localization",
    "glim_gpu": "glim_localization (GPU)",
    "glim_m2": "glim_localization, map_max_submaps 2",
    "glim_r": "glim_localization, points_qos reliable",
    "glim_k": "glim_localization, points_qos keep_last 20",
    "lidarloc": "lidar_localization_ros2 NDT (IMU, default)",
    "lidarloc_noimu": "lidar_localization_ros2 NDT, no IMU",
}
ORDER = ["glim", "glim_m2", "glim_r", "glim_k", "glim_gpu", "lidarloc", "lidarloc_noimu"]

# Limits of the outcome, fixed before any run (docs/benchmark.md); not tuned after results.
DIVERGED_M, DIVERGED_DEG = 1.0, 10.0
PASS_M, PASS_DEG = 0.1, 1.0
STOP_GAP_S = 1.0
MIN_POSE_SHARE = 0.90
RECOVER_S = 25.0  # END_S of sim/scripts/scenarios.py: a pose that settles later is "wrong"
MIN_RUNS = 3  # session validity (docs/benchmark.md): a "same" cell with fewer voids the session
MAX_NOT_STARTED = 6  # runs not started for load at their first attempt
MAX_NOT_STARTED_SDF = 4  # the same in a session with the control "sdf" (30 runs, #147)
TRANSPORT_LOSS_MAX = 1  # scans received without a pose, for "incomplete: transport loss"
NOT_RUN = "not run: load"  # status in "loads" of host.json
NODE_INPUT = ("glim", "glim_gpu", "glim_m2", "glim_r", "glim_k")  # the methods whose node reports a received count
GT_TOL_S = 0.01
TRACKED = ("pass", "inaccurate")
RECOVERIES = ("recovered", "incomplete", "wrong", "stopped", "no_pose", "error")
OUTCOMES = ("pass", "inaccurate", "incomplete", "stopped", "diverged", "no_pose", "error")
GATED = ("ate_trans_rmse_mm", "ate_trans_max_mm", "ate_rot_rmse_deg", "rpe_trans_rmse_mm", "rpe_rot_rmse_deg")
MAP_KEYS = ("variant", "export_sha256", "map_tree_sha256")
REFERENCE_KEYS = ("frame", "gt_sha256", "submaps", "points", "ndt_as")  # of map.json, in the report when there

# (key, column header, format) of the table
COLUMNS = [
    ("tracked_share", "Tracked share", "{:.3f}"),
    ("ate_trans_rmse_mm", "ATE trans RMSE [mm]", "{:.1f}"),
    ("ate_rot_rmse_deg", "ATE rot RMSE [deg]", "{:.3f}"),
    ("rpe_trans_rmse_mm", "RPE trans RMSE [mm/m]", "{:.1f}"),
    ("rpe_rot_rmse_deg", "RPE rot RMSE [deg/m]", "{:.3f}"),
    ("latency_median_ms", "Latency median [ms]", "{:.1f}"),
    ("latency_p95_ms", "Latency p95 [ms]", "{:.1f}"),
    ("latency_max_ms", "Latency max [ms]", "{:.1f}"),
    ("cpu_ms_per_scan", "CPU per scan [ms]", "{:.1f}"),
    ("cpu_percent", "CPU [% of a core]", "{:.0f}"),
    ("peak_rss_mib", "Peak RSS [MiB]", "{:.0f}"),
    ("pose_fraction", "Scans with a pose", "{:.3f}"),
]
INPUT_COLUMNS = [("not_received", "Not received", "{:.0f}"), ("received_no_pose", "Received, no pose", "{:.0f}")]
GPU_COLUMN = ("peak_gpu_mib", "Peak GPU memory [MiB]", "{:.0f}")  # only when a method has it


def read_csv(path):
    with open(path) as handle:
        return list(csv.DictReader(handle))


def latency(clouds, poses, stamp_tol_ns):
    """Pair every cloud with the pose of the same stamp.

    clouds, poses: lists of (stamp_ns, recv_ns). A pose pairs with the cloud of the nearest stamp within
    stamp_tol_ns, each cloud with at most one pose (the first received). Returns the latencies in ms in
    the order of the clouds, the number of clouds without a pose and the number of poses without a cloud.
    """
    stamps = sorted(s for s, _ in clouds)
    recv = {}
    for s, r in clouds:
        recv.setdefault(s, r)
    pose_of = {}
    unmatched_poses = 0
    for s, r in poses:
        i = bisect.bisect_left(stamps, s)
        near = [stamps[j] for j in (i - 1, i) if 0 <= j < len(stamps)]
        best = min(near, key=lambda c: abs(c - s)) if near else None
        if best is None or abs(best - s) > stamp_tol_ns or best in pose_of:
            unmatched_poses += 1
            continue
        pose_of[best] = r
    latencies = [(pose_of[s] - recv[s]) * 1e-6 for s in sorted(recv) if s in pose_of]
    return latencies, len(recv) - len(pose_of), unmatched_poses


def cpu_usage(resources, num_clouds):
    """CPU ms per scan and the mean percentage of one core between the first and the last cloud."""
    first, last = resources.get("cpu_first"), resources.get("cpu_last")
    if not first or not last or num_clouds < 2 or last[0] <= first[0]:
        return None, None
    cpu_s = (last[1] - first[1]) / resources["clk_tck"]
    wall_s = (last[0] - first[0]) * 1e-9
    return cpu_s * 1000.0 / (num_clouds - 1), 100.0 * cpu_s / wall_s


def accuracy(gt, est_path, start_s, max_time_diff=0.01, rpe_delta_m=1.0):
    """ATE and RPE RMSE of the estimates from start_s, without alignment (evaluate.py functions)."""
    from evo.core import metrics, sync
    from evo.core.trajectory import PoseTrajectory3D

    # Only the poses that the outcome judges: a bad pose before the window or past the ground truth must not
    # make the whole file unreadable.
    rows = np.loadtxt(est_path, dtype=float, ndmin=2).reshape(-1, 8)
    nearest = np.array([np.abs(gt.timestamps - t).min() for t in rows[:, 0]])
    rows = rows[(rows[:, 0] >= start_s - 1e-6) & (nearest <= max_time_diff)]
    if len(rows) < 2:
        raise evaluate.InputError("fewer than 2 poses in the window")
    if not np.isfinite(rows).all():
        raise evaluate.InputError("non-finite poses in the window")
    est = PoseTrajectory3D(rows[:, 1:4], rows[:, [7, 4, 5, 6]], rows[:, 0])
    gt_matched, est_matched = sync.associate_trajectories(gt, est, max_diff=max_time_diff)
    keep = np.where(est_matched.timestamps >= start_s - 1e-6)[0]
    if keep.size < 2:
        raise evaluate.InputError("fewer than 2 poses in the window")
    gt_eval, est_eval = copy.deepcopy(gt_matched), copy.deepcopy(est_matched)
    gt_eval.reduce_to_ids(keep)
    est_eval.reduce_to_ids(keep)
    trans, rot = metrics.PoseRelation.translation_part, metrics.PoseRelation.rotation_angle_deg
    ate_trans = evaluate.statistics(evaluate.absolute_error(gt_eval, est_eval, trans))
    result = {
        "num_evaluated": int(keep.size),
        "ate_trans_rmse_mm": 1000.0 * ate_trans["rmse"],
        "ate_trans_max_mm": 1000.0 * ate_trans["max"],
        "ate_rot_rmse_deg": evaluate.statistics(evaluate.absolute_error(gt_eval, est_eval, rot))["rmse"],
    }
    for key, relation, scale in (("rpe_trans_rmse_mm", trans, 1000.0), ("rpe_rot_rmse_deg", rot, 1.0)):
        try:
            result[key] = scale * evaluate.statistics(evaluate.relative_error(gt_eval, est_eval, relation, rpe_delta_m))["rmse"]
        except Exception:  # a trajectory shorter than the delta
            result[key] = None
    return result


def gt_arrays(gt):
    """Timestamps [s], positions and xyzw quaternions of an evo trajectory."""
    return gt.timestamps, gt.positions_xyz, gt.orientations_quat_wxyz[:, [1, 2, 3, 0]]


def parse_poses(pose_rows):
    """(stamp_ns, 7 floats) per poses.csv row. A row that does not parse (missing column, truncated row, text)
    is a ValueError: the file is broken, which is a harness failure and not a pose of the method."""
    parsed = []
    for row in pose_rows:
        if None in row or any(row.get(k) is None for k in ("stamp_ns", "x", "y", "z", "qx", "qy", "qz", "qw")):
            raise ValueError("poses.csv has a missing column or a truncated row")
        parsed.append((int(row["stamp_ns"]), np.array([float(row[k]) for k in ("x", "y", "z", "qx", "qy", "qz", "qw")])))
    return parsed


def pose_errors(stamp_ns, v, gt_a, shift):
    """(translation error [m], rotation error [deg]); inf for a non-finite pose or a zero quaternion, None
    when no ground truth is within GT_TOL_S."""
    times, pos, quat = gt_a
    t = stamp_ns * 1e-9
    i = int(np.clip(np.searchsorted(times, t), 1, len(times) - 1))
    i = i - 1 if abs(times[i - 1] - t) <= abs(times[i] - t) else i
    if abs(times[i] - t) > GT_TOL_S:
        return None
    norm = np.linalg.norm(v[3:])
    if not np.isfinite(v).all() or norm == 0.0:
        return np.inf, np.inf
    trans = float(np.linalg.norm(v[:3] - (pos[i] + shift)))
    dot = min(abs(float(np.dot(v[3:] / norm, quat[i] / np.linalg.norm(quat[i])))), 1.0)
    return trans, float(np.degrees(2.0 * np.arccos(dot)))


def classify(clouds, pose_rows, gt_a, settle_s, stamp_tol_ns, node_exited=False, shift=(0.0, 0.0, 0.0)):
    """The outcome of one run and the tracked share (see the module docstring).

    clouds: stamps [ns]. pose_rows: dicts of poses.csv. The window holds the clouds from settle_s after the
    first one, and is the denominator of the tracked share. EVERY pose from the start of the window with a
    ground truth is judged for diverged and pass (duplicates and poses that match no cloud too). A pose that
    matches a cloud but has no ground truth is an error; one that matches none is counted in poses_without_gt. A pose
    answers the cloud of the nearest stamp within stamp_tol_ns, the first pose received per cloud; only
    those count for incomplete and the tracked share.
    """
    stamps = sorted(set(clouds))
    if not stamps:
        return {"outcome": "error", "error": "no clouds"}
    start = stamps[0] + int(settle_s * 1e9) - 1000
    window = [s for s in stamps if s >= start]
    if not window:
        return {"outcome": "error", "error": "no clouds in the window"}
    try:
        poses = parse_poses(pose_rows)
    except (ValueError, TypeError) as error:
        return {"outcome": "error", "error": f"poses.csv: {error}"}
    shift = np.asarray(shift, dtype=float)
    answer, judged, no_gt, ignored = {}, [], 0, 0
    for stamp, v in poses:
        if stamp < start:
            continue
        err = pose_errors(stamp, v, gt_a, shift)
        i = bisect.bisect_left(stamps, stamp)
        near = [stamps[j] for j in (i - 1, i) if 0 <= j < len(stamps)]
        best = min(near, key=lambda c: abs(c - stamp))
        matches = abs(best - stamp) <= stamp_tol_ns
        if err is None:  # the ground truth must cover the clouds; a pose of the method elsewhere is not judged
            no_gt += matches
            ignored += not matches
            continue
        judged.append((stamp, err))
        if matches and best not in answer:
            answer[best] = err
    if no_gt:
        return {"outcome": "error", "error": f"{no_gt} poses of clouds without ground truth"}
    n = len(window)
    good = sum(1 for t, r in answer.values() if t <= PASS_M and r <= PASS_DEG)
    result = {"window_clouds": n, "window_poses": len(answer), "window_pose_share": len(answer) / n,
              "tracked_share": good / n, "time_to_failure_s": None, "poses_without_gt": ignored}
    bad = sorted(s for s, (t, r) in judged if not (t <= DIVERGED_M and r <= DIVERGED_DEG))
    last_pose = max(answer) if answer else None
    if len(answer) < 2:
        result["outcome"] = "no_pose"
    elif bad:
        result["outcome"] = "diverged"
        result["time_to_failure_s"] = (bad[0] - stamps[0]) * 1e-9
    elif node_exited or (stamps[-1] - last_pose) * 1e-9 > STOP_GAP_S:
        result["outcome"] = "stopped"
        result["time_to_failure_s"] = (last_pose - stamps[0]) * 1e-9
    elif len(answer) / n < MIN_POSE_SHARE:
        result["outcome"] = "incomplete"
    else:
        result["outcome"] = "pass" if all(t <= PASS_M and r <= PASS_DEG for _, (t, r) in judged) else "inaccurate"
    return result


def check_traj(run_dir, pose_rows):
    """traj.txt must be the poses of poses.csv (the recorder writes both from one list): ATE comes from the
    one and the outcome from the other. A missing, unparsable or different file is an error string."""
    try:
        with open(os.path.join(run_dir, "traj.txt")) as handle:
            traj = np.array([[float(x) for x in line.split()] for line in handle if line.strip()], dtype=float).reshape(-1, 8)
        poses = parse_poses(pose_rows)
    except (OSError, ValueError, TypeError) as error:
        return f"traj.txt: {error}"
    if len(traj) != len(poses):
        return f"traj.txt has {len(traj)} poses, poses.csv {len(poses)}"
    if poses:
        csv_rows = np.array([[s * 1e-9, *v] for s, v in poses])
        if not np.allclose(traj, csv_rows, atol=1e-6, rtol=0, equal_nan=True):
            return "traj.txt disagrees with poses.csv"
    return None


def input_counts(record, clouds, num_poses, unmatched_poses):
    """(not received, received without a pose) of a run, None where unknown: never 0 for unknown, never clipped.

    record: "input" of resources.json. The count is complete only when its entry arrived after the last cloud. A
    negative difference, and a pose that belongs to no cloud of its own, say that the counts do not fit together.
    """
    def count(key):
        value = record.get(key)
        return value if isinstance(value, int) and not isinstance(value, bool) else None

    if not isinstance(record, dict) or not clouds or count("received") is None or count("recv_ns") is None:
        return None, None
    if count("recv_ns") <= max(recv for _, recv in clouds):
        return None, None
    not_received = len({s for s, _ in clouds}) - count("received")
    no_pose = count("received") - num_poses
    return (not_received if not_received >= 0 else None,
            no_pose if not_received >= 0 and no_pose >= 0 and not unmatched_poses else None)


def arm_problem(run_dir, method):
    """A run of an arm (glim_m2, glim_r, glim_k) must have the settings of that arm in config/arm_ref.json (ros_config.py
    --arm, read back from the files the node got); a run of any other method must have no such file."""
    path = os.path.join(run_dir, "config", "arm_ref.json")
    arm = ros_config.ARM_METHODS.get(method)
    if arm is None:
        return f"config/arm_ref.json in a run of {method}" if os.path.exists(path) else None
    try:
        with open(path) as handle:
            ref = json.load(handle)
    except (OSError, ValueError):
        return f"no readable config/arm_ref.json for {method}"
    if ref != dict(arm=arm, **ros_config.ARMS[arm]):
        return f"config/arm_ref.json does not hold the settings of arm {arm}: {ref}"
    return None


def run_metrics(run_dir, gt, settle_s, stamp_tol_ns, method=None):
    clouds = [(int(r["stamp_ns"]), int(r["recv_ns"])) for r in read_csv(os.path.join(run_dir, "clouds.csv"))]
    pose_rows = read_csv(os.path.join(run_dir, "poses.csv"))
    poses = [(int(r["stamp_ns"]), int(r["recv_ns"])) for r in pose_rows]
    with open(os.path.join(run_dir, "resources.json")) as handle:
        resources = json.load(handle)
    problem = check_traj(run_dir, pose_rows) or arm_problem(run_dir, method)
    if problem:
        return {"outcome": "error", "error": problem}
    gpu = resources.get("gpu")
    if method == "glim_gpu" and (not isinstance(gpu, dict) or gpu.get("backend") != "gpu"):
        return {"outcome": "error", "error": "resources.json has no GPU record (bench_gpu.py): not a GPU run"}
    lat, missing, unmatched = latency(clouds, poses, stamp_tol_ns)
    num_clouds = len({s for s, _ in clouds})
    cpu_per_scan, cpu_percent = cpu_usage(resources, num_clouds)
    rss = [kb for _, kb in resources.get("rss_kb", []) if kb is not None]
    result = {
        "num_clouds": num_clouds,
        "cloud_stamps_sha": hashlib.sha256(repr(sorted({c for c, _ in clouds})).encode()).hexdigest(),
        "num_poses": len(poses),
        "missing_poses": missing,
        "unmatched_poses": unmatched,
        "pose_fraction": (num_clouds - missing) / num_clouds if num_clouds else 0.0,
        "latency_median_ms": float(np.median(lat)) if lat else None,
        "latency_p95_ms": float(np.percentile(lat, 95)) if lat else None,
        "latency_max_ms": float(np.max(lat)) if lat else None,
        "cpu_ms_per_scan": cpu_per_scan,
        "cpu_percent": cpu_percent,
        "peak_rss_mib": resources["vm_hwm_kb"] / 1024.0 if resources.get("vm_hwm_kb") else None,
        "max_sampled_rss_mib": max(rss) / 1024.0 if rss else None,
    }
    if gpu and "peak_delta_mib" in gpu:  # not a Jetson record: its memory is the system memory, not the GPU's
        result["peak_gpu_mib"] = gpu["peak_delta_mib"]
    if method in NODE_INPUT:
        result["not_received"], result["received_no_pose"] = input_counts(resources.get("input"), clouds, len(poses), unmatched)
    result.update({k: resources[k] for k in ("tiles", "tile_warning") if k in resources})  # bench_run.sh --gt
    for key in ("ate_trans_rmse_mm", "ate_trans_max_mm", "ate_rot_rmse_deg", "rpe_trans_rmse_mm", "rpe_rot_rmse_deg"):
        result[key] = None
    result.update(classify([c for c, _ in clouds], pose_rows, gt_arrays(gt), settle_s, stamp_tol_ns,
                           bool(resources.get("node_exited")) or ("vm_hwm_kb" in resources and resources["vm_hwm_kb"] is None)))
    if clouds and len(poses) >= 2:
        start_s = min(s for s, _ in clouds) * 1e-9 + settle_s
        try:
            result.update(accuracy(gt, os.path.join(run_dir, "traj.txt"), start_s))
        except Exception as error:  # InputError, or evo's own types on bad input
            result["accuracy_error"] = str(error)
    if result["outcome"] in TRACKED and "accuracy_error" in result:
        return {"outcome": "error", "error": "accuracy: " + result["accuracy_error"]}
    no_pose = result.get("received_no_pose")
    if result["outcome"] == "incomplete" and no_pose is not None and no_pose <= TRANSPORT_LOSS_MAX:
        result["label"] = "incomplete: transport loss"  # the outcome stays: the counts and gates use it
    return result


def is_number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and np.isfinite(value)


def summarize(runs):
    """The median and the range of every metric over the runs that have a value for it.

    Each entry also has "valid" (the runs with a value) and "runs" (all runs), so that a run that failed
    for a metric (no pose, no CPU sample, an accuracy error) shows in the table instead of being dropped.
    A metric without a value in any run gets only the two counts; a key with a non-number (text) is skipped.
    """
    summary = {}
    counts = outcome_counts(runs)
    gate = bool(counts) and not all(o in TRACKED for o in counts)  # ATE and RPE only where every run tracked
    for key in dict.fromkeys(k for r in runs for k in r):
        values = [r.get(key) for r in runs]
        if key == "outcomes" or any(v is not None and not is_number(v) for v in values):
            continue
        if gate and key in GATED:
            summary[key] = {"valid": 0, "runs": len(values), "gated": True}
            continue
        valid = [float(v) for v in values if v is not None]
        entry = {"valid": len(valid), "runs": len(values)}
        if valid:
            entry.update(median=float(np.median(valid)), min=min(valid), max=max(valid))
        summary[key] = entry
    summary["outcomes"] = counts
    labels = [r["label"] for r in runs if "label" in r]
    if labels:
        rest = outcome_counts([r for r in runs if "label" not in r])
        summary["outcome_text"] = counts_text({**rest, **{x: labels.count(x) for x in labels}})
    return summary


def outcomes_cell(summary):
    return summary.get("outcome_text") or counts_text(summary.get("outcomes", {}))


def outcome_counts(runs):
    counts = {o: sum(1 for r in runs if r.get("outcome") == o) for o in OUTCOMES}
    return {o: n for o, n in counts.items() if n}


def counts_text(counts):
    return ", ".join(f"{n} {o}" for o, n in counts.items()) or "n/a"


def tracked_cell(summary):
    """True when every run of the cell is pass or inaccurate, so that ATE and RPE mean something."""
    counts = summary.get("outcomes", {})
    return bool(counts) and all(o in TRACKED for o in counts)


def cell(stat, fmt, none="n/a"):
    """"median (min to max)", with "[k of n runs]" when only k of the n runs have a value; "n/a" for none."""
    if stat is None or "median" not in stat:
        return "n/a" if stat is None else f"{none} [0 of {stat['runs']} runs]"
    text = fmt.format(stat["median"])
    if fmt.format(stat["min"]) != fmt.format(stat["max"]):
        text += f" ({fmt.format(stat['min'])} to {fmt.format(stat['max'])})"
    if stat.get("valid", 1) < stat.get("runs", 1):
        text += f" [{stat['valid']} of {stat['runs']} runs]"
    return text


def cell_for(summary, key, fmt):
    """A table cell; ATE and RPE only when every run kept tracking, else the outcome counts."""
    if key in GATED and summary.get("outcomes") and not tracked_cell(summary):
        return counts_text(summary["outcomes"])
    return cell(summary.get(key), fmt, "unknown" if key in [k for k, _, _ in INPUT_COLUMNS] else "n/a")


def input_columns(summaries):
    """The columns of the received count, only when a method has one (n/a for the others, they publish none)."""
    return INPUT_COLUMNS if any(INPUT_COLUMNS[0][0] in s for s in summaries) else []


def runs_cell(n):
    return f"n = {n}" if n < MIN_RUNS else str(n)


def format_table(summaries, num_runs):
    """A Markdown table, one row per method: the median over the runs and the range in brackets."""
    columns = COLUMNS + input_columns(summaries.values()) + ([GPU_COLUMN] if any(GPU_COLUMN[0] in s for s in summaries.values()) else [])
    header = ["Method", "Runs", "Outcomes"] + [title for _, title, _ in columns]
    lines = ["| " + " | ".join(header) + " |", "|" + "---|" * len(header)]
    for method, summary in summaries.items():
        row = [LABELS.get(method, method), runs_cell(num_runs[method]), outcomes_cell(summary)]
        row += [cell_for(summary, key, fmt) for key, _, fmt in columns]
        lines.append("| " + " | ".join(row) + " |")
    return "\n".join(lines) + "\n"


def nice_step(top, ticks=4):
    raw = top / ticks
    magnitude = 10 ** np.floor(np.log10(raw))
    return float(min(m * magnitude for m in (1, 2, 2.5, 5, 10) if m * magnitude >= raw))


def plot_svg(summaries, path):
    """Plain SVG bars, in the style of docs/media/gpu_profile_*.svg: latency (median, p95 whisker) and ATE."""
    colors = {"glim": "#2a78d6", "glim_gpu": "#8ab4ea", "glim_m2": "#6a4fc1", "glim_r": "#1f9e89", "glim_k": "#7a8fa6",
              "lidarloc": "#eb6834", "lidarloc_noimu": "#f2a57f"}
    methods = list(summaries)
    width, left, right, row_h = 760, 300, 680, 22
    panels = [("latency_median_ms", "latency_p95_ms", "Latency, scan in to pose out [ms]: median, whisker to p95"),
              ("ate_trans_rmse_mm", None, "ATE translation RMSE [mm]")]
    out = []
    y = 76
    for key, whisker_key, title in panels:
        values = [summaries[m].get(key, {}).get("median") for m in methods]
        whiskers = [summaries[m].get(whisker_key, {}).get("median") if whisker_key else None for m in methods]
        top = max([v for v in values + whiskers if v is not None] or [1.0]) or 1.0
        step = nice_step(top)
        span = step * np.ceil(top / step)
        scale = (right - left) / span
        out.append(f'<text x="16" y="{y}" font-size="13" font-weight="600" fill="#0b0b0b">{title}</text>')
        y0, y1 = y + 8, y + 8 + row_h * len(methods)
        for i in range(int(round(span / step)) + 1):
            x = left + i * step * scale
            out.append(f'<line x1="{x:.1f}" y1="{y0}" x2="{x:.1f}" y2="{y1}" stroke="#e4e3df" stroke-width="1"/>')
            out.append(f'<text x="{x:.1f}" y="{y1 + 16}" font-size="11" fill="#52514e" text-anchor="middle">{i * step:g}</text>')
        for i, (method, value, whisker) in enumerate(zip(methods, values, whiskers)):
            top_y = y0 + 4 + i * row_h
            label = LABELS.get(method, method)
            out.append(f'<text x="{left - 10}" y="{top_y + 11}" font-size="12" fill="#0b0b0b" text-anchor="end">{label}</text>')
            if value is None:
                note = counts_text(summaries[method]["outcomes"]) if key in GATED and summaries[method].get("outcomes") else "n/a"
                out.append(f'<text x="{left + 6}" y="{top_y + 11}" font-size="11" fill="#52514e">{note}</text>')
                continue
            x_end = left + value * scale
            color = colors.get(method, "#8a8984")
            out.append(f'<rect x="{left}" y="{top_y}" width="{max(x_end - left, 1):.1f}" height="14" rx="3" fill="{color}">'
                       f'<title>{label}: {value:.2f}</title></rect>')
            text_x = x_end
            if whisker is not None:
                xw = left + whisker * scale
                out.append(f'<line x1="{x_end:.1f}" y1="{top_y + 7}" x2="{xw:.1f}" y2="{top_y + 7}" stroke="#0b0b0b" stroke-width="1"/>')
                out.append(f'<line x1="{xw:.1f}" y1="{top_y + 2}" x2="{xw:.1f}" y2="{top_y + 12}" stroke="#0b0b0b" stroke-width="1">'
                           f'<title>p95: {whisker:.2f}</title></line>')
                text_x = max(x_end, xw)
                text = f"{value:.1f} (p95 {whisker:.1f})"
            else:
                text = f"{value:.1f}"
            out.append(f'<text x="{text_x + 6:.1f}" y="{top_y + 11}" font-size="11" fill="#52514e">{text}</text>')
        out.append(f'<line x1="{left}" y1="{y0}" x2="{left}" y2="{y1}" stroke="#52514e" stroke-width="1"/>')
        y = y1 + 46
    height = y - 20
    head = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}" '
            'font-family="-apple-system,Segoe UI,Helvetica,Arial,sans-serif" role="img" '
            'aria-label="Benchmark on the Gazebo bag: latency and ATE per method">',
            f'<rect width="{width}" height="{height}" fill="#fcfcfb"/>',
            '<text x="16" y="24" font-size="15" font-weight="600" fill="#0b0b0b">Benchmark on the Gazebo bag</text>',
            '<text x="16" y="42" font-size="12" fill="#52514e">ros2 bag play at 1x, the same map and initial pose. '
            'Median over the runs.</text>']
    with open(path, "w") as handle:
        handle.write("\n".join(head + out + ["</svg>"]) + "\n")


def read_json_dict(path):
    with open(path) as handle:
        data = json.load(handle)
    if not isinstance(data, dict):
        raise ValueError(f"{os.path.basename(path)} is not a JSON object")
    return data


def safe_run(run_dir, gt, settle_s, stamp_tol_ns, expect=None, method=None):
    """run_metrics, or a run with outcome "error" when the run is missing or incomplete, its files are
    unreadable, or its map_ref.json does not agree with the map.json of the variant (expect)."""
    if not os.path.isfile(os.path.join(run_dir, "resources.json")):
        return {"outcome": "error", "error": "run missing or without resources.json"}
    if expect is not None:
        try:
            ref = read_json_dict(os.path.join(run_dir, "map_ref.json"))
            wrong = [k for k in MAP_KEYS if not ref.get(k) or ref.get(k) != expect.get(k)]
            if ref.get("gt_sha256") != expect.get("gt_sha256"):  # both None without per-variant references
                wrong.append("gt_sha256")
        except (OSError, ValueError) as error:
            return {"outcome": "error", "error": f"map_ref.json: {error}"}
        if wrong:
            return {"outcome": "error", "error": "map_ref.json disagrees with map.json: " + ", ".join(wrong)}
    try:
        return run_metrics(run_dir, gt, settle_s, stamp_tol_ns, method)
    except Exception as error:  # a missing or malformed file of the run
        return {"outcome": "error", "error": f"{type(error).__name__}: {error}"}


def list_dirs(path, prefix=""):
    return sorted(d for d in os.listdir(path) if d.startswith(prefix) and os.path.isdir(os.path.join(path, d)))


def method_dirs(path):
    """The method directories of a bench or of a map variant: a known method, or anything with run<k> in it
    (so that the "map" directory of a variant and "bag" are not methods, an empty known method is an error)."""
    return [d for d in list_dirs(path) if d in ORDER or list_dirs(os.path.join(path, d), "run")]


def expected_from_host(bench):
    """The runs, methods and variants that the benchmark was started with (bench/host.json, "runs", "methods",
    "variants"); an empty dict for the keys that were not recorded."""
    try:
        host = read_json_dict(os.path.join(bench, "host.json"))
    except (OSError, ValueError):
        return {}
    out = {}
    if isinstance(host.get("runs"), int) and not isinstance(host["runs"], bool) and host["runs"] > 0:
        out["runs"] = [f"run{k}" for k in range(1, host["runs"] + 1)]
    for key in ("methods", "variants", "init_offsets"):
        if isinstance(host.get(key), list) and all(isinstance(x, str) for x in host[key]):
            out[key] = host[key]
    return out


def load_records(bench):
    """host.json and its "loads" as [(variant, method, run name, 1 minute load before, started)]. The records are
    None when host.json, the list or an entry is missing or malformed: then nothing is known, not "no problem"."""
    try:
        host = read_json_dict(os.path.join(bench, "host.json"))
    except (OSError, ValueError):
        return {}, None
    try:
        records = []
        for e in host["loads"]:
            if e.get("status") not in (None, NOT_RUN) or not isinstance(e["method"], str) or not isinstance(e["variant"], (str, type(None))):
                raise ValueError("load record")
            records.append((e["variant"], e["method"], f"run{e['run']}", float(e["before"][0]), e.get("status") is None))
    except (KeyError, TypeError, ValueError, IndexError, AttributeError):
        return host, None
    return host, records


def not_started(records):
    """The runs that were not started for load at the first attempt and again at the end. A single entry is not
    enough: that run may have been started again and failed, and a failed run has no load record."""
    skipped = [r[:3] for r in records or [] if not r[4]]
    return {key for key in skipped if skipped.count(key) >= 2}


def merged(*lists):
    return list(dict.fromkeys(x for lst in lists for x in lst))


def method_key(m):
    return (ORDER.index(m) if m in ORDER else len(ORDER), m)


def check_same_clouds(runs):
    """All runs of a bench play one bag: their cloud stamps must be equal. The reference is the longest set
    (a recorder that stopped early has fewer), the differing runs become errors."""
    ok = [r for r in runs if "cloud_stamps_sha" in r]
    if not ok:
        return
    ref = max(ok, key=lambda r: r["num_clouds"])
    for r in ok:
        if r["cloud_stamps_sha"] != ref["cloud_stamps_sha"]:
            n = r["num_clouds"]
            r.clear()
            r.update(outcome="error", error=f"cloud stamps differ from the other runs ({n} clouds, longest {ref['num_clouds']})")


def variant_gt(base, map_json, gt):
    """The reference of a variant: base/traj_gt.txt with the sha256 of map.json, gt when neither is there. Never gt
    for a variant that should have its own reference."""
    path = os.path.join(base, "traj_gt.txt")
    sha = map_json.get("gt_sha256")
    if not os.path.isfile(path):
        if sha:
            raise ValueError("traj_gt.txt is missing, map.json has its gt_sha256")
        return gt
    with open(path, "rb") as handle:
        found = hashlib.sha256(handle.read()).hexdigest()
    if found != sha:
        raise ValueError("traj_gt.txt disagrees with gt_sha256 of map.json")
    return evaluate.read_tum(path, "ground truth")


def reference_info(map_json, runs):
    """The reference and the map size of a variant, and per method the tiles used per frame (over the runs: samples,
    min, median of the medians, max) and the number of runs with the tile count warning."""
    info = {k: map_json[k] for k in REFERENCE_KEYS if k in map_json}
    for m, of_method in runs.items():
        tiles = [x["tiles"] for x in of_method if isinstance(x.get("tiles"), dict)]
        warned = [x["tile_warning"] for x in of_method if "tile_warning" in x]
        if tiles or warned:
            info.setdefault("tiles", {})[m] = {
                "runs": len(of_method), "runs_with_tiles": len(tiles), "runs_with_warning": sum(warned),
                "warning_known": len(warned), **({"samples": sum(t["samples"] for t in tiles), "min": min(t["min"] for t in tiles),
                "median": float(np.median([t["median"] for t in tiles])), "max": max(t["max"] for t in tiles)} if tiles else {})}
    return info


def reference_text(v, info):
    """The lines of a variant under the table."""
    if not info:
        return ""
    known = {k: "unknown" if info.get(k) is None else info[k] for k in ("submaps", "points")}
    text = f"Map {v}: reference in the {info.get('frame')} frame, {known['submaps']} submaps, {known['points']} points\n"
    for m, t in info.get("tiles", {}).items():
        used = f"{t['min']} to {t['max']}, median {t['median']:g} ({t['samples']} samples)" if "samples" in t else "unknown"
        text += (f"Map {v}, {m}: tiles used per frame {used}, {t['runs_with_tiles']} of {t['runs']} runs; tile count "
                 f"warning in {t['runs_with_warning']} of {t['warning_known']} runs\n")
    return text


def shifted_control(run_dir, gt, settle_s, stamp_tol_ns):
    """glim's run on the control against the ground truth shifted by 0.5 m and 2 m: must be inaccurate and diverged."""
    try:
        clouds = [int(r["stamp_ns"]) for r in read_csv(os.path.join(run_dir, "clouds.csv"))]
        rows = read_csv(os.path.join(run_dir, "poses.csv"))
        got = {d: classify(clouds, rows, gt_arrays(gt), settle_s, stamp_tol_ns, shift=(d, 0.0, 0.0))["outcome"]
               for d in (0.5, 2.0)}
    except Exception as error:
        return {"ok": False, "error": str(error)}
    return {"ok": got == {0.5: "inaccurate", 2.0: "diverged"}, "outcome_shift_0.5m": got[0.5], "outcome_shift_2m": got[2.0]}


def session_check(cells, host, records, control="same"):
    """(reasons why the session is invalid, what can not be judged); the rule is in docs/benchmark.md, "Session
    validity". cells: {(variant, method): {run: metrics}} without the runs that were never started. host, records:
    load_records. control: the map whose cells must pass. A session without the records (old result files) is never called valid."""
    reasons, unknown = [], []
    same = {m: runs for (v, m), runs in cells.items() if v == control}
    if not same:
        reasons.append(f'no "{control}" runs')
    for method, runs in sorted(same.items()):
        reasons += [f"{control}/{method}/{name}: {r.get('outcome')}" for name, r in sorted(runs.items())
                    if r.get("outcome") not in ("pass", "incomplete")]
        if len(runs) < MIN_RUNS:
            reasons.append(f"{control}/{method}: {len(runs)} runs, fewer than {MIN_RUNS}")
    if host.get("foreign_containers"):
        reasons.append(f"foreign containers: {host['foreign_containers']}")
    elif "expected_containers" not in host:
        unknown.append("containers: host.json has no record of the check")
    limit = host.get("load_limit")
    if records is None or not is_number(limit):
        unknown.append("load and runs not started: host.json has no usable loads and load_limit")
        return reasons, unknown
    skipped = {r[:3] for r in records if not r[4]}
    most = MAX_NOT_STARTED_SDF if control == "sdf" else MAX_NOT_STARTED
    if len(skipped) > most:
        reasons.append(f"{len(skipped)} runs not started for load at the first attempt, more than {most}")
    before = {r[:3]: r[3] for r in records if r[4]}
    for (v, m), runs in cells.items():
        for name, r in runs.items():
            if r.get("outcome") == "error":  # reported as an error, a failed run has no load record
                continue
            if (v, m, name) not in before:
                unknown.append(f"load before {v}/{m}/{name}: no record")
            elif not before[(v, m, name)] < limit:
                reasons.append(f"{v}/{m}/{name}: load {before[(v, m, name)]} before the run, not below {limit}")
    return reasons, unknown


def maps_table(cells, variants, methods, ndt_as=None):
    """One row per map and method: outcome counts, tracked share (min), time to failure (min), ATE max (max);
    ATE RMSE and RPE only for a cell where every run kept tracking. ndt_as: {map: the map of its NDT runs}, the
    cells that are not run."""
    header = ["Map", "Method", "Runs", "Outcomes", "Tracked share (min)", "Time to failure [s]", "ATE max [mm]",
              "ATE trans RMSE [mm]", "ATE rot RMSE [deg]", "RPE trans RMSE [mm/m]", "RPE rot RMSE [deg/m]"]
    summaries = {key: summarize(list(runs.values())) for key, runs in cells.items()}
    extra = input_columns(summaries.values())
    header += [title for _, title, _ in extra]
    lines = ["| " + " | ".join(header) + " |", "|" + "---|" * len(header)]
    for v in variants:
        for m in methods:
            if (v, m) not in cells:
                row = [v, LABELS.get(m, m), "0", f"not run: as {(ndt_as or {}).get(v)}"]
                lines.append("| " + " | ".join(row + ["-"] * (len(header) - len(row))) + " |")
                continue
            summary = summaries[(v, m)]
            share, ttf, ate_max = summary.get("tracked_share", {}), summary.get("time_to_failure_s", {}), summary.get("ate_trans_max_mm", {})
            row = [v, LABELS.get(m, m), runs_cell(len(cells[(v, m)])), outcomes_cell(summary),
                   f"{share['min']:.3f}" if "min" in share and share["valid"] == share["runs"] else "n/a",
                   f"{ttf['min']:.1f}" if "min" in ttf else "-",
                   f"{ate_max['max']:.1f}" if "max" in ate_max and tracked_cell(summary) else "n/a"]
            row += [cell_for(summary, key, fmt) for key, fmt in (("ate_trans_rmse_mm", "{:.1f}"), ("ate_rot_rmse_deg", "{:.3f}"),
                                     ("rpe_trans_rmse_mm", "{:.1f}"), ("rpe_rot_rmse_deg", "{:.3f}"))]
            row += [cell_for(summary, key, fmt) for key, _, fmt in extra]
            lines.append("| " + " | ".join(row) + " |")
    return "\n".join(lines) + "\n"


def session_text(reasons, unknown, errors, skipped):
    text = ("\nSession: INVALID (load or harness), nothing is concluded:\n" if reasons else
            "\nSession: CANNOT BE JUDGED, nothing is concluded:\n" if unknown else
            "\nSession: NOT COMPLETE, only the cells without an error are read:\n" if errors else "\nSession: valid\n")
    text += "".join(f"- {x}\n" for x in reasons) + "".join(f"- cannot be judged: {x}\n" for x in unknown)
    text += f"- not complete: error runs: {len(errors)} (below)\n" if errors else ""
    return text + "".join(f"Not started (load), missing: {x}\n" for x in skipped)


def main_maps(args, gt):
    root = os.path.join(args.bench, "maps")
    if not os.path.isdir(root):
        print(f"compare_methods: no {root}", file=sys.stderr)
        return 2
    tol = int(args.stamp_tol * 1e9)
    host = expected_from_host(args.bench)
    variants = sorted(merged(list_dirs(root), host.get("variants", [])))
    control_map = "sdf" if "sdf" in variants and "same" not in variants else "same"
    variants.sort(key=lambda v: (v != control_map, v))
    methods = sorted(merged(host.get("methods", []), *(method_dirs(os.path.join(root, v)) for v in variants if os.path.isdir(os.path.join(root, v)))), key=method_key)
    run_names = sorted(merged(host.get("runs", []), *(list_dirs(os.path.join(root, v, m), "run") for v in variants for m in methods
                                                      if os.path.isdir(os.path.join(root, v, m)))), key=lambda r: (len(r), r))
    if not methods or not run_names:
        print(f"compare_methods: no runs in {root}", file=sys.stderr)
        return 2
    record_host, records = load_records(args.bench)
    missing = {key for key in not_started(records)
               if not os.path.isfile(os.path.join(root, str(key[0]), key[1], key[2], "resources.json"))}
    cells, map_json, gts, ndt_as = {}, {}, {}, {}
    for v in variants:
        try:
            map_json[v] = read_json_dict(os.path.join(root, v, "map.json"))
            if map_json[v].get("variant") != v or not map_json[v].get("export_sha256") or not map_json[v].get("map_tree_sha256"):
                raise ValueError("keys variant, export_sha256, map_tree_sha256 missing or wrong")
            gts[v] = variant_gt(os.path.join(root, v), map_json[v], gt)
            if map_json[v].get("ndt_as"):
                if map_json[v]["ndt_as"] not in variants:
                    raise ValueError(f"ndt_as {map_json[v]['ndt_as']} is not a map of the session")
                ndt_as[v] = map_json[v]["ndt_as"]
        except (OSError, ValueError) as error:
            map_json[v] = {"error": f"map.json: {error}"}
        for m in methods:
            if v in ndt_as and m.startswith("lidarloc"):  # the same cloud as on that map, not run
                if os.path.isdir(os.path.join(root, v, m)):
                    cells[(v, m)] = {r: {"outcome": "error", "error": f"a run that must not be there (as {ndt_as[v]})"}
                                     for r in list_dirs(os.path.join(root, v, m), "run")}
                continue
            cells[(v, m)] = {}
            for r in run_names:
                if (v, m, r) in missing:
                    continue
                if "error" in map_json[v]:
                    cells[(v, m)][r] = {"outcome": "error", "error": map_json[v]["error"]}
                else:
                    cells[(v, m)][r] = safe_run(os.path.join(root, v, m, r), gts[v], args.settle, tol, map_json[v], m)
    check_same_clouds([x for runs in cells.values() for x in runs.values()])
    reasons, unknown = session_check(cells, record_host, records, control_map)
    glim_same = [r for r, x in cells.get((control_map, "glim"), {}).items() if x["outcome"] == "pass"]
    if glim_same:  # the first run that passed: an incomplete run on the control does not void the session
        control = shifted_control(os.path.join(root, control_map, "glim", glim_same[0]), gts[control_map], args.settle, tol)
    else:  # an error shows as an error; without a passing run the control says nothing, it has not failed
        control = {"ok": None, "error": f'no passing glim run on "{control_map}": control not evaluated'}
        if not any(x["outcome"] == "error" for x in cells.get((control_map, "glim"), {}).values()):
            unknown.append(control["error"])
    unknown += [f"{key}: not recorded in host.json" for key in ("runs", "methods", "variants") if key not in host]
    errors = [f"{v}/{m}/{r}: {x['error']}" for (v, m), runs in cells.items() for r, x in runs.items() if x["outcome"] == "error"]
    report = {"settle_s": args.settle, "variants": variants, "methods": methods, "runs": run_names,
              "expected_recorded": sorted(host), "session_valid": False if reasons else None if unknown or errors else True,
              "session_invalid_reasons": reasons, "session_not_judged": unknown, "not_started": sorted("/".join(map(str, x)) for x in missing),
              "shifted_control": control, "errors": errors,
              "cells": {f"{v}/{m}": {"runs": runs, "summary": summarize(list(runs.values()))} for (v, m), runs in cells.items()}}
    info = {v: reference_info(map_json[v], {m: list(cells[(v, m)].values()) for m in methods if (v, m) in cells}) for v in variants}
    if any(info.values()):  # only with per-variant references: else the report is as it was
        report["control"] = control_map
        report["maps"] = info
    with open(os.path.join(args.bench, "benchmark_maps.json"), "w") as handle:
        json.dump(report, handle, indent=2)
        handle.write("\n")
    text = maps_table(cells, variants, methods, ndt_as)
    text += "".join(reference_text(v, info[v]) for v in variants)
    text += session_text(reasons, unknown, errors, report["not_started"])
    text += f"Shifted control (glim, {control_map}): {'ok' if control['ok'] else 'FAILED' if control['ok'] is False else 'not evaluated'} {json.dumps({k: x for k, x in control.items() if k != 'ok'})}\n"
    text += expected_note(host, ("runs", "methods", "variants"))
    text += "".join(f"ERROR {x}\n" for x in errors)
    with open(os.path.join(args.bench, "benchmark_maps.md"), "w") as handle:
        handle.write(text)
    sys.stdout.write(text)
    if errors or control["ok"] is False:
        return 1
    return 3 if reasons or unknown else 0


def recovery(clouds, pose_rows, gt_a, stamp_tol_ns, node_exited=False, shift=(0.0, 0.0, 0.0)):
    """How a run from a wrong initial pose ended (see the module docstring). Unlike classify, every pose from the first
    cloud on is judged, without a settle time: the correction of the pose is what is measured."""
    stamps = sorted(set(clouds))
    answered, judged = {}, []
    for stamp, v in parse_poses(pose_rows):
        err = pose_errors(stamp, v, gt_a, np.asarray(shift, dtype=float))
        best = min(stamps, key=lambda s: abs(s - stamp))
        if abs(best - stamp) <= stamp_tol_ns:
            if err is None:
                return {"recovery": "error", "error": "a pose of a cloud without ground truth"}
            answered[best] = True
        if err is not None and stamp >= stamps[0] - 1000:
            judged.append((stamp, err))
    judged.sort(key=lambda x: x[0])
    result = {"settled_at_s": None, "final_error_m": None, "final_error_deg": None, "last_bad_s": None,
              "bad_after_25s": None}
    if len(answered) < 2:
        return {**result, "recovery": "no_pose"}
    if np.isfinite(judged[-1][1]).all():
        result.update(final_error_m=judged[-1][1][0], final_error_deg=judged[-1][1][1])
    bad = [s for s, (t, r) in judged if not (t <= PASS_M and r <= PASS_DEG)]
    last_bad = max(bad, default=None)
    result["bad_after_25s"] = sum((s - stamps[0]) * 1e-9 > RECOVER_S for s in bad)  # report only, no outcome uses it
    if bad:
        result["last_bad_s"] = (last_bad - stamps[0]) * 1e-9
    settled = next((s for s, _ in judged if last_bad is None or s > last_bad), None)
    if settled is not None:
        result["settled_at_s"] = (settled - stamps[0]) * 1e-9
    after = [s for s in stamps if settled is not None and s >= settled - stamp_tol_ns]
    if node_exited or (stamps[-1] - max(answered)) * 1e-9 > STOP_GAP_S:
        result["recovery"] = "stopped"
    elif settled is None or result["settled_at_s"] > RECOVER_S:
        result["recovery"] = "wrong"
    elif sum(s in answered for s in after) < MIN_POSE_SHARE * len(after):
        result["recovery"] = "incomplete"
    else:
        result["recovery"] = "recovered"
    return result


def offset_run(run_dir, gt, gt_row, case, settle_s, stamp_tol_ns, method):
    """safe_run with the recovery; a run that was not given the initial pose of its case is an error."""
    result = safe_run(run_dir, gt, settle_s, stamp_tol_ns, method=method)
    if result["outcome"] != "error":
        problem = bench_init.check_ref(run_dir, case, gt_row)
        if problem:
            result = {"outcome": "error", "error": problem}
    if result["outcome"] != "error":
        resources = read_json_dict(os.path.join(run_dir, "resources.json"))
        exited = bool(resources.get("node_exited")) or ("vm_hwm_kb" in resources and resources["vm_hwm_kb"] is None)
        result.update(recovery([int(r["stamp_ns"]) for r in read_csv(os.path.join(run_dir, "clouds.csv"))],
                               read_csv(os.path.join(run_dir, "poses.csv")), gt_arrays(gt), stamp_tol_ns, exited))
        if result["recovery"] == "error":
            result["outcome"] = "error"
    return {**result, "recovery": "error"} if result["outcome"] == "error" else result


def offsets_table(cells, cases, methods):
    """One row per case and method: the counts of the recovery, then the settle time of the recovered runs only, the
    last bad pose of each wrong run, or none (with its bad poses after 25 s), the largest final error and the smallest tracked share
    of all runs."""
    header = ["Initial offset", "Method", "Runs", "Recovery", "Settled at [s]", "Wrong runs: last bad pose [s] (bad after 25 s)", "Final error, max [m]", "Tracked share (min)"]
    lines = ["| " + " | ".join(header) + " |", "|" + "---|" * len(header)]
    for case, m in ((c, m) for c in cases for m in methods):
        runs = list(cells[(case, m)].values())
        counts = {o: sum(x["recovery"] == o for x in runs) for o in RECOVERIES}
        settled = summarize([{"s": x["settled_at_s"] if x["recovery"] == "recovered" else None} for x in runs]).get("s")
        wrong = ", ".join(f"{'none' if x['last_bad_s'] is None else format(x['last_bad_s'], '.1f')} ({x['bad_after_25s']})" for x in runs if x["recovery"] == "wrong")
        final, share = ([x[k] for x in runs if x.get(k) is not None] for k in ("final_error_m", "tracked_share"))
        row = [case, LABELS.get(m, m), runs_cell(len(runs)), counts_text({o: n for o, n in counts.items() if n}),
               cell(settled, "{:.1f}"), wrong or "-", f"{max(final):.2f}" if final and len(final) == len(runs) else "n/a",
               f"{min(share):.3f}" if share and len(share) == len(runs) else "n/a"]
        lines.append("| " + " | ".join(row) + " |")
    return "\n".join(lines) + "\n"


def main_offsets(args, gt):
    root = os.path.join(args.bench, "offsets")
    tol = int(args.stamp_tol * 1e9)
    host = expected_from_host(args.bench)
    cases = merged(host.get("init_offsets", []), list_dirs(root) if os.path.isdir(root) else [])
    unlisted = [c for c in cases if c not in bench_init.CASES or c not in host.get("init_offsets", cases)]
    if unlisted or not cases:
        print(f"compare_methods: no runs in {root}, or not of this session: {unlisted}", file=sys.stderr)
        return 2
    cases.sort(key=list(bench_init.CASES).index)
    found = {c: os.path.join(root, c) for c in cases if os.path.isdir(os.path.join(root, c))}
    methods = sorted(merged(host.get("methods", []), *(method_dirs(p) for p in found.values())), key=method_key)
    run_names = sorted(merged(host.get("runs", []), *(list_dirs(os.path.join(p, m), "run") for p in found.values() for m in methods
                                                      if os.path.isdir(os.path.join(p, m)))), key=lambda r: (len(r), r))
    with open(args.gt) as handle:
        gt_row = next(line for line in handle if line.strip() and not line.startswith("#")).split()[1:8]
    record_host, records = load_records(args.bench)
    missing = {key for key in not_started(records)
               if not os.path.isfile(os.path.join(root, str(key[0]), key[1], key[2], "resources.json"))}
    cells = {(c, m): {r: offset_run(os.path.join(root, c, m, r), gt, gt_row, c, args.settle, tol, m) for r in run_names
                      if (c, m, r) not in missing} for c in cases for m in methods}
    check_same_clouds([x for runs in cells.values() for x in runs.values()])
    for x in (x for runs in cells.values() for x in runs.values()):
        x.setdefault("recovery", "error")  # check_same_clouds made it an error
    reasons, unknown = session_check(cells, record_host, records, "exact")
    control = {"ok": None, "error": 'no passing glim run on "exact": control not evaluated'}
    passed = [r for r, x in cells.get(("exact", "glim"), {}).items() if x["outcome"] == "pass"]
    if passed:
        run_dir = os.path.join(root, "exact", "glim", passed[0])
        control = shifted_control(run_dir, gt, args.settle, tol)
        shifted = recovery([int(r["stamp_ns"]) for r in read_csv(os.path.join(run_dir, "clouds.csv"))],
                           read_csv(os.path.join(run_dir, "poses.csv")), gt_arrays(gt), tol, shift=(0.5, 0.0, 0.0))["recovery"]
        control.update(ok=control["ok"] and shifted == "wrong", recovery_shift_0p5m=shifted)
    elif not any(x["outcome"] == "error" for x in cells.get(("exact", "glim"), {}).values()):
        unknown.append(control["error"])
    unknown += [f"{key}: not recorded in host.json" for key in ("runs", "methods", "init_offsets") if key not in host]
    errors = [f"{c}/{m}/{r}: {x['error']}" for (c, m), runs in cells.items() for r, x in runs.items() if x["outcome"] == "error"]
    report = {"settle_s": args.settle, "recover_s": RECOVER_S, "init_offsets": {c: bench_init.CASES[c] for c in cases},
              "methods": methods, "runs": run_names, "session_valid": False if reasons else None if unknown or errors else True,
              "session_invalid_reasons": reasons, "session_not_judged": unknown,
              "not_started": sorted("/".join(map(str, x)) for x in missing), "shifted_control": control, "errors": errors,
              "cells": {f"{c}/{m}": {"runs": runs, "summary": summarize(list(runs.values()))} for (c, m), runs in cells.items()}}
    with open(os.path.join(args.bench, "benchmark_offsets.json"), "w") as handle:
        json.dump(report, handle, indent=2)
        handle.write("\n")
    text = offsets_table(cells, cases, methods) + session_text(reasons, unknown, errors, report["not_started"])
    state = {True: "ok", False: "FAILED", None: "not evaluated"}[control["ok"]]
    text += f"Shifted control (glim, exact): {state} {json.dumps({k: x for k, x in control.items() if k != 'ok'})}\n"
    text += "".join(f"ERROR {x}\n" for x in errors)
    with open(os.path.join(args.bench, "benchmark_offsets.md"), "w") as handle:
        handle.write(text)
    sys.stdout.write(text)
    if errors or control["ok"] is False:
        return 1
    return 3 if reasons or unknown else 0


def expected_note(host, keys):
    missing = [k for k in keys if k not in host]
    return f"\nExpected {', '.join(missing)} not recorded in host.json: the ones found were used.\n" if missing else ""


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--bench", required=True)
    parser.add_argument("--gt", required=True, help="ground truth (TUM, T_world_imu)")
    parser.add_argument("--settle", type=float, default=2.0, help="seconds after the first cloud excluded (default 2)")
    parser.add_argument("--stamp-tol", type=float, default=1e-3, help="pose to cloud stamp tolerance [s] (default 0.001)")
    parser.add_argument("--svg", help="also write a bar chart of latency and ATE")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--offsets", action="store_true", help="read <bench>/offsets/<case>/<method>/run<k> and write one table")
    mode.add_argument("--maps", action="store_true", help="read <bench>/maps/<variant>/<method>/run<k> and write one table")
    args = parser.parse_args(argv)

    stale = [os.path.join(args.bench, n) for n in ("benchmark.json", "benchmark.md", "benchmark_maps.json", "benchmark_maps.md",
                                                    "benchmark_offsets.json", "benchmark_offsets.md")]
    for path in stale + ([args.svg] if args.svg else []):  # a failed compare must not leave an old result
        if os.path.isfile(path):
            os.remove(path)
    gt = evaluate.read_tum(args.gt, "ground truth")
    other = [n for n in (["maps"] + ORDER if args.offsets else ["offsets"]) if os.path.isdir(os.path.join(args.bench, n))]
    if other:
        print(f"compare_methods: runs with and without an initial offset in one bench ({', '.join(other)})", file=sys.stderr)
        return 2
    if args.offsets:
        return main_offsets(args, gt)
    if args.maps:
        return main_maps(args, gt)
    tol = int(args.stamp_tol * 1e9)
    host = expected_from_host(args.bench)
    found = [m for m in method_dirs(args.bench) if m not in ("bag", "maps")]
    methods = sorted(merged(host.get("methods", []), found), key=method_key)
    run_names = sorted(merged(host.get("runs", []), *(list_dirs(os.path.join(args.bench, m), "run") for m in found)), key=lambda r: (len(r), r))
    if not methods or not run_names:
        print(f"compare_methods: no runs in {args.bench}", file=sys.stderr)
        return 2
    report = {"settle_s": args.settle, "stamp_tol_s": args.stamp_tol, "alignment": "none", "methods": {},
              "expected_recorded": sorted(host)}
    missing = {key for key in not_started(load_records(args.bench)[1])
               if not os.path.isfile(os.path.join(args.bench, key[1], key[2], "resources.json"))}
    runs_of = {m: {r: safe_run(os.path.join(args.bench, m, r), gt, args.settle, tol, method=m) for r in run_names
                   if (None, m, r) not in missing} for m in methods}
    check_same_clouds([x for runs in runs_of.values() for x in runs.values()])
    summaries, num_runs = {}, {}
    for method, runs in runs_of.items():
        summaries[method] = summarize(list(runs.values()))
        num_runs[method] = len(runs)
        report["methods"][method] = {"label": LABELS.get(method, method), "runs": runs, "summary": summaries[method]}
    with open(os.path.join(args.bench, "benchmark.json"), "w") as handle:
        json.dump(report, handle, indent=2)
        handle.write("\n")
    table = format_table(summaries, num_runs) + expected_note(host, ("runs", "methods"))
    with open(os.path.join(args.bench, "benchmark.md"), "w") as handle:
        handle.write(table)
    if args.svg:
        plot_svg(summaries, args.svg)
    sys.stdout.write(table)
    errors = [f"{m}/{r}: {x['error']}" for m, runs in runs_of.items() for r, x in runs.items() if x["outcome"] == "error"]
    for line in errors:
        print(f"ERROR {line}")
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
