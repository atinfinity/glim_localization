#!/usr/bin/env python3
"""Scenario suites on one finished sim_eval.sh recording (docs/sim_eval.md, "Scenarios"; issue 9, Step 2).

Runs inside the development container, through scripts/sim_scenarios.sh. Nothing is re-recorded: every
case replays the dataset of the recording with its map and config, so the cases of one suite compare with
each other (the sensor noise differs between recordings, docs/sim_eval.md, "Determinism"). Every result
stores the hashes of the dataset, the map and the config.

Suites:
  offsets        the initial pose offset sweep: translation along x and y, yaw, z and roll, and the cross of
                 translation and yaw, with the yaw search off, then the yaw search on. Each case replays
                 the first 25 s (--end 25) and passes when the replay exits 0 and evaluate.py meets
                 --settle 3 --max-trans 0.1 --max-rot-deg 1.
  boundary_full  the 12 cases around the boundary of x, y, yaw+, z+, z- and roll found by `offsets` (the last
                 passing and the first failing offset of each), replayed over the whole recording,
                 to see whether the 25 s window hid a later wrong pose. Needs the results of `offsets`.
  mapchange      the same recording against changed maps (sim/scripts/mapchange.py, which has its pass conditions;
                 the variant maps come from sim/scripts/world_variant.py build).

Pass conditions of `offsets` (the suite exits 1 otherwise):
  - the exact pose passes with a maximum error below 0.05 m;
  - on every series (x, y, yaw+, yaw-, z+, z-, roll) the smallest offset passes and the largest does not, else the
    grid does not reach the boundary. Only the outcomes pass, inaccurate and lost count; a crash (any other exit
    code), low_tracking, a failed evaluation (no measured ATE) or a replay with fewer frames than the dataset has
    up to --end is a failure of the suite and never satisfies a boundary;
  - the negative control is "inaccurate" with a measured ATE max above 0.1 m: the exact pose result evaluated
    against a ground truth shifted by 0.5 m. It runs every time.
The report lists per series the largest offset below which all cases pass, every non-monotone case (a pass
beyond a failure of a smaller offset) and every wrong convergence (replay exit 0 but outside the limits)
by name. The cases with the yaw search on are reported only.

Outputs: <out>/scenarios/<suite>/results.json, results.md and runs/<case> (kept). Exit codes: 0 ok,
1 a pass condition failed, 2 bad arguments or a setup error.
"""
import argparse
import concurrent.futures
import csv
import hashlib
import json
import math
import os
import platform
import re
import shutil
import subprocess
import sys
import traceback

import numpy as np
from scipy.spatial.transform import Rotation

SCRIPTS = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))), "scripts")
sys.path.insert(0, SCRIPTS)
import replay_robustness as rr  # noqa: E402  (classify, run_logged, py and the case timeout; not modified)

END_S = 25.0  # the pose is decided in the 2 s hold and the first slalom
SETTLE_S = 3.0
MAX_TRANS_M = 0.1
MAX_ROT_DEG = 1.0
EXACT_MAX_TRANS_M = 0.05  # the exact pose must beat this, a tighter limit than the case limit
CONTROL_SHIFT_M = 0.5  # the negative control shifts the ground truth by this much along x

TRANSLATIONS = (0.25, 0.5, 1.0, 1.5, 2.0, 3.0, 4.0, 6.0)
YAWS = (5.0, 10.0, 15.0, 20.0, 30.0)  # both signs
YAWS_ONE_SIGN = (45.0, 60.0, 90.0, 180.0)
CROSS_TRANSLATIONS = (0.5, 1.0, 2.0, 3.0)
CROSS_YAWS = (10.0, 20.0, 30.0, 45.0)
ZS = (0.2, 0.5, 1.0, 1.5, 2.0, 3.0, 4.0, 6.0, 10.0)  # upwards (z+); run 1 had 0.2, 0.5, 1.0 only
ZS_DOWN = (-0.5, -1.0, -2.0, -4.0)  # z-: the recorded poses start at z 1.0, so -2 and -4 put the pose under the ground
ROLLS = (2.0, 5.0, 10.0, 20.0, 30.0, 45.0, 60.0, 90.0, 180.0)  # run 1 had 2 and 5 only
SEARCH_YAWS = (30.0, 90.0, 180.0)
SEARCH_TRANSLATIONS = (0.0, 1.0, 2.0, 4.0)
SEARCH_BOUND_TRANSLATION = 4.0
SEARCH_BOUND = 2.5  # init_yaw_search_max_translation
SEARCH_RANGE_DEG = 180.0
SEARCH_STEP_DEG = 15.0

# The series of the report and the checks: a signed direction of an axis (yaw and z have two)
SERIES_AXIS = {"x": "x", "y": "y", "yaw+": "yaw", "yaw-": "yaw", "z+": "z", "z-": "z", "roll": "roll"}
SERIES = tuple(SERIES_AXIS)
# An outcome that says nothing about the localizer: a crash, a setup error, a timeout, a failed evaluation or a
# truncated replay. It fails the suite and never counts as a pass or as a failure of a boundary or the control.
NO_RESULT = ("error", "timeout", "evaluate_error", "low_tracking", "truncated")
AXIS_OUTCOMES = ("pass", "inaccurate", "lost")  # the only outcomes an axis case may have to count


def no_result(record):
    """True when the record carries no result of the localizer (see NO_RESULT): any exit code that is not the
    classified ones (exit2, exit-11, exit137, an unclassified exit1), a missing ATE behind pass or inaccurate."""
    outcome = record["outcome"]
    if outcome in NO_RESULT or outcome.startswith("exit"):
        return True
    return outcome in ("pass", "inaccurate") and record.get("ate_trans_max_m") is None


def usable_axis(record):
    return record["group"] == "axis" and not no_result(record) and record["outcome"] in AXIS_OUTCOMES


def control_ok(record):
    """The negative control: inaccurate, with a measured ATE above the case limit."""
    return (record is not None and record["outcome"] == "inaccurate" and record.get("ate_trans_max_m") is not None
            and record["ate_trans_max_m"] > MAX_TRANS_M)


def refine_outcome(outcome, ate_max, frames, expected_frames):
    """The outcome of rr.classify made safe for a replay that exited 0: fewer or more frames than the dataset has
    up to --end is "truncated"; no measured ATE behind pass or inaccurate (evaluate.py crashed or wrote nothing) is
    "evaluate_error". A LOST replay stops early on purpose and is not checked for the frame count."""
    if outcome in ("pass", "inaccurate"):
        if expected_frames is not None and frames != expected_frames:
            return "truncated"
        if ate_max is None:
            return "evaluate_error"
    return outcome


def expected_frames(stamps_ns, end_s):
    """The number of dataset frames a replay up to end_s (None: the whole dataset) has rows for."""
    if end_s is None:
        return len(stamps_ns)
    return sum(1 for t in stamps_ns if t <= round(end_s * 1e9))


def offset_pose(position, quat, dx=0.0, dy=0.0, dz=0.0, yaw_deg=0.0, roll_deg=0.0):
    """The ground truth pose moved by (dx, dy, dz) in the world frame and rotated about the world z axis
    (yaw) and the world x axis (roll): [x, y, z, qx, qy, qz, qw]."""
    rotation = Rotation.from_euler("z", yaw_deg, degrees=True) * Rotation.from_euler("x", roll_deg, degrees=True)
    rotation = rotation * Rotation.from_quat(quat)
    moved = np.asarray(position, dtype=float) + np.array([dx, dy, dz])
    return [*moved.tolist(), *rotation.as_quat().tolist()]


def _tag(value):
    text = f"{abs(value):g}".replace(".", "p")
    return ("m" if value < 0 else "") + text


def _case(group, name, series, offset, **fields):
    case = {
        "group": group, "name": name, "series": series, "axis": SERIES_AXIS.get(series),
        "offset": offset, "dx": 0.0, "dy": 0.0, "dz": 0.0, "yaw_deg": 0.0, "roll_deg": 0.0,
        "yaw_search": False, "max_translation": 0.0, "end_s": END_S,
    }
    case.update(fields)
    return case


def offset_cases():
    """The cases of the `offsets` suite, in report order (see the module docstring)."""
    cases = [_case("exact", "exact", None, 0.0)]
    for t in TRANSLATIONS:
        cases.append(_case("axis", f"x_{_tag(t)}", "x", t, dx=t))
    for t in TRANSLATIONS:
        cases.append(_case("axis", f"y_{_tag(t)}", "y", t, dy=t))
    for y in sorted([*YAWS, *(-v for v in YAWS)] + list(YAWS_ONE_SIGN), key=lambda v: (abs(v), v)):
        cases.append(_case("axis", f"yaw_{_tag(y)}", "yaw+" if y > 0 else "yaw-", y, yaw_deg=y))
    for z in ZS:
        cases.append(_case("axis", f"z_{_tag(z)}", "z+", z, dz=z))
    for z in ZS_DOWN:
        cases.append(_case("axis", f"z_{_tag(z)}", "z-", z, dz=z))
    for r in ROLLS:
        cases.append(_case("axis", f"roll_{_tag(r)}", "roll", r, roll_deg=r))
    for t in CROSS_TRANSLATIONS:
        for y in CROSS_YAWS:
            cases.append(_case("cross", f"cross_x{_tag(t)}_yaw{_tag(y)}", None, None, dx=t, yaw_deg=y))
    for y in SEARCH_YAWS:
        for t in SEARCH_TRANSLATIONS:
            cases.append(_case("search", f"search_x{_tag(t)}_yaw{_tag(y)}", None, None, dx=t, yaw_deg=y,
                               yaw_search=True))
    for y in SEARCH_YAWS:
        cases.append(_case("search", f"search_x{_tag(SEARCH_BOUND_TRANSLATION)}_yaw{_tag(y)}_mt{SEARCH_BOUND:g}", None,
                           None, dx=SEARCH_BOUND_TRANSLATION, yaw_deg=y, yaw_search=True,
                           max_translation=SEARCH_BOUND))
    return cases


# ---------------------------------------------------------------------------------------------------------
# Analysis (no replay needed)
# ---------------------------------------------------------------------------------------------------------

def _passes(record):
    return record["outcome"] == "pass"


def series_limits(records):
    """Per series of the axis cases: {limit, first_fail, non_monotone}, from the records sorted by offset size.

    limit is the largest offset below which every case passes (None when the smallest does not pass).
    first_fail is the smallest offset that does not pass. non_monotone lists the cases that pass beyond
    first_fail."""
    by_series = {}
    for r in records:
        if usable_axis(r):
            by_series.setdefault(r["series"], []).append(r)
    result = {}
    for series, rows in by_series.items():
        rows.sort(key=lambda r: abs(r["offset"]))
        limit = None
        first_fail = None
        non_monotone = []
        for r in rows:
            if first_fail is None:
                if _passes(r):
                    limit = abs(r["offset"])
                else:
                    first_fail = abs(r["offset"])
            elif _passes(r):
                non_monotone.append(r["name"])
        result[series] = {"limit": limit, "first_fail": first_fail, "non_monotone": non_monotone}
    return result


def analyze(records):
    """The checks of the module docstring over the records of an `offsets` run: (summary, failures)."""
    failures = []
    by_name = {r["name"]: r for r in records}
    for r in records:
        if no_result(r) or (r["group"] == "axis" and r["outcome"] not in AXIS_OUTCOMES):
            failures.append(f"{r['name']}: {r['outcome']}" + (f" ({r['error'].splitlines()[-1]})" if r.get("error") else ""))

    exact = by_name.get("exact")
    if exact is None or not _passes(exact) or not (exact["ate_trans_max_m"] is not None
                                                   and exact["ate_trans_max_m"] < EXACT_MAX_TRANS_M):
        shown = "missing" if exact is None else f"{exact['outcome']}, ATE max {exact['ate_trans_max_m']} m"
        failures.append(f"exact pose: expected a pass with ATE max below {EXACT_MAX_TRANS_M} m, got {shown}")

    axes = {}
    for series in SERIES:
        rows = [r for r in records if usable_axis(r) and r["series"] == series]
        if not rows:
            failures.append(f"series {series}: no result")
            continue
        sizes = sorted({abs(r["offset"]) for r in rows})
        smallest = [r for r in rows if abs(r["offset"]) == sizes[0]]
        largest = [r for r in rows if abs(r["offset"]) == sizes[-1]]
        smallest_ok = all(_passes(r) for r in smallest)
        largest_fails = not any(_passes(r) for r in largest)
        axes[series] = {"smallest": sizes[0], "largest": sizes[-1], "smallest_passes": smallest_ok,
                        "largest_fails": largest_fails}
        if not smallest_ok:
            failures.append(f"series {series}: grid does not reach the boundary (the smallest offset {sizes[0]:g} does not pass)")
        if not largest_fails:
            failures.append(f"series {series}: grid does not reach the boundary (the largest offset {sizes[-1]:g} passes)")

    control = by_name.get("negative_control")
    if not control_ok(control):
        shown = "missing" if control is None else f"{control['outcome']}, ATE max {control.get('ate_trans_max_m')} m"
        failures.append(f"negative control: the exact pose against a ground truth shifted by {CONTROL_SHIFT_M} m "
                        f"must be inaccurate with a measured ATE max above {MAX_TRANS_M} m, got {shown}")

    series = series_limits(records)
    summary = {
        "axes": axes,
        "series": series,
        "non_monotone": sorted(n for s in series.values() for n in s["non_monotone"]),
        "wrong_convergence": [r["name"] for r in records if r["outcome"] == "inaccurate" and r["name"] != "negative_control"],
    }
    return summary, failures


def boundary_cases(records, cases_by_name):
    """The 12 cases of `boundary_full`: per series x, y, yaw+, z+, z- and roll the last passing and the first
    failing offset. Raises ValueError when a series has no failure or no pass."""
    limits = series_limits(records)
    picked = []
    for series in ("x", "y", "yaw+", "z+", "z-", "roll"):
        info = limits.get(series)
        if info is None or info["limit"] is None or info["first_fail"] is None:
            raise ValueError(f"series {series} has no boundary in the results of offsets: {info}")
        for size in (info["limit"], info["first_fail"]):
            name = next(r["name"] for r in records if r["group"] == "axis" and r["series"] == series
                        and abs(r["offset"]) == size)
            picked.append(name)
    return [dict(cases_by_name[n], name=n + "_full", end_s=None, source=n) for n in picked]


# ---------------------------------------------------------------------------------------------------------
# Running
# ---------------------------------------------------------------------------------------------------------

def settled_at(stamps, errors, limit=MAX_TRANS_M):
    """The first stamp from which the error stays below limit to the end of the run; None when the last error is
    not below it (or there is no estimate)."""
    first = None
    for t, e in zip(stamps, errors):
        if e < limit:
            first = t if first is None else first
        else:
            first = None
    return first


def read_tum(path):
    rows = [line.split() for line in open(path) if line.strip() and not line.startswith("#")]
    values = np.array([[float(v) for v in row[:4]] for row in rows])
    return values[:, 0], values[:, 1:4]


def settle_and_final(traj, gt):
    """(settled_at_s, final error xyz = estimate minus truth at the last estimate) of one run, from the TUM files.
    Estimates pair with the nearest ground truth stamp within 10 ms; unpaired ones are skipped."""
    est_t, est_p = read_tum(traj)
    gt_t, gt_p = read_tum(gt)
    idx = np.clip(np.searchsorted(gt_t, est_t), 1, len(gt_t) - 1)
    idx = np.where(np.abs(gt_t[idx - 1] - est_t) < np.abs(gt_t[idx] - est_t), idx - 1, idx)
    ok = np.abs(gt_t[idx] - est_t) < 0.01
    if not ok.any():
        return None, None
    diff = est_p[ok] - gt_p[idx[ok]]
    errors = np.linalg.norm(diff, axis=1)
    return settled_at(est_t[ok], errors), [float(v) for v in diff[-1]]


def file_sha256(path):
    with open(path, "rb") as handle:
        return hashlib.sha256(handle.read()).hexdigest()


def code_commit():
    """The commit of the repository this script is in (None when git is not usable here, as in a
    container that mounts a git worktree; uncommitted changes are not recorded)."""
    try:
        out = subprocess.run(["git", "-C", os.path.dirname(os.path.abspath(__file__)), "rev-parse", "HEAD"],
                             capture_output=True, text=True, timeout=10)
        return out.stdout.strip() or None if out.returncode == 0 else None
    except (OSError, subprocess.SubprocessError):
        return None


def tree_sha256(path):
    """One digest over the relative names and contents of every file under path."""
    digest = hashlib.sha256()
    for root, dirs, files in os.walk(path):
        dirs.sort()
        for name in sorted(files):
            full = os.path.join(root, name)
            digest.update(os.path.relpath(full, path).encode() + b"\0")
            with open(full, "rb") as handle:
                for block in iter(lambda: handle.read(1 << 20), b""):
                    digest.update(block)
    return digest.hexdigest()


def set_config_values(text, values):
    """Set `"key": <value>` pairs of a JSON text in place (keeps the file's layout). Every key must exist once."""
    for key, value in values.items():
        rendered = json.dumps(value)
        new, n = re.subn(rf'("{re.escape(key)}"\s*:\s*)[^,\n}}]+', lambda m, v=rendered: m.group(1) + v, text)
        if n != 1:
            raise RuntimeError(f'"{key}" found {n} times in the odometry config (expected once)')
        text = new
    return text


def make_search_config(base, out, max_translation):
    """A copy of the recording's config with the yaw search on (range and step as designed)."""
    config = os.path.join(out, f"config_search_mt{max_translation:g}")
    shutil.rmtree(config, ignore_errors=True)
    shutil.copytree(base, config)
    path = os.path.join(config, "config_odometry_localization_cpu.json")
    with open(path) as handle:
        text = handle.read()
    text = set_config_values(text, {
        "init_yaw_search": True, "init_yaw_search_range_deg": SEARCH_RANGE_DEG,
        "init_yaw_search_step_deg": SEARCH_STEP_DEG, "init_yaw_search_max_translation": float(max_translation),
    })
    with open(path, "w") as handle:
        handle.write(text)
    return config


THREAD_KEY = re.compile(r'("[^"\n]*num_threads"\s*:\s*)(-?\d+)')
TIMING_COLUMNS = ("t_load_ms", "t_preprocess_ms", "t_odometry_ms")  # frames.csv columns that are wall-clock times
TIMING_SUMMARY = ("map_load_seconds", "odometry_setup_seconds", "wall_seconds")  # summary.json keys that are wall-clock times (init_search.seconds too)


def one_thread_config(base, dest):
    """Copy the config directory `base` to `dest` with every key whose name ends in `num_threads` set to 1 (layout kept).
    Returns the rewritten keys [{file, key, old}]. A run with 2 threads is not byte-deterministic, so the
    scenarios that compare against an exact baseline use this. It is an error if no key was rewritten or if one remains
    other than 1. Which thread setting causes the scatter is not isolated."""
    shutil.rmtree(dest, ignore_errors=True)
    shutil.copytree(base, dest)
    rewritten = []
    for name in sorted(os.listdir(dest)):
        path = os.path.join(dest, name)
        if not (name.endswith(".json") and os.path.isfile(path)):
            continue
        with open(path) as handle:
            text = handle.read()

        def sub(match, name=name):
            rewritten.append({"file": name, "key": re.search(r'"([^"]*)"', match.group(1)).group(1), "old": int(match.group(2))})
            return match.group(1) + "1"

        new = THREAD_KEY.sub(sub, text)
        if new != text:
            with open(path, "w") as handle:
                handle.write(new)
    if not rewritten:
        raise RuntimeError(f"no key ending in num_threads in {base}: the one-thread config would change nothing")
    for name in sorted(os.listdir(dest)):
        path = os.path.join(dest, name)
        if name.endswith(".json") and os.path.isfile(path):
            rest = [m.group(2) for m in THREAD_KEY.finditer(open(path).read()) if m.group(2) != "1"]
            if rest:
                raise RuntimeError(f"{name}: a num_threads value other than 1 remains")
    return rewritten


def _json_without(path, drop):
    data = json.load(open(path))
    for key in drop:
        node = data
        parts = key.split(".")
        for part in parts[:-1]:
            node = node.get(part, {}) if isinstance(node, dict) else {}
        if isinstance(node, dict):
            node.pop(parts[-1], None)
    return data


def compare_runs(a, b):
    """Differences between two replay output directories: [] if equal. traj_localization.txt bytes equal; frames.csv same
    header, rows and every column as text except TIMING_COLUMNS; summary.json equal except TIMING_SUMMARY and
    init_search.seconds. A missing file is a difference."""
    diffs = []
    for name in ("traj_localization.txt", "frames.csv", "summary.json"):
        for d in (a, b):
            if not os.path.isfile(os.path.join(d, name)):
                diffs.append(f"{name}: missing in {d}")
    if diffs:
        return diffs
    if open(os.path.join(a, "traj_localization.txt"), "rb").read() != open(os.path.join(b, "traj_localization.txt"), "rb").read():
        diffs.append("traj_localization.txt: bytes differ")
    with open(os.path.join(a, "frames.csv"), newline="") as fa, open(os.path.join(b, "frames.csv"), newline="") as fb:
        ra, rb = list(csv.reader(fa)), list(csv.reader(fb))
    if not ra or not rb or ra[0] != rb[0]:
        diffs.append("frames.csv: header differs")
    elif len(ra) != len(rb):
        diffs.append(f"frames.csv: {len(ra) - 1} rows against {len(rb) - 1}")
    else:
        skip = {i for i, c in enumerate(ra[0]) if c in TIMING_COLUMNS}
        for column, name in enumerate(ra[0]):
            if column in skip:
                continue
            n = sum(1 for x, y in zip(ra[1:], rb[1:]) if x[column] != y[column])
            if n:
                diffs.append(f"frames.csv: column {name} differs in {n} rows")
    sa = _json_without(os.path.join(a, "summary.json"), TIMING_SUMMARY + ("init_search.seconds",))
    sb = _json_without(os.path.join(b, "summary.json"), TIMING_SUMMARY + ("init_search.seconds",))
    if sa != sb:
        keys = sorted(k for k in set(sa) | set(sb) if sa.get(k) != sb.get(k))
        diffs.append(f"summary.json: differs in {', '.join(keys)}")
    return diffs


def compare_trees(a, b):
    """Relative paths of the files that differ (or exist on one side only) between two directories."""
    def files(root):
        return {os.path.relpath(os.path.join(d, f), root) for d, _, names in os.walk(root) for f in names}
    fa, fb = files(a), files(b)
    out = sorted(fa ^ fb)
    for rel in sorted(fa & fb):
        if file_sha256(os.path.join(a, rel)) != file_sha256(os.path.join(b, rel)):
            out.append(rel)
    return out


class BaselineError(RuntimeError):
    pass


def double_baseline(ctx, map_dir=None):
    """Replay the original dataset twice (cases base_a, base_b) with ctx["config"], ctx["replay"], the exact first pose and
    `map_dir` (default: the recording's compiled map, ctx["map"]); raises BaselineError if the two runs differ
    (compare_runs) or either has no result. Returns (record_a, record_b); the run directories are
    ctx["out"]/runs/base_a and base_b."""
    if map_dir is None:
        map_dir = ctx["map"]
    records = []
    for name in ("base_a", "base_b"):
        case = _case("baseline", name, None, None, end_s=None)
        records.append(run_case(case, dict(ctx, map=map_dir)))
    for r in records:
        if r["outcome"] not in ("pass", "inaccurate") or no_result(r):
            raise BaselineError(f"{r['name']}: {r['outcome']}")
    diffs = compare_runs(os.path.join(ctx["out"], "runs", "base_a"), os.path.join(ctx["out"], "runs", "base_b"))
    if diffs:
        raise BaselineError("baseline not deterministic: " + "; ".join(diffs))
    return records[0], records[1]


def first_gt_pose(data):
    with open(os.path.join(data, "traj_gt.txt")) as handle:
        row = next(line for line in handle if line.strip() and not line.startswith("#")).split()
    return [float(v) for v in row[1:4]], [float(v) for v in row[4:8]]


def run_case(case, ctx):
    """Replay and evaluate one case; returns the record. An exception becomes the outcome "error"."""
    record = {k: v for k, v in case.items()}
    record.update(replay_exit=None, eval_exit=None, timed_out=False, tracking_ratio=None, init_search=None,
                  init_search_rejected=None, mean_inlier_ratio=None, min_inlier_ratio=None, ate_trans_max_m=None,
                  ate_trans_rmse_m=None, ate_rot_max_deg=None, states=None,
                  settled_at_s=None, final_error_xyz=None, frames=None, expected_frames=None, passed=False, outcome="error", error=None)
    try:
        run_case_into(record, case, ctx)
    except Exception:  # noqa: BLE001 - one broken case must not lose the others
        record["error"] = traceback.format_exc(limit=3).strip()
        record["outcome"] = "error"
        record["passed"] = False
    return record


def evaluate(traj, frames, gt, dest, ctx, partial):
    cmd = rr.py(rr.EVALUATE, "--est", traj, "--gt", gt, "--frames", frames, "--out", dest,
                "--settle", str(SETTLE_S), "--max-trans", str(MAX_TRANS_M), "--max-rot-deg", str(MAX_ROT_DEG))
    if partial:
        cmd.append("--allow-incomplete")  # the numbers only; the case fails on the replay exit code
    return rr.run_logged(cmd, dest + ".eval.log", ctx["timeout"])


def run_case_into(record, case, ctx):
    dest = os.path.join(ctx["out"], "runs", case["name"])
    shutil.rmtree(dest, ignore_errors=True)
    os.makedirs(os.path.dirname(dest), exist_ok=True)
    position, quat = first_gt_pose(ctx["data"])
    pose = offset_pose(position, quat, case["dx"], case["dy"], case["dz"], case["yaw_deg"], case["roll_deg"])
    config = ctx["config_search"][case["max_translation"]] if case["yaw_search"] else ctx["config"]
    cmd = [ctx["replay"], "--data", ctx["data"], "--config", config, "--map", ctx["map"], "--out", dest]
    cmd += ["--init-pose", *(f"{v:.17g}" for v in pose)]
    if case["end_s"] is not None:
        cmd += ["--end", f"{case['end_s']:g}"]
    record["init_pose"] = pose
    replay_rc = rr.run_logged(cmd, dest + ".log", ctx["timeout"])
    record["replay_exit"] = replay_rc
    record["timed_out"] = replay_rc is None

    summary_path = os.path.join(dest, "summary.json")
    summary = json.load(open(summary_path)) if os.path.isfile(summary_path) else {}
    record["tracking_ratio"] = summary.get("tracking_ratio")
    search = summary.get("init_search")
    record["init_search"] = None if not search else {k: search[k] for k in ("result", "reason", "yaw_offset_deg", "score")}
    with open(dest + ".log", errors="replace") as log:
        log_lines = log.readlines()
    rejected = [line.strip() for line in log_lines if "initial pose search" in line and "rejected" in line]
    record["init_search_rejected"] = rejected[0] if rejected else None

    frames_path = os.path.join(dest, "frames.csv")
    ratios = []
    runs = []
    record["expected_frames"] = expected_frames(ctx["stamps_ns"], case["end_s"])
    if os.path.isfile(frames_path):
        with open(frames_path) as handle:
            rows = list(csv.DictReader(handle))
        record["frames"] = len(rows)
        ratios = [float(r["inlier_ratio"]) for r in rows if r["result"] == "estimated"]
        for r in rows:
            if runs and runs[-1][0] == r["state"]:
                runs[-1][1] += 1
            else:
                runs.append([r["state"], 1])
    record["mean_inlier_ratio"] = float(np.mean(ratios)) if ratios else None
    record["min_inlier_ratio"] = float(np.min(ratios)) if ratios else None
    record["states"] = " -> ".join(f"{s} x{n}" for s, n in runs)

    traj = os.path.join(dest, "traj_localization.txt")
    if os.path.isfile(traj) and os.path.getsize(traj) > 0:
        record["eval_exit"] = evaluate(traj, frames_path, os.path.join(ctx["data"], "traj_gt.txt"), dest, ctx, replay_rc != 0)
        record["timed_out"] = record["timed_out"] or record["eval_exit"] is None
        report_path = os.path.join(dest, "eval.json")
        if os.path.isfile(report_path):
            errors = json.load(open(report_path))["errors"]
            record["ate_trans_max_m"] = errors["ate_trans_m"]["max"]
            record["ate_trans_rmse_m"] = errors["ate_trans_m"]["rmse"]
            record["ate_rot_max_deg"] = errors["ate_rot_deg"]["max"]
        record["settled_at_s"], record["final_error_xyz"] = settle_and_final(traj, os.path.join(ctx["data"], "traj_gt.txt"))
    record["outcome"] = refine_outcome(rr.classify(record, log_lines), record["ate_trans_max_m"], record["frames"],
                                       record["expected_frames"])
    record["passed"] = record["outcome"] == "pass"


def compare_full(records, before):
    """The `boundary_full` records against the 25 s records of `offsets`: (rows, names whose outcome changed,
    failures for the full runs that carry no result)."""
    old_by_name = {r["name"]: r for r in before}
    rows, failures = [], []
    for r in records:
        old = old_by_name[r["source"]]
        rows.append({"source": r["source"], "outcome_25s": old["outcome"], "outcome_full": r["outcome"],
                     "ate_trans_max_m_25s": old["ate_trans_max_m"], "ate_trans_max_m_full": r["ate_trans_max_m"],
                     "settled_at_s_25s": old.get("settled_at_s"), "settled_at_s_full": r.get("settled_at_s")})
        if no_result(r):
            failures.append(f"{r['name']}: {r['outcome']}")
    return rows, [c["source"] for c in rows if c["outcome_25s"] != c["outcome_full"]], failures


def negative_control(exact, ctx):
    """The exact pose result against a ground truth shifted by CONTROL_SHIFT_M along x: must be inaccurate."""
    control_dir = os.path.join(ctx["out"], "control")
    shutil.rmtree(control_dir, ignore_errors=True)
    os.makedirs(control_dir)
    shifted = os.path.join(control_dir, "traj_gt_shifted.txt")
    with open(os.path.join(ctx["data"], "traj_gt.txt")) as src, open(shifted, "w") as dst:
        for line in src:
            if line.strip() and not line.startswith("#"):
                fields = line.split()
                fields[1] = f"{float(fields[1]) + CONTROL_SHIFT_M:.9f}"
                line = " ".join(fields) + "\n"
            dst.write(line)
    run = os.path.join(ctx["out"], "runs", "exact")
    record = {"group": "control", "name": "negative_control", "replay_exit": exact["replay_exit"], "timed_out": False,
              "eval_exit": None, "init_search_rejected": None, "ate_trans_max_m": None, "outcome": "error"}
    record["eval_exit"] = evaluate(os.path.join(run, "traj_localization.txt"), os.path.join(run, "frames.csv"), shifted,
                                   os.path.join(control_dir, "eval"), ctx, False)
    report = os.path.join(control_dir, "eval", "eval.json")
    if os.path.isfile(report):
        record["ate_trans_max_m"] = json.load(open(report))["errors"]["ate_trans_m"]["max"]
    record["outcome"] = rr.classify(record, [])
    return record


# ---------------------------------------------------------------------------------------------------------
# Report
# ---------------------------------------------------------------------------------------------------------

def fmt(value, digits=3):
    return "-" if value is None else f"{value:.{digits}f}"


def render_markdown(suite, report):
    lines = [f"# Scenarios: {suite}", "",
             f"Recording dataset sha256 `{report['dataset_sha256']}`, map `{report['map_sha256']}`, config "
             f"`{report['config_sha256']}`. Machine {report['machine']}.", ""]
    for check in report["failures"]:
        lines.append(f"FAIL: {check}")
    if report["failures"]:
        lines.append("")
    lines += ["| Case | Outcome | ATE max [m] | ATE rot max [deg] | Min inlier | Settled at [s] | Final error xyz [m] | States |", "|---|---|---|---|---|---|---|---|"]
    for r in report["results"]:
        lines.append(f"| {r['name']} | {r['outcome']} | {fmt(r['ate_trans_max_m'], 4)} | {fmt(r.get('ate_rot_max_deg'), 3)} "
                     f"| {fmt(r.get('min_inlier_ratio'))} | {fmt(r.get('settled_at_s'), 1)} "
                     f"| {', '.join(f'{v:.2f}' for v in r['final_error_xyz']) if r.get('final_error_xyz') else '-'} "
                     f"| {r.get('states') or '-'} |")
    summary = report.get("summary")
    if summary:
        lines += ["", "## Largest offset below which all pass", "", "| Series | Limit | First failure | Pass beyond a failure |", "|---|---|---|---|"]
        for series, info in summary["series"].items():
            lines.append(f"| {series} | {info['limit'] if info['limit'] is not None else 'none'} "
                         f"| {info['first_fail'] if info['first_fail'] is not None else 'none'} "
                         f"| {', '.join(info['non_monotone']) or '-'} |")
        lines += ["", "Wrong convergences (replay exit 0, outside the limits): "
                  + (", ".join(summary["wrong_convergence"]) or "none")]
    comparison = report.get("full_length")
    if comparison:
        lines += ["", "## Full length against 25 s", "",
                  "| Case | 25 s | Full | ATE max 25 s [m] | ATE max full [m] | Settled at 25 s [s] | Settled at full [s] |",
                  "|---|---|---|---|---|---|---|"]
        for c in comparison:
            lines.append(f"| {c['source']} | {c['outcome_25s']} | {c['outcome_full']} | {fmt(c['ate_trans_max_m_25s'], 4)} "
                         f"| {fmt(c['ate_trans_max_m_full'], 4)} | {fmt(c['settled_at_s_25s'], 1)} | {fmt(c['settled_at_s_full'], 1)} |")
    return "\n".join(lines) + "\n"


# ---------------------------------------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------------------------------------

def prepare(args):
    rec = args.recording
    for path in (".sim_eval_out", "dataset/meta.json", "dataset/traj_gt.txt", "dataset/points", "map", "config"):
        if not os.path.exists(os.path.join(rec, path)):
            raise RuntimeError(f"{rec}/{path} is missing (a finished scripts/sim_eval.sh output is needed)")
    replay = os.path.join(args.build_dir, "tools", "glim_localization_replay")
    if not os.access(replay, os.X_OK):
        raise RuntimeError(f"{replay} is not built (run scripts/build_core.sh first)")
    out = os.path.join(rec, "scenarios", args.suite)
    shutil.rmtree(out, ignore_errors=True)
    os.makedirs(out)
    config = os.path.join(rec, "config")
    stamps = sorted(int(f[:-4]) for f in os.listdir(os.path.join(rec, "dataset", "points")) if f.endswith(".bin"))
    if not stamps:
        raise RuntimeError(f"{rec}/dataset/points has no .bin frames")
    ctx = {"stamps_ns": stamps, "out": out, "replay": replay, "data": os.path.join(rec, "dataset"), "map": os.path.join(rec, "map"),
           "config": config, "config_search": {}, "timeout": args.timeout}
    return ctx


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("recording", help="the out directory of a finished sim_eval.sh run")
    parser.add_argument("suite", choices=("offsets", "boundary_full", "mapchange", "drops", "basin"))
    parser.add_argument("--build-dir", default="/ws/build/core")
    parser.add_argument("--jobs", type=int, default=2, help="replays in parallel (default 2)")
    parser.add_argument("--timeout", type=float, default=rr.CASE_TIMEOUT_S * 2.5,
                        help="seconds for each replay and evaluation; a full-length case needs more than 25 s of data")
    args = parser.parse_args(sys.argv[1:] if argv is None else argv)
    if args.jobs < 1 or not args.timeout > 0:
        parser.error("--jobs must be at least 1 and --timeout positive")
    if args.suite == "mapchange":  # its own module (sim/scripts/mapchange.py)
        import mapchange
        return mapchange.run(args)
    if args.suite == "drops":  # its own module (sim/scripts/drops.py)
        import drops
        return drops.run(args)
    if args.suite == "basin":  # its own module (sim/scripts/basin.py)
        import basin
        return basin.run(args)

    previous = None
    if args.suite == "boundary_full":
        path = os.path.join(args.recording, "scenarios", "offsets", "results.json")
        if not os.path.isfile(path):
            sys.stderr.write(f"error: {path} is missing (run the offsets suite first)\n")
            return 2
        previous = json.load(open(path))
    try:
        ctx = prepare(args)
        base_cases = offset_cases()
        if args.suite == "offsets":
            cases = base_cases
        else:
            cases = boundary_cases(previous["results"], {c["name"]: c for c in base_cases})
        for bound in sorted({c["max_translation"] for c in cases if c["yaw_search"]}):
            ctx["config_search"][bound] = make_search_config(ctx["config"], ctx["out"], bound)
    except (RuntimeError, ValueError) as error:
        sys.stderr.write(f"error: {error}\n")
        return 2

    with concurrent.futures.ThreadPoolExecutor(max_workers=args.jobs) as pool:
        records = list(pool.map(lambda case: run_case(case, ctx), cases))
    for r in records:
        print(f"{r['name']}: {r['outcome']}; ATE max {fmt(r['ate_trans_max_m'], 4)} m, min inlier {fmt(r['min_inlier_ratio'])}")
        if r["init_search_rejected"]:
            print(f"  {r['init_search_rejected']}")
        if r["error"]:
            print("  " + r["error"].replace("\n", "\n  "))

    report = {
        "suite": args.suite, "machine": platform.machine(),
        "dataset_sha256": tree_sha256(ctx["data"]), "map_sha256": tree_sha256(ctx["map"]),
        "config_sha256": tree_sha256(ctx["config"]),
        "criteria": {"end_s": END_S if args.suite == "offsets" else None, "settle_s": SETTLE_S, "max_trans_m": MAX_TRANS_M,
                     "max_rot_deg": MAX_ROT_DEG, "replay_exit": 0, "exact_max_trans_m": EXACT_MAX_TRANS_M},
        "timeout_s": args.timeout, "replay_sha256": file_sha256(ctx["replay"]), "code_commit": code_commit(),
    }
    failures = []
    if args.suite == "offsets":
        exact = next(r for r in records if r["name"] == "exact")
        records.append(negative_control(exact, ctx))
        report["summary"], failures = analyze(records)
    else:
        for field in ("dataset_sha256", "map_sha256", "config_sha256"):
            if previous[field] != report[field]:
                failures.append(f"{field} differs from the offsets run: the recording changed")
        report["full_length"], report["changed"], more = compare_full(records, previous["results"])
        failures += more
    report["results"] = records
    report["failures"] = failures

    with open(os.path.join(ctx["out"], "results.json"), "w") as handle:
        json.dump(report, handle, indent=2)
        handle.write("\n")
    text = render_markdown(args.suite, report)
    with open(os.path.join(ctx["out"], "results.md"), "w") as handle:
        handle.write(text)
    print(text)
    if failures:
        for failure in failures:
            sys.stderr.write(f"FAIL: {failure}\n")
        return 1
    print(f"PASS: scenarios {args.suite}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
