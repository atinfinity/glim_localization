#!/usr/bin/env python3
"""Robustness of the replay on synthetic data: perturbed initial poses and a changed map.

Runs inside the dev container after build_core.sh (see docs/replay.md, "Robustness on synthetic data").

Initial pose: the ground truth at the first frame, moved by a translation along a fixed direction in
the xy plane and rotated about the world z axis, replayed with the yaw search off and on. A case passes
when the replay exits 0 and evaluate.py meets the accuracy limits (default 0.1 m and 1 deg after 3 s).

Map change: the scans stay the same, the map PCD is changed (points removed at random, objects removed,
objects added) and compiled with map_compiler, and the replay starts from the small offset of
test_replay_e2e.sh. The report has the accuracy, the mean inlier ratio and the tracking ratio.

Every case gets an outcome: pass, inaccurate (exit 0 but outside the limits, a wrong convergence), lost,
rejected_<reason> (the yaw search rejected the pose, for example rejected_ambiguous), low_tracking, timeout,
error (an exception in this script), or exit<N> for any other replay exit code.

Suites:
  quick  a few cases with an expected outcome; exits 1 if one differs (run by scripts/test_replay_e2e.sh)
  full   the whole grid, reported only (manual; the measured results are in
         docs/progress/2026-11-25-real-data-prep.md)

Scenes (--scene): symmetric, the corridor of the localization tests (default; the quick suite's expectations were
measured on it), or asymmetric, the scene of the relocalizer rule (docs/progress/2026-12-05-relocalizer-rule.md),
full suite only.

Outputs: <out>/results.json and <out>/results.md, also when a case fails. Exit codes: 0 ok, 1 an expectation
failed, 2 bad arguments or a setup error.
"""
import argparse
import concurrent.futures
import csv
import json
import math
import os
import platform
import shutil
import subprocess
import sys
import traceback

import numpy as np
from scipy.spatial.transform import Rotation

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CONFIG = os.path.join(REPO_ROOT, "glim_localization", "config")
EVALUATE = os.path.join(REPO_ROOT, "scripts", "evaluate.py")

# Direction of the translation offset in the map xy plane (diagonal across the corridor, which runs along x).
OFFSET_DIRECTION = np.array([1.0, -1.0, 0.0]) / math.sqrt(2.0)
E2E_OFFSET = ((0.3, -0.2, 0.1), 3.0)  # The offset of test_replay_e2e.sh: translation [m], yaw [deg]

FULL_TRANSLATIONS = (0.0, 0.5, 1.0, 1.5, 2.0, 3.0, 4.0, 6.0, 8.0)
FULL_YAWS = (0.0, 5.0, 10.0, 15.0, 20.0, 30.0, 45.0, 60.0, 90.0, 135.0, 180.0)
FULL_MAP_CHANGES = (
    "none", "drop30", "drop50", "drop70", "drop90", "drop95", "drop98", "objects_removed", "objects_added", "combined"
)

# Expected outcomes of the quick suite: the outcomes each one accepts
EXPECTATIONS = {
    "pass": ("pass",),
    "lost_or_wrong": ("lost", "inaccurate"),  # Without the search: LOST, or a wrong convergence caught by evaluate.py
    "low_score": ("rejected_low_score",),  # The search rejects the pose: no yaw reaches the minimum inlier ratio
    # The search rejects the pose: the best match moved further from the given pose than init_yaw_search_max_translation
    "out_of_range": ("rejected_out_of_range",),
}

# quick: (translation m, yaw deg, yaw search, expectation[, init_yaw_search_max_translation m]). The cases sit well
# inside or outside the boundary
# measured by the full suite (docs/progress/2026-11-25-real-data-prep.md), so noise between platforms does not
# flip them.
QUICK_POSES = (
    (0.5, 10.0, False, "pass"),
    (0.0, 90.0, False, "lost_or_wrong"),
    (0.5, 90.0, True, "pass"),
    # Best inlier ratio about 0.43 against the minimum 0.7. The ambiguous rejection (2.25 to 3 m) is in the full
    # suite only: its score gap is about 0.012 from the threshold.
    (8.0, 0.0, True, "low_score"),
    # Without the bound a wrong convergence: the match moves 2.98 m (0.5 m beyond the bound) and scores 0.96 against
    # the minimum 0.7 (docs/progress/2026-11-27-init-search-max-translation.md)
    (4.0, 0.0, True, "out_of_range", 2.5),
)
# Mild changes: ATE max about 0.03 m on amd64 and arm64 against the 0.1 m limit. The combined change (0.07 to
# 0.09 m) is in the full suite only.
QUICK_MAP_CHANGES = (("drop50", "pass"), ("objects_added", "pass"))
CASE_TIMEOUT_S = 120.0

# Synthetic scene layouts (glim_localization/test/synthetic/synthetic_map.cpp), both with the floor at z = 0.
# symmetric (cross_walls on): a corridor along x with side walls at |y| = 5 and thin walls across it every 5.3 m from
# x = -17 (start, interval, thickness), alternating sides; the objects are the pillars and the low boxes.
# asymmetric: side walls at y = +5 and -8, a side branch beyond the -8 wall, no cross walls; the objects are the boxes.
SCENES = {
    "symmetric": {"walls": (-5.0, 5.0), "cross_walls": (-17.0, 5.3, 0.05), "objects": "pillars and low boxes"},
    "asymmetric": {"walls": (-8.0, 5.0), "cross_walls": None, "objects": "boxes"},
}
# A map whose lowest point is below this y [m] is the asymmetric scene (its branch reaches y = -13; the symmetric
# corridor stays within |y| <= 5)
ASYMMETRIC_MIN_Y = -6.5


def py(*args):
    return [sys.executable, *args]


def read_pcd(path):
    """Read the binary x y z intensity float32 PCD written by synthetic_replay_dataset."""
    with open(path, "rb") as handle:
        header = {}
        while True:
            line = handle.readline().decode("ascii").strip()
            if not line or line.startswith("#"):
                continue
            key, _, value = line.partition(" ")
            header[key] = value
            if key == "DATA":
                break
        if header.get("FIELDS") != "x y z intensity" or header.get("TYPE") != "F F F F" or header.get("SIZE") != "4 4 4 4":
            raise ValueError(f"{path}: expected float32 x y z intensity")
        if header["DATA"] != "binary":
            raise ValueError(f"{path}: expected binary data")
        count = int(header["POINTS"])
        return np.frombuffer(handle.read(count * 16), dtype="<f4").reshape(count, 4).copy()


def write_pcd(path, points):
    with open(path, "wb") as handle:
        handle.write(
            (
                "# .PCD v0.7 - changed synthetic map\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\n"
                f"COUNT 1 1 1 1\nWIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(points)}\nDATA binary\n"
            ).encode("ascii")
        )
        handle.write(points.astype("<f4").tobytes())


def box_surface(lo, hi, step=0.2):
    """Points on the surface of an axis-aligned box, like add_box_surface of the synthetic map."""
    axes = [np.linspace(lo[i], hi[i], max(2, int(math.ceil((hi[i] - lo[i]) / step)) + 1)) for i in range(3)]
    grid = np.stack(np.meshgrid(*axes, indexing="ij"), axis=-1).reshape(-1, 3)
    on_face = np.zeros(len(grid), dtype=bool)
    for i in range(3):
        on_face |= np.isclose(grid[:, i], lo[i]) | np.isclose(grid[:, i], hi[i])
    return grid[on_face]


def object_mask(points, scene="symmetric"):
    """Points of the objects of the scene: not the floor, the side walls, the cross walls or the branch."""
    x, y, z = points[:, 0], points[:, 1], points[:, 2]
    y_min, y_max = SCENES[scene]["walls"]
    # Everything beyond the side walls (the branch of the asymmetric scene) is structure too
    structure = (z < 0.05) | (y < y_min + 0.05) | (y > y_max - 0.05)
    if SCENES[scene]["cross_walls"] is not None:
        start, interval, thickness = SCENES[scene]["cross_walls"]
        phase = np.mod(x - start, interval)
        structure |= (phase < thickness + 0.03) | (phase > interval - 0.03)
    return ~structure


def detect_scene(points):
    """The scene of a synthetic map PCD, from how far it reaches in -y."""
    return "asymmetric" if points[:, 1].min() < ASYMMETRIC_MIN_Y else "symmetric"


def added_objects(rng, count=12):
    """Boxes that are in the map but not in the scans, beside the sensor path (|y| <= 1 m), within x in [-5, 45]."""
    clouds = []
    for _ in range(count):
        side = rng.choice([-1.0, 1.0])
        center = np.array([rng.uniform(-5.0, 45.0), side * rng.uniform(1.8, 3.2), 0.0])
        size = np.array([rng.uniform(0.6, 1.5), rng.uniform(0.6, 1.2), rng.uniform(0.8, 2.0)])
        lo = center - np.array([size[0] / 2, size[1] / 2, 0.0])
        clouds.append(box_surface(lo, lo + size))
    xyz = np.concatenate(clouds)
    xyz += rng.normal(0.0, 0.01, size=xyz.shape)
    return np.concatenate([xyz, np.zeros((len(xyz), 1))], axis=1).astype(np.float32)


def change_map(points, name, seed=7, scene="symmetric"):
    """Return (changed points, description)."""
    rng = np.random.default_rng(seed)
    objects = SCENES[scene]["objects"]
    if name == "none":
        return points, "unchanged (compiled from the PCD)"
    if name.startswith("drop"):
        fraction = int(name[4:]) / 100.0
        keep = rng.random(len(points)) >= fraction
        return points[keep], f"{fraction:.0%} of the points removed at random"
    if name == "objects_removed":
        mask = object_mask(points, scene)
        return points[~mask], f"{objects} removed ({mask.sum()} of {len(points)} points)"
    if name == "objects_added":
        extra = added_objects(rng)
        return np.concatenate([points, extra]), f"12 boxes added beside the path ({len(extra)} points)"
    if name == "combined":
        mask = object_mask(points, scene)
        kept = points[~mask]
        kept = kept[rng.random(len(kept)) >= 0.3]
        extra = added_objects(rng)
        return np.concatenate([kept, extra]), f"{objects} removed, 12 boxes added, then 30% of the points removed"
    raise ValueError(f"unknown map change {name}")


def first_gt_pose(data):
    with open(os.path.join(data, "traj_gt.txt")) as handle:
        row = next(line for line in handle if line.strip() and not line.startswith("#")).split()
    return np.array(row[1:4], dtype=float), Rotation.from_quat([float(v) for v in row[4:8]])


def perturbed_pose(data, translation, yaw_deg):
    position, rotation = first_gt_pose(data)
    if isinstance(translation, tuple):
        position = position + np.array(translation)
    else:
        position = position + translation * OFFSET_DIRECTION
    rotation = Rotation.from_euler("z", yaw_deg, degrees=True) * rotation
    return [*position, *rotation.as_quat()]


def run_logged(cmd, log_path, timeout):
    """Run cmd with its output in log_path; returns the exit code, or None on a timeout (the process is killed)."""
    with open(log_path, "w") as log:
        try:
            return subprocess.run(cmd, stdout=log, stderr=subprocess.STDOUT, timeout=timeout).returncode
        except subprocess.TimeoutExpired:
            return None


REJECTION_REASONS = (
    ("ambiguous:", "ambiguous"),
    ("out of range:", "out_of_range"),
    ("best inlier ratio", "low_score"),
    ("the time budget", "truncated"),
    ("no candidate", "no_candidate"),
)


def classify(record, log_lines):
    """The outcome of a case (see the module docstring)."""
    if record["timed_out"]:
        return "timeout"
    rc = record["replay_exit"]
    if rc == 0:
        return "pass" if record["eval_exit"] == 0 else "inaccurate" if record["eval_exit"] == 1 else "evaluate_error"
    if rc == 1:
        rejected = record["init_search_rejected"]
        if rejected:
            # The messages of candidate_search.cpp, by reason
            message = rejected.split("rejected the given pose:", 1)[-1].strip()
            for prefix, reason in REJECTION_REASONS:
                if message.startswith(prefix):
                    return f"rejected_{reason}"
            return "rejected_unknown"
        if any("is LOST" in line for line in log_lines):
            return "lost"
        if any("tracking ratio" in line and "below" in line for line in log_lines):
            return "low_tracking"
    return f"exit{rc}"


def run_case(case, ctx):
    """Replay and evaluate one case; returns the result record. An exception becomes the outcome "error"."""
    record = {key: case[key] for key in case if key not in ("init_pose", "map")}
    record.update(
        replay_exit=None, eval_exit=None, timed_out=False, tracking_ratio=None, init_search=None,
        init_search_rejected=None, mean_inlier_ratio=None, ate_trans_max_m=None, ate_trans_rmse_m=None,
        ate_rot_max_deg=None, passed=False, outcome="error", error=None,
    )
    try:
        run_case_into(record, case, ctx)
    except Exception:  # noqa: BLE001 - one broken case must not lose the others
        record["error"] = traceback.format_exc(limit=3).strip()
        record["outcome"] = "error"
        record["passed"] = False
    return record


def run_case_into(record, case, ctx):
    dest = os.path.join(ctx["out"], "runs", case["name"])
    shutil.rmtree(dest, ignore_errors=True)
    os.makedirs(os.path.dirname(dest), exist_ok=True)
    config = ctx["config_search"][case["max_translation"]] if case.get("yaw_search") else CONFIG
    cmd = [ctx["replay"], "--data", ctx["data"], "--config", config, "--map", case["map"], "--out", dest]
    cmd += ["--init-pose", *(f"{v:.17g}" for v in case["init_pose"])]
    replay_rc = run_logged(cmd, dest + ".log", ctx["timeout"])
    record["replay_exit"] = replay_rc
    record["timed_out"] = replay_rc is None

    summary_path = os.path.join(dest, "summary.json")
    summary = json.load(open(summary_path)) if os.path.isfile(summary_path) else {}
    record["tracking_ratio"] = summary.get("tracking_ratio")
    search = summary.get("init_search")
    record["init_search"] = None if not search else {k: search[k] for k in ("result", "reason", "yaw_offset_deg", "score")}
    # A rejected search stops the run before summary.json; keep its log line (the reason, such as an ambiguous yaw)
    with open(dest + ".log", errors="replace") as log:
        log_lines = log.readlines()
    rejected = [line.strip() for line in log_lines if "initial pose search" in line and "rejected" in line]
    record["init_search_rejected"] = rejected[0] if rejected else None

    frames_path = os.path.join(dest, "frames.csv")
    ratios = []
    if os.path.isfile(frames_path):
        with open(frames_path) as handle:
            ratios = [float(r["inlier_ratio"]) for r in csv.DictReader(handle) if r["result"] == "estimated"]
    record["mean_inlier_ratio"] = float(np.mean(ratios)) if ratios else None

    traj = os.path.join(dest, "traj_localization.txt")
    if os.path.isfile(traj) and os.path.getsize(traj) > 0:
        cmd = py(EVALUATE, "--est", traj, "--gt", os.path.join(ctx["data"], "traj_gt.txt"), "--frames", frames_path, "--out", dest)
        cmd += ["--settle", str(ctx["settle"]), "--max-trans", str(ctx["max_trans"]), "--max-rot-deg", str(ctx["max_rot_deg"])]
        if replay_rc != 0:
            cmd.append("--allow-incomplete")  # For the numbers only; the case fails on the replay exit code
        record["eval_exit"] = run_logged(cmd, dest + ".eval.log", ctx["timeout"])
        record["timed_out"] = record["timed_out"] or record["eval_exit"] is None
        report_path = os.path.join(dest, "eval.json")
        if os.path.isfile(report_path):
            errors = json.load(open(report_path))["errors"]
            record["ate_trans_max_m"] = errors["ate_trans_m"]["max"]
            record["ate_trans_rmse_m"] = errors["ate_trans_m"]["rmse"]
            record["ate_rot_max_deg"] = errors["ate_rot_deg"]["max"]
    record["outcome"] = classify(record, log_lines)
    record["passed"] = record["outcome"] == "pass"
    if not ctx["keep_runs"]:
        shutil.rmtree(dest, ignore_errors=True)


def make_search_config(out, max_translation):
    name = "config_yaw_search" + (f"_mt{max_translation:g}" if max_translation else "")
    config = os.path.join(out, name)
    shutil.rmtree(config, ignore_errors=True)
    shutil.copytree(CONFIG, config, ignore=shutil.ignore_patterns("gpu", "mapping_cpu"))
    odometry = os.path.join(config, "config_odometry_localization_cpu.json")
    text = open(odometry).read()
    for key, value in (("init_yaw_search", "true"), ("init_yaw_search_max_translation", repr(float(max_translation)))):
        shipped = {"init_yaw_search": "false", "init_yaw_search_max_translation": "0.0"}[key]
        if f'"{key}": {shipped}' not in text:
            raise RuntimeError(f'{odometry}: "{key}": {shipped} not found')
        text = text.replace(f'"{key}": {shipped}', f'"{key}": {value}')
    open(odometry, "w").write(text)
    return config


def prepare(args):
    out = args.out
    os.makedirs(out, exist_ok=True)
    build = args.build_dir
    replay = os.path.join(build, "tools", "glim_localization_replay")
    compiler = os.path.join(build, "tools", "map_compiler")
    generator = os.path.join(build, "test", "synthetic_replay_dataset")
    for tool in (replay, compiler, generator):
        if not os.access(tool, os.X_OK):
            raise RuntimeError(f"{tool} is not built (run scripts/build_core.sh first)")

    # One generated input per scene, so that a run of one scene never reuses the other's
    synthetic = args.input or os.path.join(out, "input" if args.scene == "symmetric" else f"input_{args.scene}")
    if args.input:
        for path in ("data/meta.json", "data/traj_gt.txt", "map.pcd"):
            if not os.path.isfile(os.path.join(synthetic, path)):
                raise RuntimeError(f"--input {synthetic} has no {path} (expected the output of synthetic_replay_dataset)")
    elif not os.path.isfile(os.path.join(synthetic, "data", "meta.json")):
        shutil.rmtree(synthetic, ignore_errors=True)
        subprocess.run([generator, "--scene", args.scene, synthetic, str(args.duration)], check=True, stdout=subprocess.DEVNULL)
    found = detect_scene(read_pcd(os.path.join(synthetic, "map.pcd")))
    if found != args.scene:
        raise RuntimeError(f"{synthetic} holds the {found} scene, not the {args.scene} one (--scene)")

    # Copies of the shipped config with the initial yaw search on, one per translation bound in use
    bounds = {args.search_max_translation}
    if args.suite == "quick":
        bounds |= {pose[4] for pose in QUICK_POSES if len(pose) > 4}
    config_search = {bound: make_search_config(out, bound) for bound in sorted(bounds)}

    return {
        "out": out,
        "replay": replay,
        "compiler": compiler,
        "data": os.path.join(synthetic, "data"),
        "map_dump": os.path.join(synthetic, "map"),  # The GLIM dump, used by the initial pose cases as in test_replay_e2e.sh
        "map_pcd": os.path.join(synthetic, "map.pcd"),
        "config_search": config_search,
        "scene": args.scene,
        "settle": args.settle,
        "max_trans": args.max_trans,
        "max_rot_deg": args.max_rot_deg,
        "keep_runs": args.keep_runs,
        "timeout": args.timeout,
    }


def build_map(ctx, name):
    """Write and compile the changed map; returns (compiled map dir, description, points before, points after).

    The unchanged map ("none") also goes through map_compiler, so every row compares compiled PCD maps.
    """
    original = read_pcd(ctx["map_pcd"])
    changed, description = change_map(original, name, scene=ctx["scene"])
    maps = os.path.join(ctx["out"], "maps")
    os.makedirs(maps, exist_ok=True)
    pcd = os.path.join(maps, f"{name}.pcd")
    compiled = os.path.join(maps, name)
    write_pcd(pcd, changed)
    shutil.rmtree(compiled, ignore_errors=True)
    with open(compiled + ".log", "w") as log:
        subprocess.run([ctx["compiler"], pcd, compiled], check=True, stdout=log, stderr=subprocess.STDOUT)
    os.remove(pcd)
    return compiled, description, len(original), len(changed)


def fmt(value, digits=3):
    return "-" if value is None else f"{value:.{digits}f}"


OUTCOME_MARKS = {
    "pass": "P", "inaccurate": "i", "lost": "L", "rejected": "R", "low": "D", "timeout": "T", "error": "E"
}  # Keyed by the outcome up to the first "_"


def pose_table(records):
    lines = []
    for search in (False, True):
        rows = [r for r in records if r["group"] == "pose" and r["yaw_search"] == search]
        if not rows:
            continue
        translations = sorted({r["translation_m"] for r in rows})
        yaws = sorted({r["yaw_deg"] for r in rows})
        cell = {(r["translation_m"], r["yaw_deg"]): r for r in rows}
        lines += [
            f"Initial pose, yaw search {'on' if search else 'off'} (P pass; i inaccurate: exit 0 but outside the limits; "
            "L lost; R rejected by the yaw search; D low tracking ratio; T timeout; E error; xN other replay exit code N)",
            "",
        ]
        lines.append("| translation \\ yaw | " + " | ".join(f"{y:g}" for y in yaws) + " |")
        lines.append("|---" * (len(yaws) + 1) + "|")
        for t in translations:
            marks = []
            for y in yaws:
                r = cell.get((t, y))
                if r is None:
                    marks.append(" ")
                else:
                    marks.append(OUTCOME_MARKS.get(r["outcome"].split("_")[0], f"x{r['replay_exit']}"))
            lines.append(f"| {t:g} m | " + " | ".join(marks) + " |")
        lines.append("")
    return lines


def map_table(records):
    rows = [r for r in records if r["group"] == "map"]
    if not rows:
        return []
    lines = ["Map change (initial offset of test_replay_e2e.sh)", ""]
    lines.append("| map | change | points | outcome | ATE rmse [m] | ATE max [m] | rot max [deg] | mean inlier ratio | tracking ratio |")
    lines.append("|---|---|---|---|---|---|---|---|---|")
    for r in rows:
        points = "-" if r["map_points"] is None else f"{r['map_points']}/{r['map_points_original']}"
        lines.append(
            f"| {r['map_change']} | {r['map_description']} | {points} | {r['outcome']} | {fmt(r['ate_trans_rmse_m'], 4)} | "
            f"{fmt(r['ate_trans_max_m'], 4)} | {fmt(r['ate_rot_max_deg'])} | {fmt(r['mean_inlier_ratio'])} | {fmt(r['tracking_ratio'])} |"
        )
    lines.append("")
    return lines


def report_title(suite, scene):
    """The results.md title; the default (symmetric) run keeps the title it had before --scene."""
    if scene == "symmetric":
        return f"# Replay robustness ({suite})"
    return f"# Replay robustness ({suite}, {scene} scene)"


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--suite", choices=("quick", "full"), default="quick")
    parser.add_argument(
        "--scene", choices=tuple(SCENES), default="symmetric",
        help="the synthetic scene (default symmetric); asymmetric needs --suite full",
    )
    parser.add_argument("--build-dir", default="/ws/build/core")
    parser.add_argument("--out", default="/ws/out/robustness")
    parser.add_argument("--input", help="an existing synthetic_replay_dataset output of --scene to reuse (default: generate <out>/input, or <out>/input_asymmetric)")
    parser.add_argument("--duration", type=float, default=12.0, help="length of a generated synthetic dataset [s] (default 12)")
    parser.add_argument("--jobs", type=int, default=1, help="replays run in parallel (default 1)")
    parser.add_argument("--settle", type=float, default=3.0)
    parser.add_argument("--max-trans", type=float, default=0.1)
    parser.add_argument("--max-rot-deg", type=float, default=1.0)
    parser.add_argument("--keep-runs", action="store_true", help="keep the replay outputs under <out>/runs")
    parser.add_argument(
        "--search-max-translation", type=float, default=0.0,
        help="init_yaw_search_max_translation [m] of the cases with the yaw search (default 0, unbounded as shipped)",
    )
    parser.add_argument(
        "--timeout", type=float, default=CASE_TIMEOUT_S,
        help=f"seconds for each replay and each evaluation; past it the process is killed and the case is a timeout (default {CASE_TIMEOUT_S:g})",
    )
    args = parser.parse_args(sys.argv[1:] if argv is None else argv)
    if args.jobs < 1 or not args.duration > 0 or not args.timeout > 0 or not (math.isfinite(args.search_max_translation) and args.search_max_translation >= 0):
        parser.error("--jobs must be at least 1, --duration and --timeout positive, and --search-max-translation finite and not negative")
    if args.scene != "symmetric" and args.suite == "quick":
        parser.error("the quick suite's expectations were measured on the symmetric scene; use --suite full with --scene asymmetric")

    try:
        ctx = prepare(args)
    except (RuntimeError, subprocess.CalledProcessError) as error:
        sys.stderr.write(f"error: {error}\n")
        return 2

    cases = []
    if args.suite == "full":
        pose_grid = [(t, y, s, None) for s in (False, True) for t in FULL_TRANSLATIONS for y in FULL_YAWS]
        map_changes = [(m, None) for m in FULL_MAP_CHANGES]
    else:
        pose_grid = list(QUICK_POSES)
        map_changes = list(QUICK_MAP_CHANGES)
    for t, y, search, expected, *rest in pose_grid:
        bound = rest[0] if rest else args.search_max_translation
        # The suffix only for a case that sets its own bound, so the names of a run stay those of the baseline
        suffix = f"_mt{bound:g}" if search and rest else ""
        cases.append(
            {
                "group": "pose",
                "name": f"pose_t{t:g}_yaw{y:g}_{'search' if search else 'nosearch'}{suffix}",
                "translation_m": t,
                "yaw_deg": y,
                "yaw_search": search,
                "max_translation": bound if search else 0.0,
                "expected": expected,
                "map": ctx["map_dump"],
                "init_pose": perturbed_pose(ctx["data"], t, y),
            }
        )
    e2e_pose = perturbed_pose(ctx["data"], E2E_OFFSET[0], E2E_OFFSET[1])
    for name, expected in map_changes:
        try:
            compiled, description, before, after = build_map(ctx, name)
        except subprocess.CalledProcessError as error:
            sys.stderr.write(f"error: map_compiler failed for {name}: {error}\n")
            return 2
        cases.append(
            {
                "group": "map",
                "name": f"map_{name}",
                "map_change": name,
                "map_description": description,
                "map_points_original": before,
                "map_points": after,
                "yaw_search": False,
                "expected": expected,
                "map": compiled,
                "init_pose": e2e_pose,
            }
        )

    with concurrent.futures.ThreadPoolExecutor(max_workers=args.jobs) as pool:
        records = list(pool.map(lambda case: run_case(case, ctx), cases))

    failures = []
    for r in records:
        status = r["outcome"] if r["passed"] else f"{r['outcome']} (replay exit {r['replay_exit']}, evaluate exit {r['eval_exit']})"
        print(f"{r['name']}: {status}; ATE max {fmt(r['ate_trans_max_m'], 4)} m, inlier {fmt(r['mean_inlier_ratio'])}")
        if r["init_search_rejected"]:
            print(f"  {r['init_search_rejected']}")
        if r["error"]:
            print("  " + r["error"].replace("\n", "\n  "))
        if r["expected"] is not None and r["outcome"] not in EXPECTATIONS[r["expected"]]:
            accepted = " or ".join(EXPECTATIONS[r["expected"]])
            failures.append(f"{r['name']}: expected {r['expected']} ({accepted}), got {r['outcome']}")

    report = {
        "suite": args.suite,
        "scene": args.scene,
        "machine": platform.machine(),
        "criteria": {"settle_s": args.settle, "max_trans_m": args.max_trans, "max_rot_deg": args.max_rot_deg, "replay_exit": 0},
        "timeout_s": args.timeout,
        "search_max_translation_m": args.search_max_translation,
        "offset_direction": OFFSET_DIRECTION.tolist(),
        "results": records,
        "failures": failures,
    }
    with open(os.path.join(args.out, "results.json"), "w") as handle:
        json.dump(report, handle, indent=2)
        handle.write("\n")
    lines = [report_title(args.suite, args.scene), "", f"Search translation bound: {args.search_max_translation:g} m (0 = off)", ""] + pose_table(records) + map_table(records)
    with open(os.path.join(args.out, "results.md"), "w") as handle:
        handle.write("\n".join(lines))
    print("\n".join(lines))

    if failures:
        for failure in failures:
            sys.stderr.write(f"FAIL: {failure}\n")
        return 1
    print(f"PASS: replay robustness ({args.suite})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
