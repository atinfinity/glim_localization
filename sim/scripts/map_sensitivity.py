#!/usr/bin/env python3
"""Map sensitivity on the stored yard recording (docs/sim_eval.md, "Map sensitivity (yard)"; issues 9 and 12).

One recording (scripts/sim_eval.sh with SIM_WORLD=sim_eval_yard), ten maps and configs, one replay each:
the sdf2map density and voxel, the tile grid size and map_max_submaps. Nothing is re-recorded.

  map_sensitivity.py jobs                     the distinct sdf2map jobs "<pcd name> <density> <voxel>" (no dependencies)
  map_sensitivity.py run <out dir> [case...]  compile, replay and evaluate the cases (default all, `base` first); the
                                              PCDs are made first by scripts/sim_map_sensitivity.sh (sim image)

Writes <out dir>/map_sensitivity/{results.json,results.md,cases/<case>/}. A case with a recorded result is not run again
(--force). Rules, fixed before any run and recorded as pass or miss, never tuned: replay exit 0, tracking ratio at least 0.9,
translation error below 0.05 m and rotation error below 1 degree from 3 s after the first estimate (evaluate.py, the yard's
rule of scripts/sim_eval.sh). Only `base` must pass, and it must equal the stored run (traj_localization.txt bytes and the
non-timing frames.csv columns); a base that differs stops the run.
"""
import argparse
import csv
import json
import os
import re
import shutil
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, HERE)

SETTLE_S = 3.0
MAX_TRANS_M = 0.05
MAX_ROT_DEG = 1.0
MIN_TRACKING_RATIO = 0.9
SEARCH_RADIUS_M = 60.0  # map_search_radius of the shipped config
YARD_START = (4.0, 4.0, 1.0)  # the rig of sim_eval_yard.sdf starts here (the room: 3, 3, 1)
CASE_TIMEOUT_S = 600.0
TOTAL_LIMIT_S = 7200.0
BASE_DENSITY, BASE_VOXEL, BASE_GRID, BASE_K = 400, 0.05, 50, 5
COMPILER_VOXEL = 0.1
BAD_STATES = ("DEGRADED", "LOST")

# name, sdf2map density, sdf2map voxel, compiler grid size, map_max_submaps
CASES = [
    {"name": "base", "group": "base", "density": BASE_DENSITY, "voxel": BASE_VOXEL, "grid": BASE_GRID, "k": BASE_K},
    {"name": "density_25", "group": "density", "density": 25, "voxel": BASE_VOXEL, "grid": BASE_GRID, "k": BASE_K},
    {"name": "density_100", "group": "density", "density": 100, "voxel": BASE_VOXEL, "grid": BASE_GRID, "k": BASE_K},
    {"name": "density_1600", "group": "density", "density": 1600, "voxel": BASE_VOXEL, "grid": BASE_GRID, "k": BASE_K},
    {"name": "voxel_0p1", "group": "voxel", "density": BASE_DENSITY, "voxel": 0.1, "grid": BASE_GRID, "k": BASE_K},
    {"name": "voxel_0p2", "group": "voxel", "density": BASE_DENSITY, "voxel": 0.2, "grid": BASE_GRID, "k": BASE_K},
    {"name": "voxel_0p4", "group": "voxel", "density": BASE_DENSITY, "voxel": 0.4, "grid": BASE_GRID, "k": BASE_K},
    {"name": "grid20_k5", "group": "tiles", "density": BASE_DENSITY, "voxel": BASE_VOXEL, "grid": 20, "k": 5},
    {"name": "grid20_k9", "group": "tiles", "density": BASE_DENSITY, "voxel": BASE_VOXEL, "grid": 20, "k": 9},
    {"name": "grid50_k9", "group": "tiles", "density": BASE_DENSITY, "voxel": BASE_VOXEL, "grid": BASE_GRID, "k": 9},
]
CASE_NAMES = [c["name"] for c in CASES]
WARNING = re.compile(r"up to (\d+) map tiles are within map_search_radius")


def pcd_name(density, voxel):
    return f"d{density:g}_v{voxel:g}.pcd"


def sdf2map_jobs():
    """The distinct (pcd name, density, voxel) of the cases, in case order."""
    seen, jobs = set(), []
    for case in CASES:
        name = pcd_name(case["density"], case["voxel"])
        if name not in seen:
            seen.add(name)
            jobs.append((name, case["density"], case["voxel"]))
    return jobs


def case_by_name(name):
    for case in CASES:
        if case["name"] == name:
            return case
    raise KeyError(name)


def compiler_args(case):
    """The map_compiler arguments after `<pcd> <map dir>`: the grid size of the case, the voxel of the base, one thread."""
    return ["--grid-size", f"{case['grid']:g}", "--voxel-size", f"{COMPILER_VOXEL:g}", "--num-threads", "1"]


def check_recording(rec):
    """Raise ValueError unless `rec` is the stored yard recording: the ground truth starts at the yard's rig position."""
    path = os.path.join(rec, "dataset", "traj_gt.txt")
    for need in (path, os.path.join(rec, "dataset", "meta.json"), os.path.join(rec, "config"), os.path.join(rec, "record.json")):
        if not os.path.exists(need):
            raise ValueError(f"{need} is missing (a finished scripts/sim_eval.sh with SIM_WORLD=sim_eval_yard is needed)")
    with open(path) as handle:
        row = next(line for line in handle if line.strip() and not line.startswith("#")).split()
    start = tuple(float(v) for v in row[1:4])
    if any(abs(a - b) > 1e-6 for a, b in zip(start, YARD_START)):
        raise ValueError(f"{rec} is not the yard recording: the rig starts at {start}, the yard's at {YARD_START}")


def first_pose_args(rec):
    """The first ground-truth pose as the text of the file (x y z qx qy qz qw), the replay's initial pose."""
    with open(os.path.join(rec, "dataset", "traj_gt.txt")) as handle:
        row = next(line for line in handle if line.strip() and not line.startswith("#")).split()
    return row[1:8]


def derive_config(src, dest, k):
    """Copy the config of the recording with every *num_threads key 1 and map_max_submaps = k; nothing else changes.
    Returns {"threads": [...], "max_submaps": [{file, old, new}]}. The recording's config has all threads at 1 already."""
    import scenarios
    threads = scenarios.one_thread_config(src, dest)
    changed = []
    pattern = re.compile(r'("map_max_submaps"\s*:\s*)(-?\d+)')
    for name in sorted(os.listdir(dest)):
        path = os.path.join(dest, name)
        if not (name.endswith(".json") and os.path.isfile(path)):
            continue
        with open(path) as handle:
            text = handle.read()
        found = pattern.findall(text)
        if not found:
            continue
        for _, old in found:
            changed.append({"file": name, "old": int(old), "new": k})
        new_text = pattern.sub(lambda m: m.group(1) + str(k), text)
        if new_text != text:
            with open(path, "w") as handle:
                handle.write(new_text)
    if not changed:
        raise RuntimeError(f"no map_max_submaps key in {src}: the config would not change")
    return {"threads": threads, "max_submaps": changed}


def max_tiles_within(boxes, radius):
    """Largest number of tiles whose bounding box is within `radius` of a tile centre (MapManager's max_tiles_within).
    boxes: [(min xyz, max xyz)]."""
    best = 0
    for lo, hi in boxes:
        centre = [(a + b) / 2 for a, b in zip(lo, hi)]
        count = 0
        for tlo, thi in boxes:
            d2 = sum(max(tlo[i] - centre[i], centre[i] - thi[i], 0.0) ** 2 for i in range(3))
            count += d2 <= radius * radius
        best = max(best, count)
    return best


def map_stats(map_dir):
    with open(os.path.join(map_dir, "map_index.json")) as handle:
        index = json.load(handle)
    boxes = [(s["bbox_min"], s["bbox_max"]) for s in index["submaps"]]
    return {"tiles": len(boxes), "map_points": sum(s["num_points"] for s in index["submaps"]),
            "max_tiles_in_radius": max_tiles_within(boxes, SEARCH_RADIUS_M)}


def pcd_points(path):
    with open(path, "rb") as handle:
        for raw in handle:
            line = raw.decode("ascii", "replace").strip()
            if line.startswith("POINTS"):
                return int(line.split()[1])
            if line.startswith("DATA"):
                break
    raise ValueError(f"no POINTS line in {path}")


def frames_metrics(rows, settle_s=SETTLE_S):
    """From frames.csv rows (dicts): states and inlier ratio of the estimated frames from `settle_s` after the first estimate,
    the largest tile count of a frame (num_tiles: the tiles kept by the map_min_overlap filter, not map_max_submaps) and the number of DEGRADED or LOST rows from then on."""
    estimated = [r for r in rows if r["result"] == "estimated"]
    states, inliers, bad = {}, [], 0
    if estimated:
        t0, cut = int(estimated[0]["stamp_ns"]), round(settle_s * 1e9)
        for r in estimated:
            if int(r["stamp_ns"]) - t0 < cut:
                continue
            states[r["state"]] = states.get(r["state"], 0) + 1
            inliers.append(float(r["inlier_ratio"]))
            bad += r["state"] in BAD_STATES
    tiles = [int(r["num_tiles"]) for r in rows if r["result"] == "estimated"]
    return {"states_after_settle": states, "inlier_min": min(inliers) if inliers else None,
            "inlier_mean": sum(inliers) / len(inliers) if inliers else None,
            "max_tiles_used": max(tiles) if tiles else None, "bad_rows_after_settle": bad}


def judge(replay_exit, tracking_ratio, ate_max, rot_max, incomplete):
    """(verdict, reasons): "pass" only if every rule holds; anything missing is a miss, never a pass."""
    reasons = []
    if replay_exit != 0:
        reasons.append(f"replay exit {replay_exit}")
    if tracking_ratio is None or not tracking_ratio >= MIN_TRACKING_RATIO:
        reasons.append(f"tracking ratio {tracking_ratio}")
    if incomplete:
        reasons.append("evaluation incomplete")
    if ate_max is None or not ate_max < MAX_TRANS_M:
        reasons.append(f"translation error max {ate_max}")
    if rot_max is None or not rot_max < MAX_ROT_DEG:
        reasons.append(f"rotation error max {rot_max}")
    return ("miss" if reasons else "pass"), reasons


def tile_reading(cases, base_vs_stored):
    """Rule 5: is the defaults trap (tiles smaller than the search radius needs, k = 5) confirmed for accuracy in this world?
    cases: {name: record}. "confirmed" if grid20_k5 misses or has a DEGRADED or LOST row from 3 s on while base passes;
    "not_confirmed" if it passes with none; "no_reading" unless base is a pass equal to the stored run (base_vs_stored == []) and grid20_k5 was run."""
    base, trap = cases.get("base"), cases.get("grid20_k5")
    if not base or base.get("verdict") != "pass" or base_vs_stored != []:
        return {"reading": "no_reading", "why": "base is not a pass equal to the stored run"}
    if not trap or trap.get("verdict") not in ("pass", "miss"):
        return {"reading": "no_reading", "why": "grid20_k5 was not run"}
    if trap["verdict"] == "miss":
        return {"reading": "confirmed", "why": "grid20_k5 misses: " + "; ".join(trap.get("reasons") or [])}
    if trap.get("bad_rows_after_settle"):
        return {"reading": "confirmed", "why": f"{trap['bad_rows_after_settle']} DEGRADED or LOST rows from 3 s on"}
    return {"reading": "not_confirmed", "why": "grid20_k5 passes (error limits kept) with TRACKING only; one recording, one seed, 50 m LiDAR range in a 60 x 40 m yard: this does not show the trap is harmless in a larger world or with a longer range"}


def run(cmd, log, timeout):
    """Run cmd with its output in `log`; returns the exit code, or None on a timeout."""
    with open(log, "w") as handle:
        try:
            return subprocess.run(cmd, stdout=handle, stderr=subprocess.STDOUT, timeout=timeout).returncode
        except subprocess.TimeoutExpired:
            return None


def read_json(path):
    with open(path) as handle:
        return json.load(handle)


def run_case(case, rec, work, build_dir):
    """Compile, replay and evaluate one case; returns its record. Files go to work/cases/<name>/."""
    import scenarios
    dest = os.path.join(work, "cases", case["name"])
    shutil.rmtree(dest, ignore_errors=True)
    os.makedirs(dest)
    pcd = os.path.join(work, "pcd", pcd_name(case["density"], case["voxel"]))
    record = {**case, "pcd": os.path.basename(pcd), "sdf2map_points": pcd_points(pcd)}
    map_dir, run_dir, eval_dir = (os.path.join(dest, d) for d in ("map", "run", "eval"))
    compile_rc = run([os.path.join(build_dir, "tools", "map_compiler"), pcd, map_dir, *compiler_args(case)],
                     os.path.join(dest, "compile.log"), CASE_TIMEOUT_S)
    record["compile_exit"] = compile_rc
    if compile_rc != 0:
        record.update(verdict="miss", reasons=[f"map_compiler exit {compile_rc}"])
        return record
    record.update(map_stats(map_dir))
    record["config"] = derive_config(os.path.join(rec, "config"), os.path.join(dest, "config"), case["k"])
    record["config_equals_recording"] = same_files(os.path.join(rec, "config"), os.path.join(dest, "config"))
    cmd = [os.path.join(build_dir, "tools", "glim_localization_replay"), "--data", os.path.join(rec, "dataset"),
           "--config", os.path.join(dest, "config"), "--map", map_dir, "--out", run_dir, "--init-pose", *first_pose_args(rec)]
    replay_log = os.path.join(dest, "replay.log")
    record["replay_exit"] = run(cmd, replay_log, CASE_TIMEOUT_S)
    with open(replay_log, errors="replace") as handle:
        warned = [int(m.group(1)) for m in map(WARNING.search, handle) if m]
    record["tile_warning_logged"] = bool(warned)
    record["tile_warning_count"] = warned[0] if warned else None
    summary_path, frames_path = os.path.join(run_dir, "summary.json"), os.path.join(run_dir, "frames.csv")
    summary = read_json(summary_path) if os.path.isfile(summary_path) else {}
    record["tracking_ratio"] = summary.get("tracking_ratio")
    record["estimated_by_state"] = summary.get("estimated_by_state")
    if os.path.isfile(frames_path):
        with open(frames_path, newline="") as handle:
            record.update(frames_metrics(list(csv.DictReader(handle))))
    ate = rot = incomplete = None
    traj = os.path.join(run_dir, "traj_localization.txt")
    if os.path.isfile(traj) and os.path.isfile(frames_path):
        cmd = [sys.executable, os.path.join(REPO, "scripts", "evaluate.py"), "--est", traj, "--gt",
               os.path.join(rec, "dataset", "traj_gt.txt"), "--frames", frames_path, "--out", eval_dir, "--settle", f"{SETTLE_S:g}",
               "--max-trans", f"{MAX_TRANS_M:g}", "--max-rot-deg", f"{MAX_ROT_DEG:g}"]
        if record["replay_exit"] != 0 or not os.path.isfile(summary_path):
            cmd.append("--allow-incomplete")
        record["evaluate_exit"] = run(cmd, os.path.join(dest, "evaluate.log"), CASE_TIMEOUT_S)
        eval_json = os.path.join(eval_dir, "eval.json")
        if os.path.isfile(eval_json):
            ev = read_json(eval_json)
            errors = ev["errors"]
            ate, rot, incomplete = errors["ate_trans_m"]["max"], errors["ate_rot_deg"]["max"], ev["incomplete"]
            record.update(ate_rmse_m=errors["ate_trans_m"]["rmse"], ate_max_m=ate, rot_max_deg=rot,
                          eval_failures=ev["failures"])
    verdict, reasons = judge(record["replay_exit"], record["tracking_ratio"], ate, rot, incomplete)
    record.update(verdict=verdict, reasons=reasons)
    return record


def same_files(a, b):
    """True if the directories hold the same file names with the same bytes."""
    names = sorted(os.listdir(a))
    if names != sorted(os.listdir(b)):
        return False
    for name in names:
        with open(os.path.join(a, name), "rb") as fa, open(os.path.join(b, name), "rb") as fb:
            if fa.read() != fb.read():
                return False
    return True


def compare_with_stored(rec, base_dir):
    """[] if the base run equals the stored run (traj_localization.txt bytes, non-timing frames.csv columns, summary)."""
    import scenarios
    stored = os.path.join(rec, "run")
    if not os.path.isdir(stored):
        return ["the recording has no run/ to compare with"]
    return scenarios.compare_runs(stored, base_dir)


def fmt(value, spec):
    return "-" if value is None else format(value, spec)


def table(results):
    lines = ["| case | sdf2map points | tiles (max in radius) | k | verdict | ATE rmse / max [m] | rot max [deg] | inlier min / mean | states from 3 s | warning |",
             "| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |"]
    for name in CASE_NAMES:
        r = results["cases"].get(name)
        if r is None:
            continue
        states = ", ".join(f"{k} {v}" for k, v in sorted((r.get("states_after_settle") or {}).items())) or "-"
        warn = f"up to {r['tile_warning_count']}" if r.get("tile_warning_logged") else "no"
        lines.append(f"| {name} | {r.get('sdf2map_points', '-')} | {r.get('tiles', '-')} ({r.get('max_tiles_in_radius', '-')}) | {r['k']} | "
                     f"{r['verdict']}{' (' + '; '.join(r['reasons']) + ')' if r['reasons'] else ''} | "
                     f"{fmt(r.get('ate_rmse_m'), '.4f')} / {fmt(r.get('ate_max_m'), '.4f')} | {fmt(r.get('rot_max_deg'), '.3f')} | "
                     f"{fmt(r.get('inlier_min'), '.3f')} / {fmt(r.get('inlier_mean'), '.3f')} | {states} | {warn} |")
    return "\n".join(lines)


def write_results(work, results):
    results["tile_reading"] = tile_reading(results["cases"], results.get("base_vs_stored"))
    base = results.get("base_vs_stored")
    markdown = (table(results) + "\n\nbase against the stored run: "
                + ("not compared" if base is None else "identical" if not base else "DIFFERS: " + "; ".join(base)) + "\n"
                + f"tile reading (rule 5): {results['tile_reading']['reading']} ({results['tile_reading']['why']})\n")
    for name, text in (("results.json", json.dumps(results, indent=2) + "\n"), ("results.md", markdown)):
        with open(os.path.join(work, name + ".tmp"), "w") as handle:  # written whole, then moved over the old file
            handle.write(text)
        os.replace(os.path.join(work, name + ".tmp"), os.path.join(work, name))


def good_base(results):
    base = results["cases"].get("base")
    return bool(base) and base.get("verdict") == "pass" and results.get("base_vs_stored") == []


def main_run(args):
    out = os.path.abspath(args.out)
    check_recording(out)
    work = os.path.join(out, "map_sensitivity")
    names = args.cases or CASE_NAMES
    for name in names:
        case_by_name(name)
    names = sorted(set(names), key=CASE_NAMES.index)  # base first
    results_path = os.path.join(work, "results.json")
    results = read_json(results_path) if os.path.isfile(results_path) else {"cases": {}, "base_vs_stored": None}
    provenance = {"core_tree": os.environ.get("MAP_SENSITIVITY_CORE_TREE", ""), "image": os.environ.get("MAP_SENSITIVITY_IMAGE", "")}
    if "provenance" in results and results["provenance"] != provenance and not args.force:
        print(f"map_sensitivity: the results were made with {results['provenance']}, this is {provenance}: use --force", file=sys.stderr)
        return 2
    results["provenance"] = provenance
    start = time.monotonic()
    for name in names:
        if name != "base" and not good_base(results):  # also on a later call, before any other case
            print("map_sensitivity: no recorded base that passes and equals the stored run: run base first", file=sys.stderr)
            return 3
        if name in results["cases"] and not args.force:
            print(f"map_sensitivity: {name} has a result, not run again (--force)")
            continue
        if time.monotonic() - start > TOTAL_LIMIT_S:
            print("map_sensitivity: the time limit is used up; stopping", file=sys.stderr)
            return 4
        print(f"map_sensitivity: {name}", flush=True)
        record = run_case(case_by_name(name), out, work, args.build_dir)
        results["cases"][name] = record
        if name == "base":
            results["base_vs_stored"] = compare_with_stored(out, os.path.join(work, "cases", "base", "run"))
        write_results(work, results)
        print(f"map_sensitivity: {name}: {record['verdict']} {record['reasons']}", flush=True)
        if name == "base" and (results["base_vs_stored"] or record["verdict"] != "pass"):
            print(f"map_sensitivity: base differs from the stored run or misses: stopping ({results['base_vs_stored']})", file=sys.stderr)
            return 3
    return 0


def main(argv=None):
    argv = sys.argv[1:] if argv is None else list(argv)
    if argv[:1] == ["jobs"]:
        for name, density, voxel in sdf2map_jobs():
            print(name, f"{density:g}", f"{voxel:g}")
        return 0
    parser = argparse.ArgumentParser(prog="map_sensitivity.py run", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("out", help="out/<name> of the yard recording")
    parser.add_argument("cases", nargs="*", help=f"cases to run (default all): {', '.join(CASE_NAMES)}")
    parser.add_argument("--build-dir", default="/ws/build/core")
    parser.add_argument("--force", action="store_true", help="run a case again that has a result")
    if argv[:1] != ["run"]:
        parser.error("the command is `jobs` or `run`")
    args = parser.parse_intermixed_args(argv[1:])  # --force may stand between the recording and the cases
    try:
        return main_run(args)
    except (ValueError, KeyError) as error:
        print(f"map_sensitivity: {error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
