#!/usr/bin/env python3
"""Which setting the periodic stalls of the CPU odometry follow (docs/benchmark.md, "Not covered yet"; issue 80).

  stall_probe.py <out> <arm>...   run the named arms one after another, one replay each; <out> is a copy of a yard recording
                                  (dataset/, map/, config/, record.json, run/ of scripts/sim_eval.sh with SIM_WORLD=sim_eval_yard)
  stall_probe.py <out>            prints the stored results only

Nothing is compiled or re-recorded, and an arm that has a result is never run again. The base is run twice: if the stall
rows of the two runs differ, no arm is run (the stalls are then not deterministic and nothing here can read them).
A stall, fixed before any run: a frame whose t_odometry_ms is above 10 times the median of the run's estimated frames. Each
arm changes one key of one file against the recording's config. The yard's accuracy rule (tracking ratio at least 0.9, below
0.05 m and 1 deg from 3 s on) must hold for an arm to say anything about the stalls. Writes <out>/stall_probe/.
"""
import argparse
import csv
import datetime
import json
import os
import platform
import re
import shutil
import statistics
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, HERE)

import map_sensitivity as ms  # noqa: E402  (the yard's accuracy rule and the recording helpers)

STALL_FACTOR = 10.0
CONFIG_FILE = "config_odometry_localization_cpu.json"
TIMEOUT_S = 600.0

# arm -> the one key it changes in CONFIG_FILE. The base arms change nothing. Values are fixed before the runs.
ARMS = {
    "base_a": None, "base_b": None,
    "lru_50": ("lru_thresh", 50), "lru_1000": ("lru_thresh", 1000),
    "lag_3": ("smoother_lag", 3.0), "lag_8": ("smoother_lag", 8.0),
    "skip_10": ("isam2_relinearize_skip", 10),
}
BASES = ("base_a", "base_b")


def stall_rows(rows):
    """(rows above STALL_FACTOR times the median, median, p95, max) of the t_odometry_ms of the estimated frames.
    `rows` are frames.csv rows; a row number is the index of the frame in frames.csv (row 0 is the first frame)."""
    estimated = [(i, float(r["t_odometry_ms"])) for i, r in enumerate(rows) if r["result"] == "estimated"]
    times = sorted(t for _, t in estimated)
    if not times:
        return {"stall_rows": [], "num_stalls": 0, "median_ms": None, "p95_ms": None, "max_ms": None}
    median = statistics.median(times)
    stalls = [i for i, t in estimated if t > STALL_FACTOR * median]
    return {"stall_rows": stalls, "num_stalls": len(stalls), "median_ms": median,
            "p95_ms": times[min(len(times) - 1, int(0.95 * len(times)))], "max_ms": times[-1]}


def derive_config(src, dest, change):
    """Copy the config directory with every *num_threads key 1 and, unless `change` is None, (key, value) set in CONFIG_FILE.
    Returns {"threads": [...], "change": None or {file, key, old, new}}. The value must differ from the recorded one."""
    import scenarios
    threads = scenarios.one_thread_config(src, dest)
    if change is None:
        return {"threads": threads, "change": None}
    key, value = change
    path = os.path.join(dest, CONFIG_FILE)
    with open(path) as handle:
        text = handle.read()
    new = scenarios.set_config_values(text, {key: value})  # raises unless the key is there exactly once
    if new == text:
        raise RuntimeError(f"{key} is already {value}: the arm would not change anything")
    with open(path, "w") as handle:
        handle.write(new)
    return {"threads": threads, "change": {"file": CONFIG_FILE, "key": key, "new": value, "old": recorded_value(text, key)}}


def recorded_value(text, key):
    found = re.search(rf'"{re.escape(key)}"\s*:\s*([^,\n}}]+)', text)
    return found.group(1).strip() if found else None


def void_reason(change, config_text):
    """Why a key is not used by the CPU odometry with this config, or None. `lru_thresh` is parsed, but only the local model
    of use_keyframes has an LRU horizon (OdometryEstimationLocalizationCPU::init_local_model), so without it the key does nothing."""
    if change and change[0] == "lru_thresh" and re.search(r'"use_keyframes"\s*:\s*false', config_text):
        return "use_keyframes is false: lru_thresh is parsed but not used"
    return None


def reading(arms):
    """{"reading", "why", ...} from the stored arms. stop: the base runs do not agree. Otherwise the keys whose stall rows
    differ from the base (passing arms only; void arms are compared too: a difference there means the stalls are not read by this design)."""
    missing = [b for b in BASES if b not in arms]
    if missing:
        return {"reading": "incomplete", "why": f"{', '.join(missing)} not run"}
    for base in BASES:
        if arms[base]["verdict"] != "pass":
            return {"reading": "stop", "why": f"{base} misses the accuracy rule: {arms[base]['reasons']}"}
    base_rows = arms[BASES[0]]["stall_rows"]
    if arms[BASES[1]]["stall_rows"] != base_rows:
        return {"reading": "stop", "why": "the stall rows of the two base runs differ"}
    moved, same, broken, void = {}, [], [], []
    for name, change in ARMS.items():
        if change is None or name not in arms:
            continue
        record = arms[name]
        differs = record["stall_rows"] != base_rows
        if record["verdict"] != "pass":
            broken.append(name)
        elif record.get("void"):
            if differs:
                return {"reading": "stop", "why": f"{name} is void and its stall rows differ from the base"}
            void.append(name)
        elif differs:
            moved.setdefault(change[0], []).append(name)
        else:
            same.append(name)
    out = {"moved": moved, "same": same, "broken": broken, "void": void}
    if any(name not in arms for name in ARMS):
        return {"reading": "incomplete", "why": "an arm is not run", **out}
    if len(moved) == 1:
        return {"reading": "follows", "why": f"the stalls follow {next(iter(moved))} in this replay", **out}
    if not moved:
        return {"reading": "none", "why": "no arm moves the stall rows", **out}
    return {"reading": "several", "why": "several keys move the stall rows", **out}


def run_arm(name, out, work, build_dir):
    """Replay and evaluate one arm; returns its record. Files go to work/arms/<name>/."""
    change = ARMS[name]
    dest = os.path.join(work, "arms", name)
    shutil.rmtree(dest, ignore_errors=True)
    os.makedirs(dest)
    record = {"arm": name, "change": change, "load_avg": list(os.getloadavg()), "started_utc": _utc(),
              "host_load": os.environ.get("STALL_PROBE_LOAD")}
    config = os.path.join(dest, "config")
    record["config"] = derive_config(os.path.join(out, "config"), config, change)
    with open(os.path.join(config, CONFIG_FILE)) as handle:
        record["void"] = void_reason(change, handle.read())
    run_dir = os.path.join(dest, "run")
    record["argv"] = [os.path.join(build_dir, "tools", "glim_localization_replay"), "--data", os.path.join(out, "dataset"),
                      "--config", config, "--map", os.path.join(out, "map"), "--out", run_dir,
                      "--init-pose", *ms.first_pose_args(out)]
    record["replay_exit"] = ms.run(record["argv"], os.path.join(dest, "replay.log"), TIMEOUT_S)
    summary_path, frames_path = os.path.join(run_dir, "summary.json"), os.path.join(run_dir, "frames.csv")
    summary = ms.read_json(summary_path) if os.path.isfile(summary_path) else {}
    record["tracking_ratio"] = summary.get("tracking_ratio")
    record["wall_seconds"] = summary.get("wall_seconds")
    record.update(stall_rows([]))
    if os.path.isfile(frames_path):
        with open(frames_path, newline="") as handle:
            rows = list(csv.DictReader(handle))
        record.update(stall_rows(rows))
        record["states"] = sorted({r["state"] for r in rows})
    ate = rot = incomplete = None
    if os.path.isfile(frames_path) and os.path.isfile(os.path.join(run_dir, "traj_localization.txt")):
        command = [sys.executable, os.path.join(REPO, "scripts", "evaluate.py"), "--est",
                   os.path.join(run_dir, "traj_localization.txt"), "--gt", os.path.join(out, "dataset", "traj_gt.txt"),
                   "--frames", frames_path, "--out", os.path.join(dest, "eval"), "--settle", f"{ms.SETTLE_S:g}",
                   "--max-trans", f"{ms.MAX_TRANS_M:g}", "--max-rot-deg", f"{ms.MAX_ROT_DEG:g}"]
        if record["replay_exit"] != 0 or not summary:
            command.append("--allow-incomplete")
        record["evaluate_exit"] = ms.run(command, os.path.join(dest, "evaluate.log"), TIMEOUT_S)
        eval_path = os.path.join(dest, "eval", "eval.json")
        if os.path.isfile(eval_path):
            result = ms.read_json(eval_path)
            ate, rot = result["errors"]["ate_trans_m"]["max"], result["errors"]["ate_rot_deg"]["max"]
            incomplete = result["incomplete"]
            record.update(ate_rmse_m=result["errors"]["ate_trans_m"]["rmse"], ate_max_m=ate, rot_max_deg=rot)
    record["verdict"], record["reasons"] = ms.judge(record["replay_exit"], record["tracking_ratio"], ate, rot, incomplete)
    return record


def _utc():
    return datetime.datetime.now(datetime.timezone.utc).isoformat(timespec="seconds")


def provenance(out, build_dir):
    import scenarios
    libs = os.path.join(build_dir, "tools", "glim_localization_replay")
    return {"image": os.environ.get("STALL_PROBE_IMAGE", ""), "core_tree": os.environ.get("STALL_PROBE_CORE_TREE", ""),
            "commit": os.environ.get("STALL_PROBE_COMMIT", "") or scenarios.code_commit(),
            "replay_sha256": scenarios.file_sha256(libs) if os.path.isfile(libs) else None,
            "core_libraries_sha256": {f: scenarios.file_sha256(os.path.join(build_dir, f)) for f in sorted(os.listdir(build_dir)) if f.endswith(".so")} if os.path.isdir(build_dir) else {},
            "dataset_sha256": scenarios.tree_sha256(os.path.join(out, "dataset")), "map_sha256": scenarios.tree_sha256(os.path.join(out, "map")),
            "config_sha256": scenarios.tree_sha256(os.path.join(out, "config")), "machine": platform.machine(), "stall_factor": STALL_FACTOR}


def base_vs_stored(out):
    """[] if the base run equals the recording's stored run outside the timing columns (None: no stored run or no base)."""
    import scenarios
    stored, mine = os.path.join(out, "run"), os.path.join(out, "stall_probe", "arms", "base_a", "run")
    if not (os.path.isdir(stored) and os.path.isdir(mine)):
        return None
    return scenarios.compare_runs(stored, mine)


def write_results(work, results):
    results["reading"] = reading(results["arms"])
    path = os.path.join(work, "results.json")
    with open(path + ".tmp", "w") as handle:
        json.dump(results, handle, indent=2)
    os.replace(path + ".tmp", path)


def table(results):
    lines = ["| arm | change | verdict | stalls | median / p95 / max [ms] | stall rows |", "| --- | --- | --- | --- | --- | --- |"]
    for name in ARMS:
        record = results["arms"].get(name)
        if not record:
            continue
        change = "none" if record["change"] is None else f"{record['change'][0]} = {record['change'][1]}"
        note = " (void)" if record.get("void") else ""
        numbers = [record[k] for k in ("median_ms", "p95_ms", "max_ms")]
        times = "-" if None in numbers else "{:.1f} / {:.1f} / {:.1f}".format(*numbers)
        lines.append(f"| {name} | {change}{note} | {record['verdict']} | {record['num_stalls']} | {times} | {record['stall_rows']} |")
    return "\n".join(lines)


def main(argv=None):
    parser = argparse.ArgumentParser(prog="stall_probe.py", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("out", help="a copy of the yard recording")
    parser.add_argument("arms", nargs="*", choices=list(ARMS), metavar="arm", help=f"arms: {', '.join(ARMS)}")
    parser.add_argument("--build-dir", default="/ws/build/core")
    args = parser.parse_args(argv)
    out = os.path.abspath(args.out)
    try:
        ms.check_recording(out)
    except ValueError as error:
        print(f"stall_probe: {error}", file=sys.stderr)
        return 2
    work = os.path.join(out, "stall_probe")
    os.makedirs(work, exist_ok=True)
    results_path = os.path.join(work, "results.json")
    results = ms.read_json(results_path) if os.path.isfile(results_path) else {"arms": {}}
    for name in args.arms:
        if name in results["arms"]:
            print(f"stall_probe: {name} has a result; it is never run again", file=sys.stderr)
            return 3
        if name not in BASES:
            state = reading(results["arms"])
            if any(b not in results["arms"] for b in BASES) or state["reading"] == "stop":
                print(f"stall_probe: {name} needs both base runs with the same stall rows ({state['why']})", file=sys.stderr)
                return 3
        results.setdefault("provenance", provenance(out, args.build_dir))
        print(f"stall_probe: {name}", flush=True)
        record = run_arm(name, out, work, args.build_dir)
        results["arms"][name] = record
        if name == "base_a":
            results["base_vs_stored"] = base_vs_stored(out)
        write_results(work, results)
        print(f"stall_probe: {name}: {record['verdict']} {record['reasons']} stalls {record['num_stalls']} rows {record['stall_rows']}", flush=True)
    if not args.arms:
        print(table(results))
        print(json.dumps(results.get("reading", {}), indent=2))
    elif results.get("reading", {}).get("reading") == "stop":
        print(f"stall_probe: stop: {results['reading']['why']}", file=sys.stderr)
        return 3
    return 0


if __name__ == "__main__":
    sys.exit(main())
