#!/usr/bin/env python3
"""Sample the resident memory of one process and judge whether it is bounded (docs/sim_eval.md, "Long run"; issue 80).

  rss_sampler.py run --out <samples.csv> [--interval 0.2] -- <command> [args...]
      starts the command itself (no shell in between, so the sampled process is the command), reads its VmRSS
      (and VmHWM, rchar) from /proc/<pid> every <interval> wall seconds until it exits, writes the samples and
      <samples.csv>.json (command, pid, interval, sample count, exit code) and exits with the command's code.
      Where there is no /proc (macOS) the RSS comes from `ps` and the other columns are empty.
  rss_sampler.py judge --samples <samples.csv> --frames <frames.csv> [--out <judge.json>] [--rule long|hour]
      puts the samples on the data time of the replay and applies a rule: "long" (default, below) or "hour" (the
      second rule, below).

The replay runs faster than the data, so the sample times are wall times and the rule is in data seconds. A sample
at wall time w is placed at the stamp of the frame whose cumulative processing time (t_load + t_preprocess +
t_odometry of frames.csv) equals w - w0, where w0 = (the wall length of the run) - (the sum of those times), that
is, all the time outside the frames (start, end) counts as before the first frame. It is an estimate; `judge`
reports w0 and the run length so that it can be judged.

The rule (fixed before the first long run): the RSS series is the median of the samples in each data second. The
level at a time t is the median of the series over the 10 s ending at t. Bounded = the level at 600 s is within
10 % of the level at 120 s, and no rise from one 10 s window median to the next above 5 % in the last 300 s.
Otherwise "grows", with the slope of a least-squares line over the series from 120 s on, in MiB per minute.

The second rule, "hour" (fixed before the 3600 s recording; issue 80): the blocks are by data time, with the placement
above (BLOCK_S = 600 s each: seconds 0..599, 600..1199, ... of the stamps relative to the first frame), six blocks for a
3600 s run. The value of a block is the maximum of the per-second series in it (each second the median of its
samples, as above). "Grows" = the last block value is more than 10 % above the first AND at least 4 of the 5 steps
from one block value to the next go up (strictly); otherwise "bounded" (over the length of the run). A series that
does not reach 3590 s is "no_data". Prediction: bounded (the rise of the first 10 min is the allocator filling up).

The third mode, "judge-node" (issue 146, docs/sim_eval.md "Node memory"), judges the ROS 2 node of a benchmark run
(sim/scripts/bench_run.sh) with the "hour" rule above, unchanged, on a series that is already in data time: the node is
fed at rate 1.0, so a sample's data time is its monotonic time minus the receive time of the first cloud (times --rate
when the player ran slower: 0.5 is half a data second per wall second). Block 0 starts at the first cloud. Only the RSS of the node executable is judged.
A run is "invalid" (never "bounded") with the reasons listed unless every block holds: at least 95 % of its scans have
a pose, p95 of the latency below 100 ms, no LOST in the diagnostics (sim/scripts/diag_log.py), samples and diagnostics
present, and the whole run has ATE of at most 0.1 m and 1 deg, the node did not exit, and the run reaches the end.
Mode "pilot" is one block of 300 s and has only that gate ("pilot_pass" or "invalid"). Exit code: 0 bounded or
pilot_pass, 1 grows, 3 invalid. Standard library only.
"""
import argparse
import bisect
import csv
import json
import math
import os
import statistics
import subprocess
import sys
import time

REF_S = 120.0
END_S = 600.0
LEVEL_WINDOW_S = 10.0
LAST_S = 300.0
LEVEL_TOLERANCE = 0.10
STEP_LIMIT = 0.05
BLOCK_S = 600
HOUR_BLOCKS = 6
HOUR_RISE = 0.10
HOUR_STEPS_UP = 4
HOUR_MIN_END_S = 3590
FIELDS = ("wall_s", "vm_rss_kib", "vm_hwm_kib", "rchar")


def read_process(pid):
    """(vm_rss_kib, vm_hwm_kib, rchar) of a process, None for what is not available; None if it is gone."""
    status = f"/proc/{pid}/status"
    if os.path.exists(status):
        try:
            values = {}
            for line in open(status):
                key, _, rest = line.partition(":")
                if key in ("VmRSS", "VmHWM"):
                    values[key] = int(rest.split()[0])
            rchar = None
            try:
                for line in open(f"/proc/{pid}/io"):
                    if line.startswith("rchar:"):
                        rchar = int(line.split()[1])
            except OSError:
                pass
        except OSError:
            return None
        if "VmRSS" not in values:  # a zombie has no VmRSS
            return None
        return values["VmRSS"], values.get("VmHWM"), rchar
    done = subprocess.run(["ps", "-o", "rss=", "-p", str(pid)], capture_output=True, text=True)
    text = done.stdout.strip()
    return (int(text), None, None) if done.returncode == 0 and text else None


def run(out, interval, command):
    """Start command, sample it until it exits; returns its exit code."""
    start = time.monotonic()
    process = subprocess.Popen(command)
    rows = []
    while process.poll() is None:
        reading = read_process(process.pid)
        if reading is not None:
            rows.append((time.monotonic() - start, *reading))
        time.sleep(interval)
    wall = time.monotonic() - start
    with open(out, "w", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(FIELDS)
        for row in rows:
            writer.writerow(["%.3f" % row[0]] + ["" if v is None else v for v in row[1:]])
    with open(out + ".json", "w") as handle:
        json.dump({"command": command, "pid": process.pid, "interval_s": interval, "samples": len(rows),
                   "wall_s": wall, "exit_code": process.returncode, "source": "proc" if os.path.exists("/proc/self/status") else "ps"},
                  handle, indent=2)
    return process.returncode


def read_samples(path):
    with open(path, newline="") as handle:
        return [(float(r["wall_s"]), int(r["vm_rss_kib"])) for r in csv.DictReader(handle)]


def read_frames(path):
    """(stamp_s, processing seconds) per row of frames.csv."""
    with open(path, newline="") as handle:
        return [(int(r["stamp_ns"]) * 1e-9, (float(r["t_load_ms"]) + float(r["t_preprocess_ms"]) + float(r["t_odometry_ms"])) * 1e-3)
                for r in csv.DictReader(handle)]


def to_data_time(samples, frames, wall_total):
    """[(data_s, rss_kib)]: each sample placed at the stamp of the frame being processed; (series, w0)."""
    work = sum(t for _, t in frames)
    w0 = max(0.0, wall_total - work)
    ends, acc = [], 0.0
    for _, t in frames:
        acc += t
        ends.append(acc)
    out, k = [], 0
    for wall, rss in samples:
        elapsed = wall - w0
        if elapsed < 0:
            continue
        while k < len(ends) - 1 and ends[k] < elapsed:
            k += 1
        out.append((frames[k][0] - frames[0][0], rss))
    return out, w0


def per_second(series):
    """[(second, median rss)] for every data second that has a sample."""
    bins = {}
    for t, rss in series:
        bins.setdefault(int(t), []).append(rss)
    return [(s, statistics.median(v)) for s, v in sorted(bins.items())]


def level(seconds, t):
    """Median of the per-second series over the LEVEL_WINDOW_S seconds ending at t; None if there is none."""
    window = [v for s, v in seconds if t - LEVEL_WINDOW_S < s + 1 <= t]
    return statistics.median(window) if window else None


def slope_mib_per_min(seconds, from_s):
    pts = [(s, v) for s, v in seconds if s >= from_s]
    if len(pts) < 2:
        return None
    mx, my = statistics.mean(p[0] for p in pts), statistics.mean(p[1] for p in pts)
    den = sum((x - mx) ** 2 for x, _ in pts)
    return sum((x - mx) * (y - my) for x, y in pts) / den / 1024.0 * 60.0 if den else None


def add_levels(result, seconds):
    """The levels (MiB) at 10, 20, 30, 60, 120, 240, 360, 480 and 600 s, None where the series is shorter."""
    for t in (10, 20, 30, 60, 120, 240, 360, 480, 600):
        value = level(seconds, t)
        result[f"level_{t}s_mib"] = None if value is None else value / 1024.0


def judge_series(seconds):
    """The rule on a per-second series [(second, kib)] covering at least END_S seconds. Returns a dict."""
    ref, end = level(seconds, REF_S), level(seconds, END_S)
    if ref is None or end is None:
        result = {"outcome": "no_data", "reason": "the series does not cover %d s" % END_S}
        add_levels(result, seconds)
        return result
    ratio = end / ref - 1.0
    steps = []
    t = END_S - LAST_S + LEVEL_WINDOW_S
    while t <= END_S:
        a, b = level(seconds, t - LEVEL_WINDOW_S), level(seconds, t)
        if a is not None and b is not None:
            steps.append((t, b / a - 1.0))
        t += LEVEL_WINDOW_S
    worst = max(steps, key=lambda s: s[1]) if steps else (None, None)
    level_ok = abs(ratio) <= LEVEL_TOLERANCE
    steps_ok = bool(steps) and worst[1] <= STEP_LIMIT
    result = {
        "outcome": "bounded" if level_ok and steps_ok else "grows",
        "level_ref_mib": ref / 1024.0, "level_end_mib": end / 1024.0, "end_over_ref": ratio,
        "level_ok": level_ok, "steps_ok": steps_ok, "steps": len(steps),
        "largest_step": worst[1], "largest_step_at_s": worst[0],
        "slope_mib_per_min_from_ref": slope_mib_per_min(seconds, REF_S),
    }
    add_levels(result, seconds)
    return result


def judge_hour(seconds):
    """The second rule on a per-second series [(second, kib)]: the maximum of each block of BLOCK_S data seconds."""
    if not seconds or seconds[-1][0] < HOUR_MIN_END_S:
        return {"outcome": "no_data", "reason": "the series does not reach %d s" % HOUR_MIN_END_S}
    blocks = [[v for s, v in seconds if b * BLOCK_S <= s < (b + 1) * BLOCK_S] for b in range(HOUR_BLOCKS)]
    if not all(blocks):
        return {"outcome": "no_data", "reason": "a block of %d s has no sample" % BLOCK_S}
    maxima = [max(b) for b in blocks]
    ratio = maxima[-1] / maxima[0] - 1.0
    up = [b > a for a, b in zip(maxima, maxima[1:])]
    grows = ratio > HOUR_RISE and sum(up) >= HOUR_STEPS_UP
    return {"outcome": "grows" if grows else "bounded", "block_max_mib": [m / 1024.0 for m in maxima],
            "last_over_first": ratio, "steps_up": sum(up), "steps": len(up), "rise_ok": ratio <= HOUR_RISE,
            "block_median_mib": [statistics.median(b) / 1024.0 for b in blocks]}


NODE_MODES = {"hour": (BLOCK_S, HOUR_BLOCKS), "pilot": (300, 1)}  # block length [data s], number of blocks
NODE_POSE_PERCENT = 95
NODE_P95_MS = 100.0
NODE_ATE_TRANS_M = 0.1
NODE_ATE_ROT_DEG = 1.0
NODE_STAMP_TOL_NS = 1000000
NODE_END_SLACK_S = 10
NODE_MAX_GAP_S = 10  # in every block: the largest gap of RSS samples, diagnostics entries and clouds, edges included


class Invalid(Exception):
    """A file of the run is missing or malformed: the run is invalid, with this reason."""


def read_columns(path, columns):
    """Rows of a CSV as tuples of int/float for the named columns; Invalid for a missing file or column."""
    try:
        with open(path, newline="") as handle:
            reader = csv.DictReader(handle)
            missing = [c for c in columns if c not in (reader.fieldnames or [])]
            if missing:
                raise Invalid(f"{os.path.basename(path)} has no column {', '.join(missing)}")
            return [tuple(int(row[c]) for c in columns) for row in reader]
    except OSError as error:
        raise Invalid(f"cannot read {os.path.basename(path)}: {error.strerror}")
    except (ValueError, TypeError):
        raise Invalid(f"{os.path.basename(path)} has a row that is not numbers")


def read_node_run(run_dir):
    """{"rss": [(monotonic ns, kB)], "clouds": [(stamp, recv)], "poses": [(stamp, recv)], "node_exited": bool}."""
    try:
        with open(os.path.join(run_dir, "resources.json")) as handle:
            resources = json.load(handle)
        rss = [(int(ns), int(kb)) for ns, kb in resources["rss_kb"] if kb is not None]
    except OSError:
        raise Invalid("resources.json is missing (the run is not complete)")
    except (ValueError, KeyError, TypeError):
        raise Invalid("resources.json has no usable rss_kb series")
    return {"rss": rss, "node_exited": bool(resources.get("node_exited")),
            "clouds": read_columns(os.path.join(run_dir, "clouds.csv"), ("stamp_ns", "recv_ns")),
            "poses": read_columns(os.path.join(run_dir, "poses.csv"), ("stamp_ns", "recv_ns"))}


def read_diag(path):
    """Entries of the diagnostics log (diag_log.py), one JSON object per line: recv_ns and state / received / missing_by_stamp."""
    entries = []
    try:
        with open(path) as handle:
            for line in handle:
                if line.strip():
                    entry = json.loads(line)
                    entries.append(dict(entry, recv_ns=int(entry["recv_ns"])))
    except OSError:
        raise Invalid("the diagnostics log is missing")
    except (ValueError, KeyError, TypeError):
        raise Invalid("the diagnostics log has a line that is not an entry")
    return sorted(entries, key=lambda e: e["recv_ns"])


def read_ate(path):
    """(max translation error [m], max rotation error [deg]) of an evaluate.py eval.json."""
    try:
        with open(path) as handle:
            errors = json.load(handle)["errors"]
        return float(errors["ate_trans_m"]["max"]), float(errors["ate_rot_deg"]["max"])
    except OSError:
        raise Invalid("eval.json is missing")
    except (ValueError, KeyError, TypeError):
        raise Invalid("eval.json has no ATE maxima")


def pose_receive_times(clouds, poses, tol_ns=NODE_STAMP_TOL_NS):
    """For every cloud, in the order of its stamp: (stamp, recv_ns, receive time of its pose or None). A pose belongs to the
    cloud of the nearest stamp within tol_ns, each cloud takes the first pose that arrives (as compare_methods.latency)."""
    ordered = sorted(clouds)
    stamps = [c[0] for c in ordered]
    taken = {}
    for stamp, recv in poses:
        i = bisect.bisect_left(stamps, stamp)
        near = [j for j in (i - 1, i) if 0 <= j < len(stamps)]
        best = min(near, key=lambda j: abs(stamps[j] - stamp)) if near else None
        if best is not None and abs(stamps[best] - stamp) <= tol_ns and best not in taken:
            taken[best] = recv
    return [(c[0], c[1], taken.get(i)) for i, c in enumerate(ordered)]


def percentile(values, q):
    """Linear interpolation between the closest ranks (numpy's default)."""
    v = sorted(values)
    k = (len(v) - 1) * q / 100.0
    lo = int(math.floor(k))
    hi = min(lo + 1, len(v) - 1)
    return v[lo] + (v[hi] - v[lo]) * (k - lo)


def largest_gap(times, lo, hi):
    """The largest gap of the sorted times inside [lo, hi), counting the two edges of the interval as points."""
    pts = [lo] + sorted(t for t in times if lo <= t < hi) + [hi]
    return max(b - a for a, b in zip(pts, pts[1:]))


def judge_node(run, diag, ate, mode="hour", rate=1.0):
    """The rule and the validity gate on one run (see the docstring). Returns a dict with "outcome" and "reasons"."""
    block_s, count = NODE_MODES[mode]
    total = block_s * count
    reasons = []
    result = {"mode": mode, "rate": rate, "block_s": block_s, "blocks": [], "reasons": reasons}
    if not run["clouds"]:
        reasons.append("the run has no clouds")
        result["outcome"] = "invalid"
        return result
    origin = min(r for _, r in run["clouds"])
    data_t = lambda ns: (ns - origin) / 1e9 * rate
    if run["node_exited"]:
        reasons.append("the node exited during the run")
    if not all(math.isfinite(v) for v in ate):
        reasons.append(f"ATE is not a finite number ({ate[0]}, {ate[1]})")
    final_counted = [e for e in diag if e.get("received") is not None]
    if any(b["received"] < a["received"] for a, b in zip(final_counted, final_counted[1:])):
        reasons.append("the received count of the diagnostics goes backwards (the node restarted?)")
    final = final_counted[-1] if final_counted else None
    result["received_total"] = final["received"] if final else None
    result["missing_by_stamp_total"] = final.get("missing_by_stamp") if final else None
    rss_times = [data_t(ns) for ns, _ in run["rss"]]
    cloud_times = [data_t(recv) for _, recv in run["clouds"]]
    diag_times = [data_t(e["recv_ns"]) for e in diag]
    series = [(data_t(ns), kb) for ns, kb in run["rss"] if data_t(ns) >= 0]
    seconds = per_second(series)
    paired = pose_receive_times(run["clouds"], run["poses"])
    scans = [(data_t(recv), pose) for _, recv, pose in paired]
    last_scan = max(t for t, _ in scans)
    last_rss = seconds[-1][0] if seconds else 0
    if last_scan < total - NODE_END_SLACK_S or last_rss < total - NODE_END_SLACK_S:
        reasons.append(f"short run: the last cloud is at {last_scan:.0f} s and the last RSS sample at {last_rss} s of {total} s")
    latencies = [(t, (pose - recv) * 1e-6) for (t, _), (_, recv, pose) in zip(scans, paired) if pose is not None]
    previous = 0
    for b in range(count):
        lo, hi = b * block_s, (b + 1) * block_s
        in_block = [pose for t, pose in scans if lo <= t < hi]
        lat = [ms for t, ms in latencies if lo <= t < hi]
        values = [v for s, v in seconds if lo <= s < hi]
        entries = [e for e in diag if lo <= data_t(e["recv_ns"]) < hi]
        states = [e["state"] for e in entries if "state" in e]
        # the last block takes the FINAL entry of the log, the others the last one before their end
        counted = [e for e in final_counted if b == count - 1 or data_t(e["recv_ns"]) < hi]
        received = counted[-1]["received"] if counted else None
        block = {"block": b, "scans": len(in_block), "scans_with_pose": sum(p is not None for p in in_block),
                 "rss_max_mib": max(values) / 1024.0 if values else None, "rss_seconds": len(values),
                 "latency_p95_ms": percentile(lat, 95) if lat else None, "lost_states": states.count("LOST"),
                 "states_seen": len(states), "received_total": received,
                 "received_in_block": None if received is None else received - previous,
                 "missing_by_stamp_total": counted[-1].get("missing_by_stamp") if counted else None}
        previous = received if received is not None else previous
        result["blocks"].append(block)
        if not in_block:
            reasons.append(f"block {b}: no scan")
        elif block["scans_with_pose"] * 100 < NODE_POSE_PERCENT * len(in_block):
            reasons.append(f"block {b}: {block['scans_with_pose']} of {len(in_block)} scans have a pose (below {NODE_POSE_PERCENT} %)")
        if not values:
            reasons.append(f"block {b}: no RSS sample")
        if not lat:
            reasons.append(f"block {b}: no latency (no scan with a pose)")
        elif not block["latency_p95_ms"] < NODE_P95_MS:
            reasons.append(f"block {b}: latency p95 {block['latency_p95_ms']:.1f} ms is not below {NODE_P95_MS:.0f} ms")
        if not states:
            reasons.append(f"block {b}: no status in the diagnostics")
        if block["lost_states"]:
            reasons.append(f"block {b}: the status was LOST {block['lost_states']} times")
        if received is None:
            reasons.append(f"block {b}: no received count in the diagnostics")
        for what, times in (("RSS samples", rss_times), ("diagnostics entries", diag_times), ("clouds", cloud_times)):
            gap = largest_gap(times, lo, hi)
            block["largest_gap_" + what.split()[0].lower() + "_s"] = gap
            if gap > NODE_MAX_GAP_S:
                reasons.append(f"block {b}: a gap of {gap:.1f} s between {what} (edges included, limit {NODE_MAX_GAP_S} s)")
    if ate[0] > NODE_ATE_TRANS_M or ate[1] > NODE_ATE_ROT_DEG:
        reasons.append(f"ATE max {ate[0]:.4f} m / {ate[1]:.3f} deg is above {NODE_ATE_TRANS_M} m / {NODE_ATE_ROT_DEG} deg")
    result["ate_max_m_deg"] = list(ate)
    if reasons:
        result["outcome"] = "invalid"
    elif mode == "pilot":
        result["outcome"] = "pilot_pass"
    else:
        rule = judge_hour(seconds)
        result["hour"] = rule
        result["outcome"] = rule["outcome"]
    return result


def judge(samples_path, frames_path, rule="long"):
    samples = read_samples(samples_path)
    frames = read_frames(frames_path)
    info = json.load(open(samples_path + ".json")) if os.path.exists(samples_path + ".json") else {}
    wall_total = info.get("wall_s", samples[-1][0] if samples else 0.0)
    series, w0 = to_data_time(samples, frames, wall_total)
    seconds = per_second(series)
    result = judge_hour(seconds) if rule == "hour" else judge_series(seconds)
    result.update(samples=len(samples), data_s=frames[-1][0] - frames[0][0] if frames else 0.0,
                  wall_s=wall_total, w0_s=w0, frame_work_s=sum(t for _, t in frames),
                  peak_mib=max((v for _, v in samples), default=0) / 1024.0,
                  first_mib=samples[0][1] / 1024.0 if samples else None)
    result["series_per_second_mib"] = [[s, v / 1024.0] for s, v in seconds]
    return result


def main(argv):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="verb", required=True)
    p_run = sub.add_parser("run")
    p_run.add_argument("--out", required=True)
    p_run.add_argument("--interval", type=float, default=0.2)
    p_run.add_argument("command", nargs=argparse.REMAINDER)
    p_judge = sub.add_parser("judge")
    p_judge.add_argument("--samples", required=True)
    p_judge.add_argument("--frames", required=True)
    p_judge.add_argument("--out")
    p_judge.add_argument("--rule", choices=("long", "hour"), default="long")
    p_node = sub.add_parser("judge-node")
    p_node.add_argument("--run", required=True, help="a run directory of bench_run.sh (resources.json, clouds.csv, poses.csv)")
    p_node.add_argument("--diag", required=True, help="the log of sim/scripts/diag_log.py")
    p_node.add_argument("--eval", required=True, help="eval.json of scripts/evaluate.py for the run")
    p_node.add_argument("--mode", choices=sorted(NODE_MODES), default="hour")
    p_node.add_argument("--rate", type=float, default=1.0, help="the playback rate (data seconds per wall second; 0.5 = half speed)")
    p_node.add_argument("--out")
    args = parser.parse_args(argv)
    if args.verb == "judge-node":
        if not args.rate > 0:
            parser.error("--rate must be positive")
        try:
            result = judge_node(read_node_run(args.run), read_diag(args.diag), read_ate(args.eval), args.mode, args.rate)
        except Invalid as error:
            result = {"outcome": "invalid", "reasons": [str(error)], "blocks": []}
        print(json.dumps(result, indent=2))
        if args.out:
            with open(args.out, "w") as handle:
                json.dump(result, handle, indent=2)
        return {"bounded": 0, "pilot_pass": 0, "grows": 1}.get(result["outcome"], 3)
    if args.verb == "run":
        command = args.command[1:] if args.command[:1] == ["--"] else args.command
        if not command or args.interval <= 0:
            parser.error("a command after -- and a positive --interval are required")
        return run(args.out, args.interval, command)
    result = judge(args.samples, args.frames, args.rule)
    text = json.dumps({k: v for k, v in result.items() if k != "series_per_second_mib"}, indent=2)
    print(text)
    if args.out:
        with open(args.out, "w") as handle:
            json.dump(result, handle, indent=2)
    return 0 if result["outcome"] == "bounded" else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
