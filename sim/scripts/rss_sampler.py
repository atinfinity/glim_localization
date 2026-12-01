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
Standard library only.
"""
import argparse
import csv
import json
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
    sub = parser.add_subparsers(dest="mode", required=True)
    p_run = sub.add_parser("run")
    p_run.add_argument("--out", required=True)
    p_run.add_argument("--interval", type=float, default=0.2)
    p_run.add_argument("command", nargs=argparse.REMAINDER)
    p_judge = sub.add_parser("judge")
    p_judge.add_argument("--samples", required=True)
    p_judge.add_argument("--frames", required=True)
    p_judge.add_argument("--out")
    p_judge.add_argument("--rule", choices=("long", "hour"), default="long")
    args = parser.parse_args(argv)
    if args.mode == "run":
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
