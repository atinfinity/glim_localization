#!/usr/bin/env python3
"""Helpers of bias_offset_eval.sh (issue #99): the run table, configs, replay arguments, gap times and the summary.

Pure Python (no numpy), so the tests run anywhere. Subcommands print what the shell script reads; see its header.
"""
import argparse
import bisect
import csv
import json
import math
import os
import re
import sys

OFFSETS = {"acc": ("acc_x", 0.2), "gyro": ("gyro_z", 0.02)}  # channel of imu.csv, value (m/s^2, rad/s)
CHANNELS = ("acc_x", "acc_y", "acc_z", "gyro_x", "gyro_y", "gyro_z")  # imu.csv and bias.csv columns 1..6
NOISE_KEYS = ("imu_bias_noise_acc", "imu_bias_noise_gyro")  # config_sensors.json, scaled together
NOISES = (1, 100, 1000)
# The void lines of the frozen rule (#99): R1 range and frames, R10 repeat, R11/R12 against R1, imu.csv offset
R1_ATE_RANGE, R1_FRAMES, REPEAT_TOL, BIAS_TOL, MEAN_TOL = (0.30, 0.36), 1911, 0.001, 0.005, 1e-6
O_FRAMES = 302  # frames of the OS1 tail, all estimated in the rule's O runs


def table(suite):
    """[(id, offset, noise, imu_bias, gaps)] of a suite: R (Marketplace) or O (OS1 tail)."""
    if suite == "O":
        return [(f"O{k + 1}", "none", n, False, False) for k, n in enumerate(NOISES)]
    rows = [(f"R{3 * i + k + 1}", o, n, False, False) for i, o in enumerate(("none", "acc", "gyro")) for k, n in enumerate(NOISES)]
    rows += [("R10", "none", 1, False, False), ("R11", "acc", 1, True, False), ("R12", "gyro", 1, True, False)]
    rows += [(f"R{13 + 3 * i + k}", o, n, False, True) for i, o in enumerate(("none", "acc")) for k, n in enumerate(NOISES)]
    return rows


def offset_vector(offset):
    vector = [0.0] * 6
    if offset != "none":
        channel, value = OFFSETS[offset]
        vector[CHANNELS.index(channel)] = value
    return vector


def edit_sensors(text, noise, bias):
    """config_sensors.json text with both bias noises times noise and bias added to imu_bias (set if absent)."""
    for key in NOISE_KEYS:
        text, n = re.subn(r'("%s"\s*:\s*)([^,\s}]+)' % key, lambda m: m.group(1) + "%.12g" % (float(m.group(2)) * noise), text)
        if n != 1:
            raise ValueError(f"{key} not found once in config_sensors.json")
    if any(bias):
        match = re.search(r'"imu_bias"\s*:\s*\[([^\]]*)\]', text)
        if match:
            old = [float(v) for v in match.group(1).split(",")]
            new = ", ".join(repr(a + b) for a, b in zip(old, bias))
            text = text[: match.start()] + '"imu_bias": [%s]' % new + text[match.end() :]
        else:
            text, n = re.subn(r'("sensors"\s*:\s*\{)', r'\1\n    "imu_bias": [%s],' % ", ".join(map(repr, bias)), text)
            if n != 1:
                raise ValueError('"sensors" not found once in config_sensors.json')
    return text


def replay_argv(base_args, data, config, out):
    """The options of a base replay (replay_args.json argv) with --data, --config and --out replaced."""
    argv, new = list(base_args["argv"][1:]), {"--data": data, "--config": config, "--out": out}
    for option, value in new.items():
        if argv.count(option) != 1:
            raise ValueError(f"the base replay has {option} {argv.count(option)} times")
        argv[argv.index(option) + 1] = value
    return argv


def strip_comments(text):
    """JSON text without the // comment lines of the GLIM configs."""
    return re.sub(r"(?m)^\s*//.*$", "", text)


def base_inputs(base_dir):
    """(data, config, map, sensors file name) of a base replay; paths must be absolute and exist."""
    args = json.load(open(os.path.join(base_dir, "replay_args.json")))
    argv = args["argv"]
    paths = []
    for key in ("data", "config", "map"):
        values = [args[key]] + [argv[k + 1] for k, a in enumerate(argv[:-1]) if a == "--" + key]
        relative = [v for v in values if not os.path.isabs(v)]
        if relative:
            raise ValueError(f"the base replay has a relative --{key} {relative[0]}; rerun it with absolute paths")
        if not os.path.exists(args[key]):
            raise ValueError(f"--{key} {args[key]} of the base replay does not exist")
        paths.append(os.path.realpath(args[key]))
    config = json.loads(strip_comments(open(os.path.join(paths[1], "config.json")).read()))
    sensors = config.get("global", {}).get("config_sensors")
    if not isinstance(sensors, str) or not os.path.isfile(os.path.join(paths[1], sensors)):
        raise ValueError(f"config.json of {paths[1]} names no existing config_sensors file")
    return paths + [sensors]


def read_tum(path):
    rows = [line.split() for line in open(path) if line.strip() and not line.startswith("#")]
    return [(float(r[0]), [float(v) for v in r[1:4]]) for r in rows]


def pose_at(traj, stamp, tol=0.01):
    """Position of the pose nearest to stamp (traj sorted), or None beyond tol seconds."""
    k = bisect.bisect_left([t for t, _ in traj], stamp)
    near = [traj[i] for i in (k - 1, k) if 0 <= i < len(traj)]
    best = min(near, key=lambda p: abs(p[0] - stamp), default=None)
    return best[1] if best and abs(best[0] - stamp) <= tol else None


def gap_starts(gt, start, times, end, min_speed=2.0, step=10.0, window=1.0):
    """Gap times [s from start], each moved by step until the truth speed over its first window is above min_speed."""
    out = []
    for t in times:
        while True:
            a, b = pose_at(gt, start + t, 0.1), pose_at(gt, start + t + window, 0.1)
            if a is not None and b is not None and math.dist(a, b) / window > min_speed:
                break
            t += step
            if t + window > end - start:
                raise ValueError(f"no gap time with speed above {min_speed} m/s from {out or times}")
        if out and t <= out[-1] + window:
            raise ValueError(f"gap times {out + [t]} are not apart")
        out.append(t)
    return out


def gap_errors(removed_ns, kept_ns, est, gt, after=1.0):
    """Max translation error of the estimates in the after seconds that follow each gap (consecutive removed frames)."""
    ends = {}
    for stamp in sorted(removed_ns):
        ends[bisect.bisect_left(kept_ns, stamp)] = stamp
    errors = []
    for end in sorted(ends.values()):
        lo = end * 1e-9
        values = [math.dist(p, g) for t, p in est if lo < t <= lo + after for g in [pose_at(gt, t)] if g is not None]
        errors.append(max(values) if values else None)
    return errors


def channel_means(path):
    with open(path) as handle:
        rows = list(csv.reader(handle))[1:]
    return [math.fsum(float(r[k]) for r in rows) / len(rows) for k in range(1, 7)]


def read_status(path):
    """{replay_exit, evaluate_exit} of a <run>.status file (None if missing or not run)."""
    status = {"replay_exit": None, "evaluate_exit": None}
    if os.path.isfile(path):
        for line in open(path):
            key, _, value = line.strip().partition(" ")
            if key in status and value != "-":
                status[key] = int(value)
    return status


def read_run(run_dir):
    """Metrics of one run directory: exit codes (<run>.status), whether it finished (summary.json), eval.json,
    frames.csv counts and the last bias.csv row (None if missing)."""
    result = {**read_status(run_dir + ".status"), "complete": os.path.isfile(os.path.join(run_dir, "summary.json")),
              "ate_trans_rmse_m": None, "ate_rot_rmse_deg": None, "rpe_trans_rmse_m": None, "results": {}, "states": {}, "bias_end": None}
    path = os.path.join(run_dir, "eval.json")
    if os.path.isfile(path):
        errors = json.load(open(path))["errors"]
        for key, name in (("ate_trans_rmse_m", "ate_trans_m"), ("ate_rot_rmse_deg", "ate_rot_deg"), ("rpe_trans_rmse_m", "rpe_trans_m")):
            result[key] = errors[name]["rmse"]
    path = os.path.join(run_dir, "frames.csv")
    if os.path.isfile(path):
        for row in csv.DictReader(open(path)):
            result["results"][row["result"]] = result["results"].get(row["result"], 0) + 1
            if row["result"] == "estimated":
                result["states"][row["state"]] = result["states"].get(row["state"], 0) + 1
    path = os.path.join(run_dir, "bias.csv")
    rows = list(csv.reader(open(path)))[1:] if os.path.isfile(path) else []
    result["bias_end"] = [float(v) for v in rows[-1][1:7]] if rows else None
    return result


def shares(rows, runs):
    """(bias at the end of the offset run - of the no-offset run with the same noise and gaps) / offset, per run id."""
    out = {}
    for rid, offset, noise, _, gaps in rows:
        pair = next((r[0] for r in rows if r[1] == "none" and r[2] == noise and r[4] == gaps), None)
        if offset == "none" or pair is None or None in (runs[rid]["bias_end"], runs[pair]["bias_end"]):
            continue
        channel, value = OFFSETS[offset]
        k = CHANNELS.index(channel)
        out[rid] = (runs[rid]["bias_end"][k] - runs[pair]["bias_end"][k]) / value
    return out


def void_checks(runs, means):
    """[(check, ok, detail)] of the void lines; means: {offset: (source means, derived means)}."""
    r1, r10 = runs["R1"], runs["R10"]
    ate = lambda r: r["ate_trans_rmse_m"] if r["ate_trans_rmse_m"] is not None else math.nan  # noqa: E731
    checks = [
        ("R10 repeats R1", abs(ate(r10) - ate(r1)) <= REPEAT_TOL and (r10["results"], r10["states"]) == (r1["results"], r1["states"]),
         f"ATE {ate(r1):.4f} / {ate(r10):.4f} m, counts {r1['results']} {r1['states']} / {r10['results']} {r10['states']}"),
        ("R1 in range", R1_ATE_RANGE[0] <= ate(r1) <= R1_ATE_RANGE[1] and r1["results"].get("estimated") == R1_FRAMES,
         f"ATE {ate(r1):.4f} m in {R1_ATE_RANGE}, estimated {r1['results'].get('estimated')} of {R1_FRAMES}"),
    ]
    for label, (source, derived) in sorted(means.items()):
        want = offset_vector(label.split("_")[-1])
        diff = [b - a for a, b in zip(source, derived)]
        checks.append((f"imu.csv {label} offset", all(abs(d - w) <= MEAN_TOL for d, w in zip(diff, want)), "mean difference " + " ".join(f"{d:.3g}" for d in diff)))
    for rid in ("R11", "R12"):
        checks.append((f"{rid} near R1", abs(ate(runs[rid]) - ate(r1)) <= BIAS_TOL, f"ATE {ate(runs[rid]):.4f} m against {ate(r1):.4f} m"))
    return checks


def void_checks_o(runs):
    """[(check, ok, detail)] of suite O: every run estimates all O_FRAMES frames of the tail."""
    checks = []
    for rid, run in sorted(runs.items()):
        total = sum(run["results"].values())
        ok = run["results"].get("estimated") == O_FRAMES and total == O_FRAMES
        checks.append((f"{rid} frames", ok, f"estimated {run['results'].get('estimated', 0)} of {total}, want {O_FRAMES} of {O_FRAMES}"))
    return checks


def fmt(value, spec=".4f"):
    return "-" if value is None else format(value, spec)


def summary(args):
    rows = table(args.suite)
    runs = {r[0]: read_run(os.path.join(args.out, "runs", r[0])) for r in rows}
    gt = read_tum(args.gt)
    share = shares(rows, runs)
    lines = ["id\toffset\tnoise\timu_bias\tgaps\treplay_exit\tevaluate_exit\tcomplete\tate_m\tate_deg\trpe_m\testimated\tstates\tresults\tshare\tgap_max_err_m"]
    for rid, offset, noise, bias, gaps in rows:
        run = runs[rid]
        if gaps:
            data = os.path.join(args.out, "data", f"gap_{offset}")
            kept = sorted(int(n[:-4]) for n in os.listdir(os.path.join(data, "points")) if n.endswith(".bin"))
            removed = json.load(open(os.path.join(data, "meta.json")))["drop"]["removed_frame_stamps_ns"]
            est_path = os.path.join(args.out, "runs", rid, "traj_localization.txt")
            run["gap_max_err_m"] = gap_errors(removed, kept, read_tum(est_path) if os.path.isfile(est_path) else [], gt)
        run["share"] = share.get(rid)
        counts = lambda d: " ".join(f"{k}:{v}" for k, v in sorted(d.items()))  # noqa: E731
        lines.append("\t".join([rid, offset, f"x{noise}", "yes" if bias else "no", "yes" if gaps else "no", fmt(run["replay_exit"], "d"),
                                fmt(run["evaluate_exit"], "d"), "yes" if run["complete"] else "no", fmt(run["ate_trans_rmse_m"]),
                                fmt(run["ate_rot_rmse_deg"]), fmt(run["rpe_trans_rmse_m"]), str(run["results"].get("estimated", 0)),
                                counts(run["states"]), counts(run["results"]), fmt(run["share"], ".3f"),
                                " ".join(fmt(e) for e in run.get("gap_max_err_m", [])) or "-"]))
    report = {"suite": args.suite, "runs": runs}
    unfinished = [rid for rid, run in runs.items() if run["replay_exit"] != 0 or not run["complete"] or run["evaluate_exit"] != 0]
    lines.append("runs not finished (replay exit, summary.json or evaluate): " + (" ".join(unfinished) or "none"))
    if args.suite == "R":
        data = lambda name: os.path.join(args.out, "data", name, "imu.csv")  # noqa: E731
        means = {o: (channel_means(os.path.join(args.base_data, "imu.csv")), channel_means(data(o))) for o in OFFSETS}
        means["gap_acc"] = (channel_means(data("gap_none")), channel_means(data("gap_acc")))
        checks = void_checks(runs, means)
    else:
        checks = void_checks_o(runs)
    report["void_checks"] = [{"check": c, "ok": ok, "detail": d} for c, ok, d in checks]
    lines += [f"void check {c['check']}: {'ok' if c['ok'] else 'VOID'} ({c['detail']})" for c in report["void_checks"]]
    with open(os.path.join(args.out, "summary.json"), "w") as handle:
        json.dump(report, handle, indent=2)
    with open(os.path.join(args.out, "summary.tsv"), "w") as handle:
        handle.write("\n".join(lines) + "\n")
    print("\n".join(lines))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    p = sub.add_parser("table")
    p.add_argument("--suite", choices=("R", "O"), required=True)
    p = sub.add_parser("base")
    p.add_argument("--base", required=True)
    p = sub.add_parser("config")
    p.add_argument("--sensors", required=True)
    p.add_argument("--noise", type=float, required=True)
    p.add_argument("--bias", default="none", choices=("none", *OFFSETS))
    p = sub.add_parser("argv")
    for name in ("base", "data", "config", "out"):
        p.add_argument("--" + name, required=True)
    p = sub.add_parser("gaps")
    for name in ("gt", "data", "times", "frames"):
        p.add_argument("--" + name, required=True)
    p = sub.add_parser("summary")
    for name in ("suite", "out", "gt", "base_data"):
        p.add_argument("--" + name.replace("_", "-"), required=True)
    args = parser.parse_args(argv)
    try:
        if args.command == "table":
            for rid, offset, noise, bias, gaps in table(args.suite):
                spec = "%s=%r" % OFFSETS[offset] if offset in OFFSETS else "-"
                print(rid, offset, noise, "bias" if bias else "-", "gaps" if gaps else "-", spec)
        elif args.command == "base":
            print("\n".join(base_inputs(args.base)))
        elif args.command == "config":
            text = edit_sensors(open(args.sensors).read(), args.noise, offset_vector(args.bias))
            open(args.sensors, "w").write(text)
        elif args.command == "argv":
            print("\n".join(replay_argv(json.load(open(os.path.join(args.base, "replay_args.json"))), args.data, args.config, args.out)))
        elif args.command == "gaps":
            stamps = sorted(int(n[:-4]) for n in os.listdir(os.path.join(args.data, "points")) if n.endswith(".bin"))
            times = gap_starts(read_tum(args.gt), stamps[0] * 1e-9, [float(t) for t in args.times.split()], stamps[-1] * 1e-9)
            frames = args.frames.split()
            if len(frames) != len(times):
                raise ValueError("GAP_TIMES and GAP_FRAMES differ in length")
            print(" ".join(f"--drop-frames {t:g}:{n}" for t, n in zip(times, frames)))
        else:
            summary(args)
    except (ValueError, KeyError, OSError) as error:
        print(f"error: {error}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
