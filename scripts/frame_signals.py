#!/usr/bin/env python3
"""Classify replay frames against a reference trajectory and evaluate criterion S of a frozen rule.

Implements sections B, C and D of the rule (read it for the definitions) for the runs of scripts/os1_128_pose_sweep.sh:
https://github.com/atinfinity/glim_localization/issues/5#issuecomment-7411776114. The reference is GLIM's own trajectory, not ground truth.

Each RUN is LABEL=DIR or DIR (labelled by its base name, <case>_<nosearch|search>). DIR holds frames.csv,
traj_localization.txt and exit_code, and replay.log and summary.json if present. Every estimated frame is
paired with the reference pose nearest in time within 0.01 s (no alignment, no settle window; an unpaired
frame gets no class); the rotation error is the angle of the relative rotation. NaN signal values are left
out of the statistics and never flag; percentiles interpolate linearly (numpy's default).

Outcome: rejected (the log holds the initial pose search rejection, whatever the exit code), completed
(exit 0), lost or low_tracking (exit 1 with that log line), else exit<N>, which is void and left out of every
class (clarifications 1 and 2: https://github.com/atinfinity/glim_localization/issues/5#issuecomment-7411997585).
The search is summary.json's init_search, else the accepted or rejected search line of replay.log (a LOST run
has no summary.json). Void rule E: exact_nosearch must estimate every frame of the tail and reach an ATE RMSE
below 0.05 m (pass the rule's --tail-frames 302), else the report prints only that run and the A1 VOID line,
since E forbids reading the other runs. Exit 0 with an S verdict, 1 on A1 VOID.

Odyssey tunnel rule (draft on #5), only with --tunnel T_IN T_OUT [s]: --right-pos sets the right class limit; each
frame is inside (T_IN <= stamp <= T_OUT) or outside; along- and cross-track errors are the horizontal position error
on the reference direction of travel (reference positions HEADING_S before and after the paired pose, at least
HEADING_MIN_M apart, else none). The gate is then E of that rule: --gate-run estimates every frames.csv row from
--gate-from to T_IN, at least --gate-right-share of them right, ATE RMSE there below --gate-ate. S_in is S on the
inside frames only (blind runs by their inside blind frames), with --min-right-in right TRACKING frames.
Without --tunnel the report is the OS1-128 one, byte for byte.
Pure Python, deterministic.
"""
import argparse
import csv
import json
import math
import os
import re
import sys

MAX_DIFF_S = 0.01
RIGHT_POS_M, RIGHT_ROT_DEG = 0.5, 5.0
WRONG_POS_M, WRONG_ROT_DEG = 2.0, 30.0
BLIND_RUN_FRAMES = 10
SETTLE_S = 3.0
S_MIN_BLIND_RUNS, S_MIN_BLIND_FRAMES, S_MIN_RIGHT = 2, 100, 200
ITEM3_LOW, ITEM3_CASE = 0.03, "exact"
SIGNALS = ("inlier_ratio", "residual", "map_conditioning")
GATE_RUN, GATE_ATE_M = "exact_nosearch", 0.05
HEADING_S, HEADING_MIN_M = 0.5, 0.1
PCTS = (("min", 0), ("p1", 1), ("p5", 5), ("median", 50), ("p95", 95), ("p99", 99), ("max", 100))
# The tunnel rule (D) also asks for p25 and p75; the default report keeps PCTS so the OS1-128 report is unchanged.
PCTS_TUNNEL = PCTS[:3] + (("p25", 25),) + PCTS[3:4] + (("p75", 75),) + PCTS[4:]
# Tunnel rule stamps are decimal seconds read from the scans and may equal a frame stamp; int(ns) * 1e-9 can land just
# below it, so the limits are compared with this tolerance (frames are 0.1 s apart). FRAME_S: one LiDAR period.
STAMP_EPS_S, FRAME_S = 1e-6, 0.1


def percentile(values, q):
    v = sorted(values)
    pos = (len(v) - 1) * q / 100.0
    lo = math.floor(pos)
    return v[lo] + (v[min(lo + 1, len(v) - 1)] - v[lo]) * (pos - lo)


def classify(pos, rot, rotation=True, right_pos=RIGHT_POS_M):
    if rotation:
        right, wrong = pos < right_pos and rot < RIGHT_ROT_DEG, pos > WRONG_POS_M or rot > WRONG_ROT_DEG
    else:
        right, wrong = pos < right_pos, pos > WRONG_POS_M
    return "right" if right else "wrong" if wrong else "between"


def rot_deg(qa, qb):
    dot = abs(sum(a * b for a, b in zip(qa, qb))) / (math.hypot(*qa) * math.hypot(*qb))
    return math.degrees(2.0 * math.acos(min(1.0, dot)))


def read_tum(path):
    with open(path) as f:
        return sorted(tuple(float(v) for v in line.split()[:8]) for line in f if line.split() and not line.startswith("#"))


def nearest(ts, t):
    lo, hi = 0, len(ts)
    while lo < hi:
        mid = (lo + hi) // 2
        lo, hi = (mid + 1, hi) if ts[mid] < t else (lo, mid)
    return min((i for i in (lo - 1, lo) if 0 <= i < len(ts)), key=lambda i: abs(ts[i] - t), default=None)


def heading(ref, ref_ts, t):
    """Unit horizontal direction of travel of the reference at t, or None when it moved less than HEADING_MIN_M."""
    a, b = (ref[nearest(ref_ts, t + d)] for d in (-HEADING_S, HEADING_S))
    dx, dy = b[1] - a[1], b[2] - a[2]
    n = math.hypot(dx, dy)
    return (dx / n, dy / n) if n >= HEADING_MIN_M else None


def number(text):
    return float(text) if text else float("nan")  # a missing map_conditioning column reads nan


def load_run(label, path, ref, ref_ts):
    def text(name):
        p = os.path.join(path, name)
        return open(p, errors="replace").read() if os.path.isfile(p) else ""
    code, log = int(text("exit_code")), text("replay.log")  # exit_code is required
    rejected = next((line.strip() for line in log.splitlines() if "initial pose search" in line and "rejected the given pose" in line), None)
    accepted = re.search(r"initial pose search \(.*?\) at \S+ s: accepted .*?with inlier ratio ([0-9.]+)", log)
    outcome = ("rejected" if rejected else "completed" if code == 0 else "lost" if code == 1 and "is LOST" in log
               else "low_tracking" if code == 1 and "below --min-tracking-ratio" in log else f"exit{code}")
    summary = json.loads(text("summary.json") or "{}").get("init_search")
    search = (f"{summary['result']} score {summary['score']:.4f}" if summary
              else f"accepted score {accepted.group(1)} (replay.log)" if accepted else rejected or "none")
    rows = list(csv.DictReader(open(os.path.join(path, "frames.csv")))) if os.path.isfile(os.path.join(path, "frames.csv")) else []
    est = [r for r in rows if r["result"] == "estimated"]
    traj = read_tum(os.path.join(path, "traj_localization.txt")) if est else []
    if len(est) != len(traj):
        sys.exit(f"{path}: {len(est)} estimated rows but {len(traj)} poses")
    start = int(rows[0]["stamp_ns"]) * 1e-9 if rows else 0.0
    frames = []
    for r, p in zip(est, traj):
        if abs(int(r["stamp_ns"]) * 1e-9 - p[0]) > 1e-6:
            sys.exit(f"{path}: frame stamp {r['stamp_ns']} != pose stamp {p[0]}")
        g = nearest(ref_ts, p[0])
        paired = g is not None and abs(ref_ts[g] - p[0]) <= MAX_DIFF_S
        fr = {"t": p[0] - start, "state": r["state"], "pos": math.dist(p[1:4], ref[g][1:4]) if paired else None,
              "rot": rot_deg(p[4:8], ref[g][4:8]) if paired else None}
        h = heading(ref, ref_ts, ref[g][0]) if paired else None
        e = (p[1] - ref[g][1], p[2] - ref[g][2]) if h else (0.0, 0.0)
        fr.update({"ts": p[0], "along": abs(e[0] * h[0] + e[1] * h[1]) if h else None, "cross": abs(e[1] * h[0] - e[0] * h[1]) if h else None})
        fr.update({s: number(r.get(s)) for s in SIGNALS})
        frames.append(fr)
    return {"label": label, "exit": code, "outcome": outcome, "search": search, "frames": frames, "rows": len(rows),
            "row_ts": [(int(r["stamp_ns"]) * 1e-9, r["result"] == "estimated") for r in rows],
            "void": outcome not in ("rejected", "completed", "lost", "low_tracking")}


def ate(frames):
    err = [f["pos"] for f in frames if f["pos"] is not None]
    return (math.sqrt(sum(e * e for e in err) / len(err)) if err else None), len(err)


def fmt_share(k, n):
    return f"{k} of {n} ({100.0 * k / n:.1f} %)" if n else "0 of 0"


def stats(frames, signal, pcts=PCTS):
    v = [f[signal] for f in frames if math.isfinite(f[signal])]
    head = f"{signal} n={len(v)} nan={len(frames) - len(v)}"
    return head + (": " + ", ".join(f"{k} {percentile(v, q):.6g}" for k, q in pcts) if v else "")


def section(title, runs, rotation=True, settle=False, verdict=False, right_pos=RIGHT_POS_M, min_right=S_MIN_RIGHT, iqr=True, pcts=PCTS):
    """Classes, statistics and zero-flag shares under one definition; returns the S verdict if asked."""
    print(f"\n## {title}\n")
    right, blind = {}, {}
    for r in runs:
        cls = [classify(f["pos"], f["rot"], rotation, right_pos) if f["pos"] is not None else None for f in r["frames"]]
        right[r["label"]] = [f for f, c in zip(r["frames"], cls) if c == "right" and f["state"] == "TRACKING"
                             and (not settle or f["t"] >= SETTLE_S)]
        blind[r["label"]] = [f for f, c in zip(r["frames"], cls) if c == "wrong" and f["state"] == "TRACKING"]
        print(f"{r['label']}: " + ", ".join(f"{c} {cls.count(c)}" for c in ("right", "between", "wrong")) + f", unpaired {cls.count(None)}; blind frames {len(blind[r['label']])}"
              + (" (blind run)" if len(blind[r["label"]]) >= BLIND_RUN_FRAMES else ""))
    blind_runs = [label for label in sorted(blind) if len(blind[label]) >= BLIND_RUN_FRAMES]
    pool_right = [f for label in sorted(right) for f in right[label]]
    pool_blind = [f for label in sorted(blind) for f in blind[label]]
    print(f"\nright TRACKING frames {len(pool_right)}, blind frames {len(pool_blind)}, blind runs {len(blind_runs)}: {' '.join(blind_runs)}")
    for name, group in (("right TRACKING", right), ("blind", blind)):
        print(f"\n{name} frames, pooled:")
        for s in SIGNALS:
            print("    " + stats([f for label in sorted(group) for f in group[label]], s, pcts))
        for label, s in ((label, s) for label in sorted(group) for s in SIGNALS):
            print(f"  {label}: " + stats(group[label], s, pcts))
    bound = {s: [f[s] for f in pool_right if math.isfinite(f[s])] for s in SIGNALS}
    ratio_min, residual_max, cond_min = (f(bound[k], default=None) for f, k in ((min, "inlier_ratio"), (max, "residual"), (min, "map_conditioning")))
    if verdict and iqr:  # prediction 5 compares interquartile ranges, which the percentiles above do not give
        iqr = [(n, v) for n, v in (("right TRACKING", bound["map_conditioning"]), ("blind", [f["map_conditioning"] for f in pool_blind if math.isfinite(f["map_conditioning"])])) if v]
        print("\nmap_conditioning interquartile range (prediction 5): " + "; ".join(f"{n} {percentile(v, 25):.6g} to {percentile(v, 75):.6g}" for n, v in iqr))
    flags = {
        "ratio": lambda f: ratio_min is not None and f["inlier_ratio"] < ratio_min,
        "residual": lambda f: residual_max is not None and f["residual"] > residual_max,
        "ratio OR residual": lambda f: flags["ratio"](f) or flags["residual"](f),
        "map_conditioning (descriptive)": lambda f: cond_min is not None and f["map_conditioning"] < cond_min,
    }
    print(f"\nzero-flag thresholds: inlier_ratio < {ratio_min}, residual > {residual_max}, map_conditioning < {cond_min}")
    holds = {}
    for name, flag in flags.items():
        pooled = sum(1 for f in pool_blind if flag(f))
        per_run = [(label, sum(1 for f in blind[label] if flag(f)), len(blind[label])) for label in blind_runs]
        print(f"  {name}: pooled {fmt_share(pooled, len(pool_blind))}; per blind run "
              + "; ".join(f"{label} {fmt_share(k, n)}" for label, k, n in per_run))
        runs_half = sum(1 for _, k, n in per_run if 2 * k >= n)
        holds[name] = 2 * pooled >= len(pool_blind) > 0 and 2 * runs_half >= len(per_run)
    if not verdict:
        return None
    short = [f"{n} {what} < {least}" for n, least, what in ((len(blind_runs), S_MIN_BLIND_RUNS, "blind runs"),
             (len(pool_blind), S_MIN_BLIND_FRAMES, "blind frames"), (len(pool_right), min_right, "right TRACKING frames")) if n < least]
    if short:
        result = "undetermined (" + "; ".join(short) + ")"
    else:
        by = [name for name in ("ratio", "residual", "ratio OR residual") if holds[name]]
        result = f"holds (by {', '.join(by)})" if by else "does not hold"
    return result


def item3(run, plot_dir):
    v = [f["map_conditioning"] for f in run["frames"]]
    finite = [x for x in v if math.isfinite(x)]
    low = sum(1 for x in finite if x < ITEM3_LOW)
    print(f"{run['label']}: estimated frames {len(v)}, nan {len(v) - len(finite)}, below {ITEM3_LOW}: "
          f"{fmt_share(low, len(v))} of the estimated frames, {fmt_share(low, len(finite))} of the finite values")
    print("    " + stats(run["frames"], "map_conditioning"))
    if plot_dir and finite:  # SVG: time from the first frame of the run on x, map_conditioning 0 to 1 on y, a gray line at 0.03
        pts = [(f["t"], min(max(f["map_conditioning"], 0.0), 1.0)) for f in run["frames"] if math.isfinite(f["map_conditioning"])]
        t1, y = max(max(t for t, _ in pts), 1e-9), lambda x: 220 - 200 * x
        os.makedirs(plot_dir, exist_ok=True)
        with open(os.path.join(plot_dir, f"map_conditioning_{run['label']}.svg"), "w") as out:
            out.write(f'<svg xmlns="http://www.w3.org/2000/svg" width="640" height="250"><rect width="640" height="250" fill="white"/><text x="40" y="15">'
                      f'map_conditioning, {run["label"]}, 0 to {t1:.1f} s</text><line x1="40" x2="600" y1="{y(ITEM3_LOW)}" y2="{y(ITEM3_LOW)}" stroke="gray"/>'
                      f'<polyline fill="none" stroke="black" points="{" ".join(f"{40 + 560 * t / t1:.1f},{y(x):.1f}" for t, x in pts)}"/></svg>\n')

def tunnel_report(args, ref, runs, run_line):
    """The Odyssey tunnel rule: gate E before the tunnel, inside and outside, S and S_in. Returns the exit status."""
    t_in, t_out = args.tunnel
    for f in (f for r in runs for f in r["frames"]):
        f["inside"] = t_in - STAMP_EPS_S <= f["ts"] <= t_out + STAMP_EPS_S
    classes = lambda frames: [classify(f["pos"], f["rot"], True, args.right_pos) if f["pos"] is not None else None for f in frames]  # noqa: E731
    gate = next((r for r in runs if r["label"] == args.gate_run), None)
    lo, hi = args.gate_from - STAMP_EPS_S, t_in - STAMP_EPS_S
    rows = [ok for t, ok in gate["row_ts"] if lo <= t < hi] if gate else []
    win = [f for f in gate["frames"] if lo <= f["ts"] < hi] if gate else []
    rmse, right = ate(win)[0], classes(win).count("right")
    # The replay writes no rows after a LOST frame, so the rows must cover the window: the first less than one frame period after
    # --gate-from, and a row at or after T_IN (the run went on past the window).
    stamps = [t for t, _ in gate["row_ts"]] if gate else []
    covered = bool(stamps) and min(stamps) < args.gate_from + FRAME_S - STAMP_EPS_S and max(stamps) >= hi
    gate_ok = (gate is not None and not gate["void"] and covered and len(rows) > 0 and all(rows)
               and right >= args.gate_right_share * len(rows) and rmse is not None and rmse < args.gate_ate)
    if gate_ok:
        print(f"# frame_signals.py, tunnel rule\n\nreference: {args.gt} ({len(ref)} poses); tunnel {t_in} to {t_out} s; right below {args.right_pos} m\n\n## Runs\n")
        print("\n".join(run_line(r) for r in runs) + "\n")
    elif gate:
        print(run_line(gate))
    print(f"{'Gate E: passes' if gate_ok else 'Gate E: VOID'}: {args.gate_run} " + (
        f"estimated {len(win)} of {len(rows)} rows from {args.gate_from} s to {t_in} s, right {fmt_share(right, len(rows))}, ATE rmse "
        f"{'n/a' if rmse is None else f'{rmse:.4f} m'}{'' if covered else ', rows do not cover the window'} (every row, {100 * args.gate_right_share:g} % right and below {args.gate_ate} m required)" if gate else "is missing"))
    if not gate_ok:
        return 1
    valid = [r for r in runs if not r["void"]]
    part = lambda inside: [dict(r, frames=[f for f in r["frames"] if f["inside"] == inside]) for r in valid]  # noqa: E731
    print("\n## Inside and outside the tunnel\n")
    for r in valid:
        first = r["frames"][0]["inlier_ratio"] if r["frames"] else float("nan")
        print(f"{r['label']}: first estimated frame inlier_ratio {first:.6g}")
        for where, inside in (("inside", True), ("outside", False)):
            fr = [f for f in r["frames"] if f["inside"] == inside]
            cls = classes(fr)
            track = {k: [abs(f[k]) for f in fr if f[k] is not None] for k in ("along", "cross")}
            print(f"  {where}: estimated {len(fr)} (" + ", ".join(f"{s} {sum(1 for f in fr if f['state'] == s)}" for s in ("TRACKING", "DEGRADED", "LOST"))
                  + "); " + ", ".join(f"{c} {cls.count(c)}" for c in ("right", "between", "wrong")) + f", unpaired {cls.count(None)}; "
                  + "; ".join(f"{k}-track " + (f"median {percentile(v, 50):.3f} m, max {max(v):.3f} m" if v else "n/a") for k, v in track.items())
                  + f" ({len(fr) - cls.count(None) - len(track['along'])} paired without a heading)")
    print(f"\nCRITERION S: {section('Rule classes (C, D), all frames', valid, verdict=True, right_pos=args.right_pos, iqr=False, pcts=PCTS_TUNNEL)}")
    s_in = section("Inside the tunnel", part(True), verdict=True, right_pos=args.right_pos, min_right=args.min_right_in, iqr=False, pcts=PCTS_TUNNEL)
    print(f"\nCRITERION S_in: {s_in}")
    section("Outside the tunnel, descriptive", part(False), right_pos=args.right_pos, pcts=PCTS_TUNNEL)
    print(f"\n## map_conditioning, case {ITEM3_CASE} without the search (#205)\n")
    for r in valid:
        if r["label"].split("@")[0] == f"{ITEM3_CASE}_nosearch":
            item3(r, args.plot_dir)
            for where, inside in (("inside", True), ("outside", False)):
                item3(dict(r, label=f"{r['label']} {where}", frames=[f for f in r["frames"] if f["inside"] == inside]), None)
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("runs", nargs="+", metavar="RUN", help="LABEL=DIR or DIR")
    ap.add_argument("--gt", required=True, help="reference trajectory (TUM, T_world_imu): GLIM's traj_glim.txt")
    ap.add_argument("--plot-dir", help="write the item 3 plots (SVG) here")
    ap.add_argument("--tail-frames", type=int, help="frames in the held-out tail (default: the most frames.csv rows of any run)")
    tunnel = ap.add_argument_group("Odyssey tunnel rule (draft on #5); every option below needs --tunnel")
    tunnel.add_argument("--tunnel", nargs=2, type=float, metavar=("T_IN", "T_OUT"), help="tunnel interval, absolute stamps [s]")
    tunnel.add_argument("--right-pos", type=float, help="right below this position error [m] (required with --tunnel)")
    tunnel.add_argument("--gate-run", help="label of the gate E run (required with --tunnel)")
    tunnel.add_argument("--gate-from", type=float, help="first stamp of the gate window [s] (required with --tunnel)")
    tunnel.add_argument("--gate-ate", type=float, help="gate ATE RMSE limit [m] (required with --tunnel)")
    tunnel.add_argument("--gate-right-share", type=float, default=0.95, help="gate share of right rows (default 0.95)")
    tunnel.add_argument("--min-right-in", type=int, default=50, help="S_in guard: right TRACKING frames inside (default 50)")
    args = ap.parse_args(argv)
    options = ("right_pos", "gate_run", "gate_from", "gate_ate", "gate_right_share", "min_right_in")
    if args.tunnel is None and any(getattr(args, k) != ap.get_default(k) for k in options):
        ap.error("the tunnel rule options need --tunnel")
    if args.tunnel is not None and (any(getattr(args, k) is None for k in ("gate_from", "right_pos", "gate_run", "gate_ate"))
                                    or args.tail_frames is not None):
        ap.error("--tunnel needs --gate-from, --right-pos, --gate-run and --gate-ate, and takes no --tail-frames")
    ref = read_tum(args.gt)
    ref_ts = [p[0] for p in ref]
    specs = [s.split("=", 1) if "=" in s else (os.path.basename(os.path.normpath(s)), s) for s in args.runs]
    if len({label for label, _ in specs}) != len(specs):
        sys.exit("run labels must be unique")
    runs = [load_run(label, path, ref, ref_ts) for label, path in sorted(specs)]

    def run_line(r):
        fr = r["frames"]
        states = ", ".join(f"{s} {sum(1 for f in fr if f['state'] == s)}" for s in ("TRACKING", "DEGRADED", "LOST"))
        rmse, paired = ate(fr)
        return (f"{r['label']}: outcome {r['outcome']}{' (VOID)' if r['void'] else ''}, exit {r['exit']}, search {r['search']}; "
                f"estimated {len(fr)} of {r['rows']} rows ({states}); ATE rmse " + (f"{rmse:.4f} m over {paired} paired" if paired else "n/a"))
    if args.tunnel is not None:
        return tunnel_report(args, ref, runs, run_line)
    # Rule E first: when it voids A1, nothing of the other runs is shown
    tail = args.tail_frames if args.tail_frames is not None else max((r["rows"] for r in runs), default=0)
    gate = next((r for r in runs if r["label"] == GATE_RUN), None)
    rmse = ate(gate["frames"])[0] if gate else None
    gate_ok = gate is not None and not gate["void"] and tail > 0 and len(gate["frames"]) == gate["rows"] == tail and rmse is not None and rmse < GATE_ATE_M
    if gate_ok:
        print(f"# frame_signals.py\n\nreference: {args.gt} ({len(ref)} poses)\n\n## Runs\n")
        print("\n".join(run_line(r) for r in runs) + "\n")
    elif gate:
        print(run_line(gate))
    print(f"{'A1 gate (E): passes' if gate_ok else 'A1 VOID'}: {GATE_RUN} " + (
        f"estimated {len(gate['frames'])} of {tail} tail frames ({gate['rows']} rows; tail from "
        f"{'--tail-frames' if args.tail_frames is not None else 'the most frames.csv rows of any run'}), ATE rmse "
        f"{'n/a' if rmse is None else f'{rmse:.4f} m'} (below {GATE_ATE_M} m required)" if gate else "is missing"))
    if not gate_ok:
        return 1
    valid = [r for r in runs if not r["void"]]
    print(f"\nCRITERION S: {section('Rule classes (B, C, D)', valid, verdict=True)}")
    section(f"Secondary, descriptive: right frames at or after {SETTLE_S:g} s from the first frames.csv row of the run", valid, settle=True)
    section("Secondary, descriptive: position-only classes (#203)", valid, rotation=False)
    print(f"\n## Item 3: map_conditioning, case {ITEM3_CASE}\n")
    for r in valid:
        if r["label"].split("_")[0] == ITEM3_CASE:
            item3(r, args.plot_dir)
    return 0


if __name__ == "__main__":
    sys.exit(main())
