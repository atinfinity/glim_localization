#!/usr/bin/env python3
"""Report of the Odyssey InnerCity rule (#5): gate E, criterion A (map age) and criterion S on moving window frames.

  odyssey_window_report.py --base SWEEP --base-window FROM TO [--age SWEEP --age-window FROM TO]
      --right-pos M --gate-run LABEL --gate-ate M --gate-right-share F --moving M --a-right PTS --a-bad PTS --a-ratio R [--plot-dir DIR]

A SWEEP is an odyssey_pose_sweep.sh output: runs.tsv (label, replay directory; relative ones against the sweep) and
align/traj_gt_map.txt, the reference. Every rule number is a required option. Window frames are the reference poses with
FROM <= stamp <= TO (1e-6 s tolerance), N of them; a frame is moving if the reference 0.5 s before and after it is at least
--moving m apart horizontally, else standing. A window frame without an estimate is missing: not right, counted as bad.
Criterion A compares --gate-run (exact_...) of both sweeps on moving frames: the right share lower by more than --a-right points,
the DEGRADED, LOST or missing share higher by more than --a-bad points, the median inlier_ratio of right TRACKING frames
(at least 50) lower by more than --a-ratio. Guard: the near_... run of the base sweep differing from its exact run by more than
any one line, or a void run, makes A undetermined. S is frame_signals.section on the base sweep, moving frames. frame_signals
does the classes; it is not changed. Exit 0, 1 when gate E is void, 2 on bad arguments.
"""
import argparse
import csv
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import frame_signals as fs  # noqa: E402

EPS, MIN_RATIO_FRAMES = 1e-6, 50


def load_sweep(path, window, moving, ap):
    for need in ("runs.tsv", os.path.join("align", "traj_gt_map.txt")):
        if not os.path.isfile(os.path.join(path, need)):
            ap.error(f"{os.path.join(path, need)} not found")
    ref = fs.read_tum(os.path.join(path, "align", "traj_gt_map.txt"))
    ts = [p[0] for p in ref]
    win = [k for k, t in enumerate(ts) if window[0] - EPS <= t <= window[1] + EPS]
    if not win:
        ap.error(f"no reference pose in [{window[0]}, {window[1]}] of {path}")
    flags = []
    for k in win:
        a, b = (ref[fs.nearest(ts, ts[k] + d)] for d in (-fs.HEADING_S, fs.HEADING_S))
        flags.append(math.hypot(b[1] - a[1], b[2] - a[2]) >= moving)
    runs = {}
    with open(os.path.join(path, "runs.tsv")) as handle:
        for row in csv.DictReader(handle, delimiter="\t"):
            d = os.path.join(path, row["dir"])
            if os.path.isfile(os.path.join(d, "exit_code")):
                run = fs.load_run(row["label"], d, ref, ts)
                fts = [f["ts"] for f in run["frames"]]
                cells = []
                for k in win:
                    g = fs.nearest(fts, ts[k])
                    cells.append(g if g is not None and abs(fts[g] - ts[k]) <= fs.MAX_DIFF_S else None)
                run["cells"] = cells
                run["traj"] = fs.read_tum(os.path.join(d, "traj_localization.txt")) if run["frames"] else []
                run["win_rows"] = sum(1 for t, _ in run["row_ts"] if window[0] - EPS <= t <= window[1] + EPS)
                runs[row["label"]] = run
    return {"path": path, "ref": ref, "ts": ts, "win": win, "moving": flags, "runs": runs}


def subset(sw, run, which):
    """The frames (None where missing) of a run on all, moving or standing window frames."""
    return [None if c is None else run["frames"][c] for c, m in zip(run["cells"], sw["moving"]) if which == "all" or (which == "moving") == m]


def tally(cells, right_pos):
    frames = [f for f in cells if f is not None]
    cls = [fs.classify(f["pos"], f["rot"], True, right_pos) if f["pos"] is not None else None for f in frames]
    right = sum(c == "right" for c in cls)
    bad = len(cells) - len(frames) + sum(f["state"] in ("DEGRADED", "LOST") for f in frames)
    ratios = [f["inlier_ratio"] for f, c in zip(frames, cls) if c == "right" and f["state"] == "TRACKING" and math.isfinite(f["inlier_ratio"])]
    n = len(cells)
    return {"n": n, "right": right, "bad": bad, "nr": len(ratios), "right_share": right / n if n else math.nan, "bad_share": bad / n if n else math.nan,
            "ratio_med": fs.percentile(ratios, 50) if len(ratios) >= MIN_RATIO_FRAMES else None, "cls": cls, "frames": frames}


def head(run):
    first = run["frames"][0]["inlier_ratio"] if run["frames"] else float("nan")
    return f"{run['label']}: outcome {run['outcome']}{' (VOID)' if run['void'] else ''}, exit {run['exit']}, search {run['search']}, first frame inlier_ratio {first:.6g}"


def describe(sw, run, args, name):
    row = lambda which: tally(subset(sw, run, which), args.right_pos)  # noqa: E731
    print(f"[{name}] " + head(run))
    print(f"  window rows {run['win_rows']}, estimated {sum(c is not None for c in run['cells'])} of {len(run['cells'])}")
    for which in ("all", "moving", "standing"):
        t = row(which)
        states = ", ".join(f"{s} {sum(f['state'] == s for f in t['frames'])}" for s in ("TRACKING", "DEGRADED", "LOST"))
        print(f"  {which}: {states}, missing {t['n'] - len(t['frames'])}; " + ", ".join(f"{c} {t['cls'].count(c)}" for c in ("right", "between", "wrong")))
    rmse, paired = fs.ate([f for c in run["cells"] if c is not None for f in [run["frames"][c]]])
    mv = [f for f in subset(sw, run, "moving") if f is not None]
    track = {k: [f[k] for f in mv if f[k] is not None] for k in ("along", "cross")}
    print(f"  ATE rmse {'n/a' if rmse is None else f'{rmse:.4f} m'} over {paired}; moving " + "; ".join(
        f"{k}-track " + (f"median {fs.percentile(v, 50):.3f} m, max {max(v):.3f} m" if v else "n/a") for k, v in track.items()))
    errs = []
    for c, m in zip(run["cells"], sw["moving"]):
        f = run["frames"][c] if c is not None and m else None
        if f is not None and f["pos"] is not None and fs.classify(f["pos"], f["rot"], True, args.right_pos) == "right":
            p, r = run["traj"][c], sw["ref"][fs.nearest(sw["ts"], f["ts"])]
            errs.append((p[1] - r[1], p[2] - r[2], p[3] - r[3]))
    print("  mean error vector over right moving frames: " + (" ".join(f"{sum(e[i] for e in errs) / len(errs):+.3f}" for i in range(3)) + f" m ({len(errs)} frames)" if errs else "n/a"))


def criterion_a(base, age, args, which):
    exact, near = args.gate_run, "near_" + args.gate_run[len("exact_"):]
    picked = [(base, exact), (base, near), (age, exact)]
    runs = [sw["runs"].get(label) for sw, label in picked]
    if any(r is None for r in runs):
        return "undetermined (run missing: " + ", ".join(label for (_, label), r in zip(picked, runs) if r is None) + ")"
    if any(r["void"] for r in runs):
        return "undetermined (void run: " + ", ".join(r["label"] for r in runs if r["void"]) + ")"
    be, bn, ae = (tally(subset(sw, r, which), args.right_pos) for (sw, _), r in zip(picked, runs))
    rows = [("right_share", "right_share"), ("bad_share", "bad_share"), ("ratio_med", "ratio_med")]
    print(f"  {'':16}{'base exact':>12}{'base near':>12}{'age exact':>12}")
    for name, key in rows:
        print(f"  {name:16}" + "".join(f"{'n/a' if t[key] is None else f'{t[key]:.4f}':>12}" for t in (be, bn, ae)))

    def diffs(x, y):  # x lower than y: right_share and ratio, bad_share the other way round; right and bad in points
        r = (None if x["ratio_med"] is None or y["ratio_med"] is None else round(y["ratio_med"] - x["ratio_med"], 9))
        return [round(100 * (y["right_share"] - x["right_share"]), 9), round(100 * (x["bad_share"] - y["bad_share"]), 9), r]
    lines = (args.a_right, args.a_bad, args.a_ratio)
    d_age, d_guard = diffs(ae, be), diffs(be, bn)  # d_age: how much lower the age run is, d_guard: base exact against base near
    print("  age effect (positive: the age run is worse): right " + f"{d_age[0]:+.4f} pts, bad {d_age[1]:+.4f} pts, ratio " + ("n/a" if d_age[2] is None else f"{d_age[2]:+.4f}"))
    print("  guard (base exact against near): " + f"right {d_guard[0]:+.4f} pts, bad {d_guard[1]:+.4f} pts, ratio " + ("n/a" if d_guard[2] is None else f"{d_guard[2]:+.4f}"))
    if which != "moving":
        return None
    over = [name for (name, _), d, line in zip(rows, d_guard, lines) if d is not None and abs(d) > line]
    if over:
        return f"undetermined (guard: near and exact of the base sweep differ by more than the line in {', '.join(over)})"
    hit = [name for (name, _), d, line in zip(rows, d_age, lines) if d is not None and d > line]
    if hit:
        return f"holds (by {', '.join(hit)})"
    return "undetermined (median ratio not evaluated: fewer than 50 right TRACKING frames)" if d_age[2] is None else "does not hold"


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--base", required=True)
    ap.add_argument("--base-window", type=float, nargs=2, required=True, metavar=("FROM", "TO"))
    ap.add_argument("--age")
    ap.add_argument("--age-window", type=float, nargs=2, metavar=("FROM", "TO"))
    for name in ("right-pos", "gate-ate", "gate-right-share", "moving", "a-right", "a-bad", "a-ratio"):
        ap.add_argument("--" + name, type=float, required=True)
    ap.add_argument("--gate-run", required=True)
    ap.add_argument("--plot-dir")
    args = ap.parse_args(argv)
    if (args.age is None) != (args.age_window is None):
        ap.error("--age and --age-window go together")
    if not args.gate_run.startswith("exact_"):
        ap.error("--gate-run must be the exact_... run (the guard run is near_... of the same mode)")
    base = load_sweep(args.base, args.base_window, args.moving, ap)
    age = load_sweep(args.age, args.age_window, args.moving, ap) if args.age else None
    gate = base["runs"].get(args.gate_run)
    if gate is None:
        ap.error(f"gate run {args.gate_run} not in {args.base}")
    print("# odyssey_window_report.py\n")
    for name, sw, win in (("base", base, args.base_window), ("age", age, args.age_window)):
        if sw:
            m = sum(sw["moving"])
            print(f"{name}: reference {sw['path']}/align/traj_gt_map.txt, window {win[0]} to {win[1]}, N {len(sw['moving'])}, moving {m}, standing {len(sw['moving']) - m}")
    t = tally(subset(base, gate, "all"), args.right_pos)
    rmse, _ = fs.ate([f for f in t["frames"]])
    ok = (not gate["void"] and gate["win_rows"] == t["n"] and len(t["frames"]) == t["n"] and t["right"] >= args.gate_right_share * t["n"]
          and rmse is not None and rmse < args.gate_ate)
    print(f"\nGate E: {'passes' if ok else 'VOID'}: {gate['label']} rows {gate['win_rows']} and estimated {len(t['frames'])} of {t['n']}, right {fs.fmt_share(t['right'], t['n'])}, "
          f"ATE rmse {'n/a' if rmse is None else f'{rmse:.4f} m'} (all rows, {100 * args.gate_right_share:g} % right and below {args.gate_ate} m required)")
    if not ok:
        print(head(gate))
        return 1
    print("\n## Runs\n")
    for name, sw in (("base", base), ("age", age)):
        for label in sorted(sw["runs"]) if sw else ():
            describe(sw, sw["runs"][label], args, name)
    if age:
        print("\n## Criterion A, moving frames\n")
        result = criterion_a(base, age, args, "moving")
        print(f"\nCRITERION A: {result}")
        print("\n## Same table over all frames (descriptive)\n")
        criterion_a(base, age, args, "all")
    valid = [r for r in base["runs"].values() if not r["void"]]
    cut = lambda which: [dict(r, frames=[f for f in subset(base, r, which) if f is not None]) for r in valid]  # noqa: E731
    kw = dict(right_pos=args.right_pos, iqr=False, pcts=fs.PCTS_TUNNEL)
    print(f"\nCRITERION S: {fs.section('Rule classes, moving window frames', cut('moving'), verdict=True, **kw)}")
    fs.section("All window frames, descriptive", cut("all"), **kw)
    fs.section("Standing window frames, descriptive", cut("standing"), **kw)
    print("\n## #205 map_conditioning\n")
    for name, sw in (("base", base), ("age", age)):
        if sw and args.gate_run in sw["runs"]:
            run = sw["runs"][args.gate_run]
            fs.item3(dict(run, label=f"{name}_{run['label']}"), args.plot_dir)
    return 0


if __name__ == "__main__":
    sys.exit(main())
