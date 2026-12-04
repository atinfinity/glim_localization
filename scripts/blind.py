#!/usr/bin/env python3
"""Count the robustness runs in which the monitor said TRACKING at a wrong pose.

Reads the output directories of scripts/replay_robustness.py (each with results.json and runs/<name>/
holding traj_localization.txt, frames.csv and replay_args.json) and the ground truth of the dataset
that every run replayed. It prints, per suite, the "blind" runs (TRACKING while more than 2 m off),
whether a speed check or the frame's inlier ratio and residual would have caught them, and a trace
of one example run. docs/status.md cites its first number (72 of 208 with the default config; see
docs/progress/2026-12-04-close-tiling-wrong-pose.md).

Pure Python (no numpy) and deterministic: every listing is sorted, nothing is random.

Matching to ground truth follows scripts/evaluate.py: no alignment, each estimated pose is paired
with the ground-truth pose nearest in time if within 0.01 s. Unlike evaluate.py, no settle window is
cut: every estimated frame counts, because the question is what the monitor says, not the ATE.
frames.csv rows with result "estimated" are joined to traj_localization.txt by stamp (one pose per
estimated row; the counts and stamps are checked).

Definitions:
  error       Euclidean position error to the paired GT pose [m]
  speed_i     |p_i - p_{i-1}| / (t_i - t_{i-1}) over consecutive estimated poses [m/s];
              assigned to frame i; undefined for the first pose
  blind run   >= 10 frames with state TRACKING and error > 2 m
  blind frame a TRACKING frame with error > 2 m, in a blind run
  good frame  a TRACKING frame with error < 0.5 m, in a run whose outcome is "pass"
  speed flag  5 consecutive estimated frames, each TRACKING with speed_i > 5 m/s

Usage: blind.py --gt <dataset>/traj_gt.txt SUITE_DIR [SUITE_DIR ...] [--example NAME]
"""
import argparse
import csv
import json
import math
import os
import sys

MAX_DIFF_S = 0.01
BLIND_ERR_M = 2.0
BLIND_MIN_FRAMES = 10
GOOD_ERR_M = 0.5
SPEED_MPS = 5.0
SPEED_RUN = 5
DEFAULT_EXAMPLE = "pose_t3_yaw45_nosearch"
EXAMPLE_WINDOW_S = 4.0


def percentile(values, q):
    """Linear interpolation between closest ranks (numpy's default)."""
    v = sorted(values)
    if not v:
        return float("nan")
    pos = (len(v) - 1) * q / 100.0
    lo = math.floor(pos)
    hi = min(lo + 1, len(v) - 1)
    return v[lo] + (v[hi] - v[lo]) * (pos - lo)


def read_tum(path):
    out = []
    with open(path) as f:
        for line in f:
            parts = line.split()
            if not parts or parts[0].startswith("#"):
                continue
            out.append((float(parts[0]), float(parts[1]), float(parts[2]), float(parts[3])))
    return out


def nearest(sorted_ts, t):
    """Index of the stamp nearest to t (ties go to the earlier one)."""
    lo, hi = 0, len(sorted_ts)
    while lo < hi:
        mid = (lo + hi) // 2
        if sorted_ts[mid] < t:
            lo = mid + 1
        else:
            hi = mid
    best = None
    for i in (lo - 1, lo):
        if 0 <= i < len(sorted_ts) and (best is None or abs(sorted_ts[i] - t) < abs(sorted_ts[best] - t)):
            best = i
    return best


def load_run(run_dir, gt, gt_ts):
    """Per estimated frame: t, state, ratio, residual, x, y, z, err, ex, speed."""
    traj_path = os.path.join(run_dir, "traj_localization.txt")
    frames_path = os.path.join(run_dir, "frames.csv")
    if not os.path.isfile(traj_path) or not os.path.isfile(frames_path):
        return []
    with open(frames_path) as f:
        rows = [r for r in csv.DictReader(f) if r["result"] == "estimated"]
    traj = read_tum(traj_path)
    if len(rows) != len(traj):
        sys.exit(f"{run_dir}: {len(rows)} estimated rows but {len(traj)} poses")
    frames = []
    prev = None
    for r, p in zip(rows, traj):
        t = p[0]
        if abs(int(r["stamp_ns"]) * 1e-9 - t) > 1e-6:
            sys.exit(f"{run_dir}: frame stamp {r['stamp_ns']} != pose stamp {t}")
        g = nearest(gt_ts, t)
        if g is not None and abs(gt_ts[g] - t) <= MAX_DIFF_S:
            gx, gy, gz = gt[g][1:]
            err = math.dist(p[1:], (gx, gy, gz))
            ex = p[1] - gx
        else:
            err = ex = None
        speed = None
        if prev is not None and t > prev[0]:
            speed = math.dist(p[1:], prev[1:]) / (t - prev[0])
        frames.append({
            "t": t, "state": r["state"], "ratio": float(r["inlier_ratio"]),
            "residual": float(r["residual"]) if "residual" in r and r["residual"] != "" else None,
            "x": p[1], "err": err, "ex": ex, "speed": speed,
        })
        prev = p
    return frames


def load_suite(suite_dir, gt, gt_ts):
    with open(os.path.join(suite_dir, "results.json")) as f:
        results = json.load(f)["results"]
    runs = []
    for rec in sorted(results, key=lambda r: r["name"]):
        frames = load_run(os.path.join(suite_dir, "runs", rec["name"]), gt, gt_ts)
        n_blind = sum(1 for fr in frames if fr["state"] == "TRACKING" and fr["err"] is not None and fr["err"] > BLIND_ERR_M)
        runs.append({"rec": rec, "frames": frames, "n_blind": n_blind, "blind": n_blind >= BLIND_MIN_FRAMES})
    return runs


def speed_flag(frames):
    streak = 0
    for fr in frames:
        if fr["state"] == "TRACKING" and fr["speed"] is not None and fr["speed"] > SPEED_MPS:
            streak += 1
            if streak >= SPEED_RUN:
                return True
        else:
            streak = 0
    return False


def fmt_pct(a, b):
    return f"{a} of {b} ({100.0 * a / b:.1f} %)" if b else f"{a} of 0"


def report_suite(label, runs, gt_peak):
    print(f"\n## {label}\n")
    n = len(runs)
    blind = [r for r in runs if r["blind"]]
    nos = [r for r in blind if not r["rec"]["yaw_search"]]
    srch = [r for r in blind if r["rec"]["yaw_search"]]
    print(f"runs: {n}; without search {sum(1 for r in runs if not r['rec']['yaw_search'])}, with {sum(1 for r in runs if r['rec']['yaw_search'])}")
    print(f"[1] blind runs: {len(blind)} of {n}; without search {len(nos)}, with search {len(srch)}")
    oc = {}
    for r in blind:
        oc[r["rec"]["outcome"]] = oc.get(r["rec"]["outcome"], 0) + 1
    print("[1] outcome classes among blind runs: " + ", ".join(f"{k} {v}" for k, v in sorted(oc.items(), key=lambda kv: (-kv[1], kv[0]))))
    zero = [r for r in blind if r["rec"]["group"] == "pose" and r["rec"]["translation_m"] == 0 and r["rec"]["yaw_deg"] == 0]
    mapg = [r for r in blind if r["rec"]["group"] != "pose"]
    print(f"[1] blind runs started at the GT pose (pose group, t0 yaw0): {len(zero)}; map-group blind runs: {len(mapg)}")
    print("[1] blind runs (name, outcome, TRACKING frames with error > 2 m, max error while TRACKING):")
    for r in blind:
        mx = max(fr["err"] for fr in r["frames"] if fr["state"] == "TRACKING" and fr["err"] is not None)
        print(f"    {r['rec']['name']:34s} {r['rec']['outcome']:20s} {r['n_blind']:4d}  {mx:7.2f}")
    near = [r for r in runs if not r["blind"] and r["n_blind"] > 0]
    print(f"[1] runs with 1..9 such frames (not blind): {len(near)} " + " ".join(f"{r['rec']['name']}({r['n_blind']})" for r in near))

    # [2] speed check
    flagged = [r for r in blind if speed_flag(r["frames"])]
    passing = [r for r in runs if r["rec"]["outcome"] == "pass"]
    pass_flagged = [r for r in passing if speed_flag(r["frames"])]
    print(f"\n[2] blind runs flagged by {SPEED_RUN} consecutive TRACKING frames > {SPEED_MPS} m/s: {fmt_pct(len(flagged), len(blind))}: "
          + " ".join(r["rec"]["name"] for r in flagged))
    print(f"[2] passing runs flagged by the same check: {fmt_pct(len(pass_flagged), len(passing))}")
    best = None
    for r in passing:
        for fr in r["frames"]:
            if fr["state"] == "TRACKING" and fr["speed"] is not None and (best is None or fr["speed"] > best[0]):
                best = (fr["speed"], r["rec"]["name"], fr["t"])
    print(f"[2] max estimated speed while TRACKING in passing runs: {best[0]:.2f} m/s ({best[1]} at t={best[2]:.1f} s)")
    late = None
    for r in passing:
        for fr in r["frames"]:
            if fr["state"] == "TRACKING" and fr["speed"] is not None and fr["t"] >= 3.0 - 1e-9 and (late is None or fr["speed"] > late[0]):
                late = (fr["speed"], r["rec"]["name"], fr["t"])
    print(f"[2]   same after the 3 s settle window: {late[0]:.2f} m/s ({late[1]} at t={late[2]:.1f} s)")
    print(f"[2] GT peak speed (consecutive GT poses): {gt_peak:.2f} m/s")

    # [3] frame-level separation
    good = [fr for r in passing for fr in r["frames"] if fr["state"] == "TRACKING" and fr["err"] is not None and fr["err"] < GOOD_ERR_M]
    bad = [fr for r in blind for fr in r["frames"] if fr["state"] == "TRACKING" and fr["err"] is not None and fr["err"] > BLIND_ERR_M]
    gr = [fr["ratio"] for fr in good]
    print(f"\n[3] good frames: {len(good)}; blind frames: {len(bad)}")
    print(f"[3] good-frame ratio: min {min(gr):.4f}, p1 {percentile(gr, 1):.4f}, p5 {percentile(gr, 5):.4f}, "
          f"median {percentile(gr, 50):.4f}, max {max(gr):.4f}")
    rmin = min(gr)
    c = sum(1 for fr in bad if fr["ratio"] < rmin)
    print(f"[3] blind frames with ratio < good min ({rmin:.4f}): {fmt_pct(c, len(bad))}")
    c9 = sum(1 for fr in bad if fr["ratio"] < 0.9)
    g9 = sum(1 for fr in good if fr["ratio"] < 0.9)
    print(f"[3] blind frames with ratio < 0.9: {fmt_pct(c9, len(bad))}; good frames with ratio < 0.9: {g9}")
    br = [fr["ratio"] for fr in bad]
    print(f"[3] blind-frame ratio: min {min(br):.4f}, median {percentile(br, 50):.4f}, max {max(br):.4f}; "
          f"blind frames with ratio 0: {sum(1 for v in br if v == 0)}")
    if all(fr["residual"] is not None for fr in good + bad):
        gres = [fr["residual"] for fr in good]
        rmax, r99 = max(gres), percentile(gres, 99)
        cm = sum(1 for fr in bad if fr["residual"] > rmax)
        c99 = sum(1 for fr in bad if fr["residual"] > r99)
        g99 = sum(1 for fr in good if fr["residual"] > r99)
        print(f"[3] good-frame residual: median {percentile(gres, 50):.4f}, p99 {r99:.4f}, max {rmax:.4f}")
        print(f"[3] blind frames with residual > good max: {fmt_pct(cm, len(bad))}")
        print(f"[3] blind frames with residual > good p99: {fmt_pct(c99, len(bad))} (good frames above p99: {g99})")
        both = sum(1 for fr in bad if fr["ratio"] < rmin or fr["residual"] > rmax)
        print(f"[3] blind frames caught by ratio < good min OR residual > good max: {fmt_pct(both, len(bad))}")
    else:
        print("[3] frames.csv has no complete residual column")

    # Variant: good frames only after the 3 s settle window of evaluate.py (convergence excluded).
    # Not the definition asked for; printed to show how much the start-up frames move the bounds.
    good_s = [fr for fr in good if fr["t"] >= 3.0 - 1e-9]
    gs = [fr["ratio"] for fr in good_s]
    gres_s = [fr["residual"] for fr in good_s]
    rmin_s, rmax_s, r99_s = min(gs), max(gres_s), percentile(gres_s, 99)
    print(f"[3b] variant, good frames at t >= 3 s only: {len(good_s)}; ratio min {rmin_s:.4f}, p1 {percentile(gs, 1):.4f}, "
          f"p5 {percentile(gs, 5):.4f}, median {percentile(gs, 50):.4f}, p95 {percentile(gs, 95):.4f}, max {max(gs):.4f}")
    print(f"[3b]   blind frames with ratio < that min: {fmt_pct(sum(1 for fr in bad if fr['ratio'] < rmin_s), len(bad))}; "
          f"good (t >= 3 s) frames with ratio < 0.9: {sum(1 for v in gs if v < 0.9)}")
    print(f"[3b]   residual p99 {r99_s:.4f}, max {rmax_s:.4f}; blind frames above max: "
          f"{fmt_pct(sum(1 for fr in bad if fr['residual'] > rmax_s), len(bad))}, above p99: "
          f"{fmt_pct(sum(1 for fr in bad if fr['residual'] > r99_s), len(bad))}")
    # Variant: good frames from the pose group only (the unchanged map; the map group thins the map on purpose).
    good_p = [fr for r in passing if r["rec"]["group"] == "pose" for fr in r["frames"]
              if fr["state"] == "TRACKING" and fr["err"] is not None and fr["err"] < GOOD_ERR_M]
    gp = [fr["ratio"] for fr in good_p]
    gres_p = [fr["residual"] for fr in good_p]
    rmin_p, rmax_p, r99_p = min(gp), max(gres_p), percentile(gres_p, 99)
    print(f"[3c] variant, good frames from pose-group passing runs only: {len(good_p)}; ratio min {rmin_p:.4f}, p1 {percentile(gp, 1):.4f}, "
          f"p5 {percentile(gp, 5):.4f}, median {percentile(gp, 50):.4f}, p95 {percentile(gp, 95):.4f}, max {max(gp):.4f}")
    print(f"[3c]   blind frames with ratio < that min: {fmt_pct(sum(1 for fr in bad if fr['ratio'] < rmin_p), len(bad))}")
    print(f"[3c]   residual p99 {r99_p:.4f}, max {rmax_p:.4f}; blind frames above max: "
          f"{fmt_pct(sum(1 for fr in bad if fr['residual'] > rmax_p), len(bad))}, above p99: "
          f"{fmt_pct(sum(1 for fr in bad if fr['residual'] > r99_p), len(bad))}")
    good_ps = [fr for fr in good_p if fr["t"] >= 3.0 - 1e-9]
    gps = [fr["ratio"] for fr in good_ps]
    gres_ps = [fr["residual"] for fr in good_ps]
    print(f"[3d] variant, pose group and t >= 3 s: {len(good_ps)}; ratio min {min(gps):.4f}, p1 {percentile(gps, 1):.4f}, "
          f"median {percentile(gps, 50):.4f}, max {max(gps):.4f}; residual p99 {percentile(gres_ps, 99):.4f}, max {max(gres_ps):.4f}")
    print(f"[3d]   blind frames with ratio < that min: {fmt_pct(sum(1 for fr in bad if fr['ratio'] < min(gps)), len(bad))}; "
          f"residual > that max: {fmt_pct(sum(1 for fr in bad if fr['residual'] > max(gres_ps)), len(bad))}, "
          f"> that p99: {fmt_pct(sum(1 for fr in bad if fr['residual'] > percentile(gres_ps, 99)), len(bad))}")
    means = [sum(fr["ratio"] for fr in r["frames"] if fr["state"] == "TRACKING") /
             max(1, sum(1 for fr in r["frames"] if fr["state"] == "TRACKING")) for r in passing]
    print(f"[3b]   per-run mean ratio over TRACKING frames, passing runs: min {min(means):.4f}, median {percentile(means, 50):.4f}, max {max(means):.4f}")
    return runs


def report_example(label, runs, gt, gt_ts, example):
    r = next((r for r in runs if r["rec"]["name"] == example), None)
    print(f"\n## [4] {example} under {label}\n")
    if r is None or not r["frames"]:
        print("no frames")
        return
    fr = r["frames"]
    print(f"outcome {r['rec']['outcome']}, blind {r['blind']} ({r['n_blind']} frames)")
    t0 = fr[0]["t"]
    w = [f for f in fr if f["t"] <= t0 + EXAMPLE_WINDOW_S + 1e-9]
    print(f"first {EXAMPLE_WINDOW_S:.0f} s from the first pose (t={t0:.1f}..{w[-1]['t']:.1f}): "
          f"x_est {w[0]['x']:.2f} -> {w[-1]['x']:.2f} (dx {w[-1]['x'] - w[0]['x']:.2f} m); "
          f"x error at end {w[-1]['ex']:.2f} m, position error {w[-1]['err']:.2f} m")
    # Largest x displacement of the estimate within any 4 s window in which every frame is TRACKING
    best = None
    for i, a in enumerate(fr):
        for b in fr[i:]:
            if b["t"] - a["t"] > EXAMPLE_WINDOW_S + 1e-9:
                break
            seg = [f for f in fr if a["t"] <= f["t"] <= b["t"]]
            if all(f["state"] == "TRACKING" for f in seg):
                dx = b["x"] - a["x"]
                if best is None or dx > best[0]:
                    best = (dx, a["t"], b["t"], seg)
    dx, ta, tb, seg = best
    rs = [f["ratio"] for f in seg]
    print(f"max x drift in a 4 s all-TRACKING window: {dx:.2f} m (t={ta:.1f}..{tb:.1f}); "
          f"ratio there mean {sum(rs) / len(rs):.3f}, min {min(rs):.3f}, max {max(rs):.3f}")
    # The 4 s window starting at the first frame with error > 2 m while TRACKING
    first = next((f for f in fr if f["state"] == "TRACKING" and f["err"] is not None and f["err"] > BLIND_ERR_M), None)
    if first is not None:
        seg = [f for f in fr if first["t"] <= f["t"] <= first["t"] + EXAMPLE_WINDOW_S + 1e-9]
        rs = [f["ratio"] for f in seg if f["state"] == "TRACKING"]
        print(f"first TRACKING frame with error > 2 m: t={first['t']:.1f}; next 4 s: x {seg[0]['x']:.2f} -> {seg[-1]['x']:.2f} "
              f"(dx {seg[-1]['x'] - seg[0]['x']:.2f} m), x error {seg[-1]['ex']:.2f} m, states "
              + ",".join(sorted({f['state'] for f in seg}))
              + f"; TRACKING ratio mean {sum(rs) / len(rs):.3f}, min {min(rs):.3f}, max {max(rs):.3f}")
    print("trace (t, state, ratio, residual, x_est, x_gt, err):")
    for f in fr:
        if f["t"] > t0 + 6.0 + 1e-9:
            break
        g = gt[nearest(gt_ts, f["t"])]
        print(f"    {f['t']:4.1f} {f['state']:12s} {f['ratio']:.3f} {f['residual']:.4f} {f['x']:7.2f} {g[1]:6.2f} {f['err']:7.2f}")


def check_same_data(suite_dirs):
    """Every run must replay the same dataset, so that one ground-truth file serves all of them."""
    data = set()
    for suite in suite_dirs:
        runs_dir = os.path.join(suite, "runs")
        for rec_dir in sorted(os.listdir(runs_dir)):
            args_path = os.path.join(runs_dir, rec_dir, "replay_args.json")
            if not os.path.isfile(args_path):  # *.log files, and runs that never reached the replay
                continue
            with open(args_path) as f:
                argv = json.load(f)["argv"]
            data.add(argv[argv.index("--data") + 1])
    if len(data) != 1:
        sys.exit(f"the runs replay {len(data)} datasets, expected one: {sorted(data)}")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("suites", nargs="+", metavar="SUITE_DIR",
                    help="output directory of scripts/replay_robustness.py; labelled by its base name, or by the path when base names repeat")
    ap.add_argument("--gt", required=True, help="traj_gt.txt of the dataset that every run replayed")
    ap.add_argument("--example", default=DEFAULT_EXAMPLE, help="run traced in section [4] (default: %(default)s)")
    args = ap.parse_args(argv)
    check_same_data(args.suites)
    gt = read_tum(args.gt)
    gt.sort()
    gt_ts = [g[0] for g in gt]
    gt_peak = max(math.dist(a[1:], b[1:]) / (b[0] - a[0]) for a, b in zip(gt, gt[1:]) if b[0] > a[0])
    print(f"# blind.py\n\nGT: {args.gt} ({len(gt)} poses, t={gt_ts[0]:.1f}..{gt_ts[-1]:.1f} s)")
    names = [os.path.basename(os.path.normpath(d)) for d in args.suites]
    suites = [(n if names.count(n) == 1 else d, d) for n, d in zip(names, args.suites)]
    runs = {label: report_suite(label, load_suite(d, gt, gt_ts), gt_peak) for label, d in suites}
    for label, _ in suites:
        report_example(label, runs[label], gt, gt_ts, args.example)
    return 0


if __name__ == "__main__":
    sys.exit(main())
