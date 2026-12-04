#!/usr/bin/env python3
"""Per-stamp table of the frozen rule on #210: the yaw search at later start stamps of the OS1-128 tail.

Rule: https://github.com/atinfinity/glim_localization/issues/210#issuecomment-7414627553 ("Reported per stamp").
SWEEP is the output of scripts/os1_128_pose_sweep.sh with SWEEP_STAMPS: one directory per start stamp holding the runs
exact_nosearch, exact_search and yaw90_search. --reference is the earlier run tracked through the stamps (frames.csv,
r_tracked), --data the replay dataset (imu.csv), --gt GLIM's traj_glim.txt. Each stamp is paired with the reference
frame and GLIM pose nearest in time within 0.01 s; the mean gyro norm is over the IMU samples of the reference frame
interval [that frame, the next reference frame). GLIM's speed is the central difference of its neighbouring poses. The
search is summary.json's init_search, else the search line of replay.log (a rejected search ends LOST without
summary.json); for OUT_OF_RANGE, r_search is the score of the match beyond the bound and the runner-up the best within
it. "accepted pose" classifies the tracker's frame-0 pose (traj_localization.txt) against GLIM. Classes and ATE as
frame_signals.py (rule on #5). Missing values print n/a. Pure Python, deterministic.
"""
import argparse
import csv
import json
import math
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from frame_signals import MAX_DIFF_S, ate, classify, load_run, nearest, read_tum, rot_deg  # noqa: E402

RUNS = ("exact_nosearch", "exact_search", "yaw90_search")
COUNTS = r"(\d+) of (\d+) candidates in ([0-9.]+) s"
# (reason, pattern with the score s, yaw y and runner-up r) for the messages of candidate_search.cpp
N = r"-?[0-9.]+"
MESSAGES = (
    ("NONE", rf"accepted a yaw correction of (?P<y>{N}) deg with inlier ratio (?P<s>{N}) \(runner-up (?P<r>{N})"),
    ("AMBIGUOUS", rf"ambiguous: inlier ratio (?P<s>{N}) at a yaw correction of (?P<y>{N}) deg and (?P<r>{N}) at"),
    ("OUT_OF_RANGE", rf"out of range: inlier ratio (?P<s>{N}) at a yaw correction of (?P<y>{N}) deg .*?\(best within (?P<r>{N});"),
    ("LOW_SCORE", rf"best inlier ratio (?P<s>{N}) \(yaw correction (?P<y>{N}) deg\) is below {N} \((?:[^)]*?runner-up (?P<r>{N}) at)?"),
    ("TRUNCATED", rf"ran out after .*?\(best inlier ratio (?P<s>{N}) at a yaw correction of (?P<y>{N}) deg(?:, runner-up (?P<r>{N}) at)?"),
)
# The search line itself, not other lines that name the search (the sparse-frame warning); as frame_signals.load_run
SEARCH_LINE = r"initial pose search \(.*?\) at \S+ s(: | rejected the given pose: )"



def fmt(v, digits=3):
    return "n/a" if v is None or not math.isfinite(v) else f"{v:.{digits}f}"


def rows(path):
    return list(csv.DictReader(open(path))) if os.path.isfile(path) else []


def ratio(row):
    return float(row["inlier_ratio"]) if row and row["result"] == "estimated" and row["inlier_ratio"] else None


def search_of(path):
    p = os.path.join(path, "summary.json")
    s = json.load(open(p)).get("init_search") if os.path.isfile(p) else None
    if s:
        return {"result": s["result"], "reason": s["reason"], "score": s["score"], "yaw": s["yaw_offset_deg"],
                "runner_up": s["runner_up_score"], "candidates": f"{s['candidates']} of {s['candidates_total']}", "seconds": s["seconds"]}
    log = open(os.path.join(path, "replay.log"), errors="replace").read() if os.path.isfile(os.path.join(path, "replay.log")) else ""
    line = next((l for l in log.splitlines() if re.search(SEARCH_LINE, l)), None)
    if line is None:
        return None
    counts = re.search(COUNTS, line)
    out = {"result": "REJECTED" if "rejected the given pose:" in line else "ACCEPTED", "reason": "NO_CANDIDATE", "score": None,
           "yaw": None, "runner_up": None, "candidates": f"{counts[1]} of {counts[2]}" if counts else None, "seconds": float(counts[3]) if counts else None}
    for reason, pattern in MESSAGES:
        m = re.search(pattern, line)
        if m:
            g = m.groupdict()
            out.update(reason=reason, score=float(g["s"]), yaw=float(g["y"]), runner_up=float(g["r"]) if g.get("r") else None)
            break
    return out


def given_pose(path):
    p = os.path.join(path, "replay_args.json")
    if not os.path.isfile(p):
        return None
    argv = json.load(open(p))["argv"]
    i = argv.index("--init-pose")
    return [float(v) for v in argv[i + 1:i + 8]]


def stamp_report(stamp, sweep, ref_rows, ref_ts_ns, imu, gt, gt_ts):
    t = float(stamp)
    print(f"\n## {stamp} s\n")
    k = nearest([v * 1e-9 for v in ref_ts_ns], t)
    paired = k is not None and abs(ref_ts_ns[k] * 1e-9 - t) <= MAX_DIFF_S
    r_tracked = ratio(ref_rows[k]) if paired else None
    gyro = None
    if paired and k + 1 < len(ref_rows):
        g = [n for s, n in imu if ref_ts_ns[k] <= s < ref_ts_ns[k + 1]]
        gyro = sum(g) / len(g) if g else None
    j = nearest(gt_ts, t)
    speed = None
    if j is not None and abs(gt_ts[j] - t) <= MAX_DIFF_S and len(gt) > 1:
        a, b = gt[max(j - 1, 0)], gt[min(j + 1, len(gt) - 1)]
        speed = math.dist(a[1:4], b[1:4]) / (b[0] - a[0])
    print(f"scan: mean gyro norm {fmt(gyro)} rad/s; GLIM speed {fmt(speed)} m/s; r_tracked {fmt(r_tracked)}")
    r_first = r_search = None
    for name in RUNS:
        path = os.path.join(sweep, stamp, name)
        if not os.path.isfile(os.path.join(path, "exit_code")):
            print(f"{name}: missing")
            continue
        run = load_run(name, path, gt, gt_ts)
        fr = rows(os.path.join(path, "frames.csv"))
        line = f"{name}: outcome {run['outcome']}{' (VOID)' if run['void'] else ''}, exit {run['exit']}"
        given, est, s = given_pose(path), run["frames"], {}
        if name.endswith("_nosearch"):
            r_first = ratio(fr[0]) if fr else None
            line += f"; r_first {fmt(r_first)}; frames 1 to 3: " + ", ".join(fmt(ratio(r)) for r in fr[1:4])
        else:
            s = search_of(path) or {}
            if not s:
                line += "; search: none"
            else:
                gap = s["score"] - s["runner_up"] if s["score"] is not None and s["runner_up"] is not None else None
                line += (f"; search {s['result']} ({s['reason']}): r_search {fmt(s['score'])} at a yaw correction of {fmt(s['yaw'], 1)} deg, "
                         f"runner-up {fmt(s['runner_up'])}, gap {fmt(gap)}, {s['candidates'] or 'n/a'} candidates in {fmt(s['seconds'])} s")
                if name == "exact_search":
                    r_search = s["score"]
        traj = read_tum(os.path.join(path, "traj_localization.txt")) if est else []
        first = traj[0] if traj and fr and fr[0]["result"] == "estimated" else None
        if first and given:
            line += f"; frame 0 from the given pose {math.dist(first[1:4], given[0:3]):.3f} m, {rot_deg(first[4:8], given[3:7]):.2f} deg"
        else:
            line += "; frame 0 not estimated" if fr else "; no frames"
        print(line)
        if name.endswith("_search") and s.get("result") == "ACCEPTED" and est:
            states = ", ".join(f"{st} {sum(1 for f in est if f['state'] == st)}" for st in ("TRACKING", "DEGRADED", "LOST"))
            classes = [classify(f["pos"], f["rot"]) if f["pos"] is not None else "unpaired" for f in est]
            rmse, n = ate(est)
            right = "n/a" if not first or est[0]["pos"] is None else (
                f"{classify(est[0]['pos'], est[0]['rot'])} ({est[0]['pos']:.3f} m, {est[0]['rot']:.2f} deg from GLIM)")
            print(f"  accepted: {states}; " + ", ".join(f"{c} {classes.count(c)}" for c in ("right", "between", "wrong", "unpaired"))
                  + f"; ATE rmse {fmt(rmse, 4)} m over {n} paired; accepted pose {right}")
    diff = lambda a, b: a - b if a is not None and b is not None else None  # noqa: E731
    print(f"r_tracked - r_first {fmt(diff(r_tracked, r_first))}; r_search - r_first {fmt(diff(r_search, r_first))}")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("sweep", help="os1_128_pose_sweep.sh output with SWEEP_STAMPS (<stamp>/<run>/)")
    ap.add_argument("--reference", required=True, help="run directory of the earlier tracked run (frames.csv)")
    ap.add_argument("--data", required=True, help="replay dataset (imu.csv)")
    ap.add_argument("--gt", required=True, help="GLIM's traj_glim.txt (TUM, T_world_imu)")
    args = ap.parse_args(argv)
    stamps = sorted((d for d in os.listdir(args.sweep) if re.fullmatch(r"[0-9]+(\.[0-9]+)?", d)), key=float)
    if not stamps:
        sys.exit(f"{args.sweep} has no start stamp directory")
    ref_rows = rows(os.path.join(args.reference, "frames.csv"))
    ref_ts_ns = [int(r["stamp_ns"]) for r in ref_rows]
    with open(os.path.join(args.data, "imu.csv")) as f:
        imu = [(int(r["stamp_ns"]), math.sqrt(sum(float(r[f"gyro_{a}"]) ** 2 for a in "xyz"))) for r in csv.DictReader(f)]
    gt = read_tum(args.gt)
    print(f"# yaw_search_starts.py\n\nsweep: {args.sweep}\nreference: {args.reference} ({len(ref_rows)} frames)\ngt: {args.gt} ({len(gt)} poses)")
    for stamp in stamps:
        stamp_report(stamp, args.sweep, ref_rows, ref_ts_ns, imu, gt, [p[0] for p in gt])
    return 0


if __name__ == "__main__":
    sys.exit(main())
