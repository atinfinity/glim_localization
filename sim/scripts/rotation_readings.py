#!/usr/bin/env python3
"""Readings of the fast rotation rule (docs/progress/2026-12-02-sim-rotation.md, issue 145) from finished runs.

  rotation_readings.py replay <out> [--run run] [--json <file>]
  rotation_readings.py bench <bench> --gt <traj_gt.txt> [--json <file>]

replay: the offline replay of localize.sh, <out>/<run>/traj_localization.txt and frames.csv against <out>/traj_gt.txt.
bench: the benchmark runs of sim/scripts/bench_run.sh, <bench>/<method>/run<k>/ (traj.txt, clouds.csv), against --gt (the
recording's traj_gt.txt). A run without resources.json (it did not finish), one that compare_methods.py marks "error" in
<bench>/benchmark.json, or one whose files cannot be read gets no verdict: it is listed as "error". The outcome of
compare_methods.py is copied beside each run, never decided here.

Every pose is matched to the ground truth by stamp (linear interpolation of the position and of the wrapped yaw). Its
translation error is the 3D distance, its yaw error the absolute wrapped difference. A pose or scan belongs to a phase by its
stamp, start included, end excluded. Per step k (the rule):
- holds the burst: max translation error over the poses of spin k and shake k below BURST_M, max yaw error below
  BURST_DEG, and at least POSED_SHARE of the scans of spin k and shake k have a pose;
- recovers: every pose of the last RECOVER_S of hold k and of cruise k within RECOVER_M and RECOVER_DEG, and at least
  one pose in each of the two windows;
- holds: both. First break: the lowest rate of a step that does not hold; later steps are marked after_break;
- silent (only for a step that does not hold the burst): replay, at least SILENT_SHARE of the burst poses beyond the
  bounds are TRACKING in frames.csv (False when none is beyond them); bench, at least SILENT_SHARE of the burst scans of
  clouds.csv got a pose (same stamp within 1 ms), since the benchmark records no state
  (docs/progress/2026-12-02-sim-rotation-readings.md).
Attributed: replay, step 1 holds; bench, the method has CONTROL_RUNS runs, none of them an error, and step 1 holds in
every one. Standard library only.
"""
import argparse
import bisect
import csv
import json
import math
import os
import sys

# Step k: (peak yaw rate [rad/s], spin, hold, shake, cruise [s]), from the entry (a test checks them against the world test)
STEPS = ((0.5, (8.0, 33.1327), (33.1327, 37.1327), (38.1327, 40.1327), (40.1327, 43.1327)),
         (1.0, (44.1327, 56.6991), (56.6991, 60.6991), (61.6991, 63.6991), (63.6991, 66.6991)),
         (2.0, (67.6991, 73.9823), (73.9823, 77.9823), (78.9823, 80.9823), (80.9823, 83.9823)),
         (3.0, (84.9823, 89.1711), (89.1711, 93.1711), (94.1711, 96.1711), (96.1711, 99.1711)))
BURST_M = 0.3
BURST_DEG = 3.0
POSED_SHARE = 0.95
RECOVER_S = 2.0
RECOVER_M = 0.1
RECOVER_DEG = 1.0
SILENT_SHARE = 0.95
CONTROL_RUNS = 3
STAMP_TOL_NS = 1000000


def read_tum(path):
    rows = [[float(v) for v in line.split()[:8]] for line in open(path) if line.strip() and not line.startswith("#")]
    if any(len(r) != 8 for r in rows):
        raise ValueError(f"{path}: expected 8 columns")
    return rows


def yaw(q):
    qx, qy, qz, qw = q
    return math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Truth:
    def __init__(self, rows):
        self.rows = rows
        self.t = [r[0] for r in rows]

    def at(self, t):
        """(x, y, z, yaw) at t; None outside the ground truth."""
        if not self.t or t < self.t[0] - 1e-9 or t > self.t[-1] + 1e-9:
            return None
        i = min(max(bisect.bisect_left(self.t, t), 1), len(self.rows) - 1)
        a, b = self.rows[i - 1], self.rows[i]
        w = 0.0 if b[0] == a[0] else (t - a[0]) / (b[0] - a[0])
        ya = yaw(a[4:8])
        return tuple(a[k] + w * (b[k] - a[k]) for k in (1, 2, 3)) + (ya + w * wrap(yaw(b[4:8]) - ya),)


def covering_truth(path):
    """The ground truth of path; ValueError when it does not cover the ladder (spin 1 to cruise 4), which would otherwise
    drop every pose and read as a break."""
    truth = Truth(read_tum(path))
    t0, t1 = STEPS[0][1][0], STEPS[-1][4][1]
    if not truth.t or truth.t[0] > t0 or truth.t[-1] < t1:
        span = f"{truth.t[0]:.3f} to {truth.t[-1]:.3f} s" if truth.t else "empty"
        raise ValueError(f"{path}: the ground truth ({span}) does not cover {t0} to {t1} s")
    return truth


def pose_errors(est, truth):
    """One dict per pose with a ground truth: t, e (3D distance [m]), eyaw (absolute wrapped yaw difference [deg])."""
    out = []
    for r in est:
        g = truth.at(r[0])
        if g is not None:
            out.append({"t": r[0], "e": math.dist(r[1:4], g[:3]), "eyaw": abs(math.degrees(wrap(yaw(r[4:8]) - g[3])))})
    return out


def inside(t, window):
    return window[0] <= t < window[1]


def last(window):
    return (window[1] - RECOVER_S, window[1])


def beyond(r):
    return r["e"] >= BURST_M or r["eyaw"] >= BURST_DEG


def ladder(rows, scans, has_pose, state_of=None):
    """The rule per step. rows: pose_errors; scans: the scan stamps [s]; has_pose(t): the scan got a pose;
    state_of(t): the frames.csv state (replay) or None (bench: silent from the posed share)."""
    steps, first_break = [], None
    for k, (rate, spin, hold, shake, cruise) in enumerate(STEPS, 1):
        burst = [r for r in rows if inside(r["t"], spin) or inside(r["t"], shake)]
        burst_scans = [t for t in scans if inside(t, spin) or inside(t, shake)]
        share = sum(map(has_pose, burst_scans)) / len(burst_scans) if burst_scans else 0.0
        mx = lambda p, key: max((r[key] for r in p), default=None)
        holds_burst = bool(burst) and mx(burst, "e") < BURST_M and mx(burst, "eyaw") < BURST_DEG and share >= POSED_SHARE
        windows = (last(hold), last(cruise))
        rec = [r for r in rows if any(inside(r["t"], w) for w in windows)]
        recovers = (all(any(inside(r["t"], w) for r in rec) for w in windows)
                    and all(r["e"] < RECOVER_M and r["eyaw"] < RECOVER_DEG for r in rec))
        silent = None
        if not holds_burst:
            if state_of is None:
                silent = share >= SILENT_SHARE
            else:
                bad = [r for r in burst if beyond(r)]
                silent = bool(bad) and sum(state_of(r["t"]) == "TRACKING" for r in bad) / len(bad) >= SILENT_SHARE
        part = lambda w: [r for r in burst if inside(r["t"], w)]
        steps.append({"step": k, "rate": rate, "spin_max_m": mx(part(spin), "e"), "spin_max_deg": mx(part(spin), "eyaw"),
                      "shake_max_m": mx(part(shake), "e"), "shake_max_deg": mx(part(shake), "eyaw"), "posed_share": share,
                      "recover_max_m": mx(rec, "e"), "recover_max_deg": mx(rec, "eyaw"), "holds_burst": holds_burst,
                      "recovers": recovers, "holds": holds_burst and recovers, "after_break": first_break is not None,
                      "silent": silent})
        if first_break is None and not (holds_burst and recovers):
            first_break = rate
    return {"steps": steps, "first_break": first_break}


# --- replay ----------------------------------------------------------------------------------------------------------

def replay(args):
    truth = covering_truth(os.path.join(args.out, "traj_gt.txt"))
    with open(os.path.join(args.out, args.run, "frames.csv")) as handle:
        frames = {round(int(r["stamp_ns"]) / 1e6): r for r in csv.DictReader(handle)}
    est = read_tum(os.path.join(args.out, args.run, "traj_localization.txt"))
    posed = {round(r[0] * 1000) for r in est}
    res = ladder(pose_errors(est, truth), [ms / 1000 for ms in sorted(frames)], lambda t: round(t * 1000) in posed,
                 lambda t: frames.get(round(t * 1000), {}).get("state"))
    res["attributed"] = res["steps"][0]["holds"]
    return {"mode": "replay", "runs": {"replay": res}}


# --- bench -----------------------------------------------------------------------------------------------------------

def bench_run(run_dir, truth):
    with open(os.path.join(run_dir, "clouds.csv")) as handle:
        clouds = [int(r["stamp_ns"]) for r in csv.DictReader(handle)]
    est = read_tum(os.path.join(run_dir, "traj.txt"))
    posed = sorted(round(r[0] * 1e9) for r in est)

    def has_pose(t):
        ns = round(t * 1e9)
        i = bisect.bisect_left(posed, ns - STAMP_TOL_NS)
        return i < len(posed) and posed[i] <= ns + STAMP_TOL_NS
    return ladder(pose_errors(est, truth), [ns / 1e9 for ns in clouds], has_pose)


def error_run(message):
    """A run with no verdict: the harness failed (listed as "error", never read as a measurement)."""
    return {"error": message, "steps": [], "first_break": "error"}


def checked_run(run_dir, truth, outcome):
    if not os.path.isfile(os.path.join(run_dir, "resources.json")):
        return error_run("no resources.json: the run did not finish")
    if outcome == "error":
        return error_run("compare_methods.py: error")
    try:
        return bench_run(run_dir, truth)
    except (OSError, ValueError, KeyError) as error:
        return error_run(str(error))


def outcomes(bench):
    """{(method, run): outcome} of compare_methods.py in <bench>/benchmark.json, {} without that file."""
    path = os.path.join(bench, "benchmark.json")
    if not os.path.isfile(path):
        return {}
    with open(path) as handle:
        report = json.load(handle)
    return {(m, r): x.get("outcome") for m, v in report["methods"].items() for r, x in v["runs"].items()}


def bench(args):
    truth = covering_truth(args.gt)
    own = outcomes(args.bench)
    methods = {}
    for m in sorted(os.listdir(args.bench)):
        d = os.path.join(args.bench, m)
        if m in ("bag", "maps", "offsets") or not os.path.isdir(d):
            continue
        runs = sorted(r for r in os.listdir(d) if r.startswith("run") and os.path.isdir(os.path.join(d, r)))
        if not runs:
            continue
        res = {}
        for r in runs:
            res[r] = checked_run(os.path.join(d, r), truth, own.get((m, r)))
            res[r]["outcome"] = own.get((m, r))
        attributed = len(runs) == CONTROL_RUNS and all("error" not in x and x["steps"][0]["holds"] for x in res.values())
        methods[m] = {"attributed": attributed, "runs": res}
    return {"mode": "bench", "methods": methods}


# --- output ----------------------------------------------------------------------------------------------------------

def f(v, d=4):
    return "-" if v is None else f"{v:.{d}f}"


def render(report):
    runs = (list(report["runs"].items()) if report["mode"] == "replay" else
            [(f"{m}/{r}", x) for m, v in report["methods"].items() for r, x in v["runs"].items()])
    lines = ["| Run | Step | A [rad/s] | spin max [m / deg] | shake max [m / deg] | posed | recovery max [m / deg] | holds "
             "| silent |", "|---|---|---|---|---|---|---|---|---|"]
    for name, res in runs:
        if "error" in res:
            lines.append(f"| {name} | error: {res['error']} | | | | | | | |")
        for s in res["steps"]:
            mark = " (after a break)" if s["after_break"] else ""
            lines.append(f"| {name} | {s['step']} | {s['rate']:g} | {f(s['spin_max_m'])} / {f(s['spin_max_deg'], 3)} | "
                         f"{f(s['shake_max_m'])} / {f(s['shake_max_deg'], 3)} | {s['posed_share']:.3f} | "
                         f"{f(s['recover_max_m'])} / {f(s['recover_max_deg'], 3)} | {'yes' if s['holds'] else 'no'}{mark} | "
                         f"{s['silent']} |")
    lines += ["", "| Run | First break [rad/s] | Attributed | Outcome |", "|---|---|---|---|"]
    if report["mode"] == "replay":
        lines += [f"| {n} | {r['first_break']} | {r['attributed']} | - |" for n, r in runs]
    else:
        lines += [f"| {m}/{r} | {x['first_break']} | {v['attributed']} | {x['outcome']} |"
                  for m, v in report["methods"].items() for r, x in v["runs"].items()]
    return "\n".join(lines) + "\n"


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest="mode", required=True)
    p = sub.add_parser("replay")
    p.add_argument("out")
    p.add_argument("--run", default="run")
    p.add_argument("--json")
    p = sub.add_parser("bench")
    p.add_argument("bench")
    p.add_argument("--gt", required=True)
    p.add_argument("--json")
    args = parser.parse_args(argv)
    try:
        report = replay(args) if args.mode == "replay" else bench(args)
    except (OSError, ValueError, KeyError) as error:
        sys.stderr.write(f"error: {error}\n")
        return 2
    if args.json:
        with open(args.json, "w") as handle:
            json.dump(report, handle, indent=1)
            handle.write("\n")
    sys.stdout.write(render(report))
    return 0


if __name__ == "__main__":
    sys.exit(main())
