#!/usr/bin/env python3
"""Readings of the corridor rule v1 (docs/progress/2026-12-02-sim-corridor.md, issue 145) from finished runs.

  corridor_readings.py replay <corridor out> <control out> [--run run] [--json <file>]
  corridor_readings.py bench <corridor bench> <control bench> --gt <traj_gt.txt> [--json <file>]

replay: the offline replay of localize.sh, <out>/<run>/traj_localization.txt and frames.csv against <out>/traj_gt.txt.
bench: the benchmark runs of sim/scripts/bench_run.sh, <bench>/<method>/run<k>/ (traj.txt, clouds.csv), against --gt (the
corridor's traj_gt.txt). A run without resources.json (it did not finish), one that compare_methods.py marks "error" in
<corridor bench>/benchmark.json, or one whose files cannot be read gets no verdict: it is listed as "error". Attribution reads the outcomes of scripts/compare_methods.py in <control bench>/benchmark.json
and never decides an outcome itself.

Every pose is matched to the ground truth by stamp (linear interpolation; yaw of the nearer sample). The phase of a pose is
the x of the ground truth at its stamp: A up to PHASE_B[0], B strictly between, C from PHASE_B[1]. e_x is estimate minus
truth. Per run (the rule): e_x at the last pose of B, max |e_x| over B, max |e_x| over the poses of the last 5 s of the
recording, max |e_y|, |e_z| and yaw error over B, the speed-dip change, and drifts / holds / fails otherwise, silent,
recovers in C, attributed.

The state behind "silent" (fixed before the benchmark session, docs/progress/2026-12-02-sim-corridor-readings.md):
- replay: the state column of frames.csv, the share of the B poses that are TRACKING;
- node (bench): the share of the B clouds of clouds.csv that got a pose. The node publishes no pose for a LOST frame, and
  the benchmark records no state, so this sees LOST but not DEGRADED. The baseline has no state; the same source applies.

Supplementary readings, added after the first look (beside the rule, never replacing it): the onset (stamp and ground truth x
of the first pose with |e_x| above ONSET_M) and, for the replay, the share of each num_tiles value per phase.
Standard library only.
"""
import argparse
import bisect
import csv
import json
import math
import os
import sys

PHASE_B = (72.4, 179.9)  # the x bounds of phase B, from the entry (a test checks them against the world test)
DRIFT_M = 0.5
CROSS_M = 0.1
YAW_DEG = 1.0
SILENT_SHARE = 0.95
RECOVER_M = 0.1
LAST_S = 5.0
DIP_X = (110.0, 132.0)
CONTROL_M = 0.1  # first look: the control replay within 0.1 m and 1 deg from 3 s on
CONTROL_FROM_S = 3.0
CONTROL_RUNS = 3  # benchmark: the control is pass 3 of 3 for the method
ONSET_M = 0.5
STAMP_TOL_NS = 1000000


def read_tum(path):
    rows = [[float(v) for v in line.split()[:8]] for line in open(path) if line.strip() and not line.startswith("#")]
    if any(len(r) != 8 for r in rows):
        raise ValueError(f"{path}: expected 8 columns")
    return rows


def yaw(q):
    qx, qy, qz, qw = q
    return math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))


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
        return tuple(a[k] + w * (b[k] - a[k]) for k in (1, 2, 3)) + (yaw((a if w < 0.5 else b)[4:8]),)

    @property
    def end(self):
        return self.t[-1]


def phase(x):
    return "A" if x <= PHASE_B[0] else ("B" if x < PHASE_B[1] else "C")


def pose_errors(est, truth):
    """One dict per pose with a ground truth: t, x (truth), phase, ex, ey, ez, eyaw (deg, absolute)."""
    out = []
    for r in est:
        g = truth.at(r[0])
        if g is None:
            continue
        dyaw = (yaw(r[4:8]) - g[3] + math.pi) % (2 * math.pi) - math.pi
        out.append({"t": r[0], "x": g[0], "phase": phase(g[0]), "ex": r[1] - g[0], "ey": r[2] - g[1], "ez": r[3] - g[2],
                    "eyaw": abs(math.degrees(dyaw))})
    return out


def upper_median(values):
    return sorted(values)[len(values) // 2] if values else None


def phase_table(rows, state_of=None, inlier_of=None):
    """Per phase: poses, e_x first / last, max |e_x|, |e_y|, |e_z|, yaw; with state_of the TRACKING share of the poses, with
    inlier_of the median (upper) and min inlier ratio. A phase without poses has n 0 and nothing else."""
    out = {}
    for ph in "ABC":
        p = [r for r in rows if r["phase"] == ph]
        if not p:
            out[ph] = {"n": 0}
            continue
        d = {"n": len(p), "t": [p[0]["t"], p[-1]["t"]], "ex_first": p[0]["ex"], "ex_last": p[-1]["ex"],
             "max_abs_ex": max(abs(r["ex"]) for r in p), "max_abs_ey": max(abs(r["ey"]) for r in p),
             "max_abs_ez": max(abs(r["ez"]) for r in p), "max_yaw_deg": max(r["eyaw"] for r in p)}
        if state_of is not None:
            d["tracking_share"] = sum(state_of(r["t"]) == "TRACKING" for r in p) / len(p)
        if inlier_of is not None:
            values = [v for v in (inlier_of(r["t"]) for r in p) if v is not None]
            d["inlier_median"], d["inlier_min"] = upper_median(values), (min(values) if values else None)
        out[ph] = d
    return out


def rule(rows, phases, end_s, silent_share):
    """The per-run quantities and verdicts of rule v1. silent_share: the share behind "silent" (source by mode)."""
    b = phases["B"]
    if not b["n"]:
        return {"verdict": "no_pose_in_B"}
    near = lambda x: min(rows, key=lambda r: abs(r["x"] - x))["ex"]
    last = [r for r in rows if r["t"] >= end_s - LAST_S]
    drifts = b["max_abs_ex"] >= DRIFT_M and b["max_abs_ey"] < CROSS_M and b["max_yaw_deg"] < YAW_DEG
    verdict = "drifts" if drifts else ("holds" if b["max_abs_ex"] < DRIFT_M else "fails_otherwise")
    return {"ex_end_B": b["ex_last"], "max_abs_ex_B": b["max_abs_ex"], "max_abs_ey_B": b["max_abs_ey"],
            "max_abs_ez_B": b["max_abs_ez"], "max_yaw_deg_B": b["max_yaw_deg"],
            "max_abs_ex_last5": max(abs(r["ex"]) for r in last) if last else None,
            "dip_change": abs(near(DIP_X[1]) - near(DIP_X[0])), "verdict": verdict,
            "silent_share_B": silent_share, "silent": (silent_share >= SILENT_SHARE) if drifts and silent_share is not None else None,
            # no pose in the last 5 s is not a recovery
            "recovers_C": all(abs(r["ex"]) < RECOVER_M for r in last) if last else False}


def within_from(rows, t0, limit_m, limit_deg):
    """Every pose from t0 + CONTROL_FROM_S on within limit_m (3D) and limit_deg; False without such a pose."""
    late = [r for r in rows if r["t"] - t0 >= CONTROL_FROM_S]
    return bool(late) and all(math.hypot(r["ex"], r["ey"], r["ez"]) < limit_m and r["eyaw"] < limit_deg for r in late)


def onset(rows):
    """Supplementary (added after the first look): (t, truth x) of the first pose with |e_x| above ONSET_M, or None."""
    return next(([r["t"], r["x"]] for r in rows if abs(r["ex"]) > ONSET_M), None)


# --- replay ----------------------------------------------------------------------------------------------------------

def read_frames(path):
    with open(path) as handle:
        return {round(int(r["stamp_ns"]) / 1e6): r for r in csv.DictReader(handle)}


def replay_run(out, run):
    truth = Truth(read_tum(os.path.join(out, "traj_gt.txt")))
    frames = read_frames(os.path.join(out, run, "frames.csv"))
    rows = pose_errors(read_tum(os.path.join(out, run, "traj_localization.txt")), truth)
    state_of = lambda t: frames.get(round(t * 1000), {}).get("state")
    inlier_of = lambda t: float(frames[round(t * 1000)]["inlier_ratio"]) if round(t * 1000) in frames else None
    phases = phase_table(rows, state_of, inlier_of)
    result = {"phases": phases, "rule": rule(rows, phases, truth.end, phases["B"].get("tracking_share")),
              "within_0p1_1deg_from_3s": within_from(rows, truth.t[0], CONTROL_M, YAW_DEG)}
    tiles = {}
    for f in frames.values():
        g = truth.at(int(f["stamp_ns"]) / 1e9)
        if g is not None:
            tiles.setdefault(phase(g[0]), {}).setdefault(f["num_tiles"], 0)
            tiles[phase(g[0])][f["num_tiles"]] += 1
    result["supplementary_after_first_look"] = {
        "onset_t_x": onset(rows),
        "num_tiles_share": {ph: {k: v / sum(c.values()) for k, v in sorted(c.items())} for ph, c in sorted(tiles.items())}}
    return result


def replay(args):
    corridor, control = replay_run(args.corridor, args.run), replay_run(args.control, args.run)
    ok = control["within_0p1_1deg_from_3s"]
    r = corridor["rule"]
    r["attributed"] = ok if r.get("verdict") == "drifts" else None
    control["rule"]["attributed"] = None
    return {"mode": "replay", "control_within_0p1_1deg_from_3s": ok, "corridor": corridor, "control": control}


# --- bench -----------------------------------------------------------------------------------------------------------

def bench_run(run_dir, truth):
    with open(os.path.join(run_dir, "clouds.csv")) as handle:
        clouds = [int(r["stamp_ns"]) for r in csv.DictReader(handle)]
    est = read_tum(os.path.join(run_dir, "traj.txt"))
    rows = pose_errors(est, truth)
    posed = sorted(round(r[0] * 1e9) for r in est)
    def has_pose(ns):
        i = bisect.bisect_left(posed, ns - STAMP_TOL_NS)
        return i < len(posed) and posed[i] <= ns + STAMP_TOL_NS
    in_b = [ns for ns in clouds if truth.at(ns / 1e9) is not None and phase(truth.at(ns / 1e9)[0]) == "B"]
    share = sum(map(has_pose, in_b)) / len(in_b) if in_b else None
    phases = phase_table(rows)
    result = {"phases": phases, "rule": rule(rows, phases, truth.end, share)}
    result["supplementary_after_first_look"] = {"onset_t_x": onset(rows)}
    return result


def error_run(message):
    """A run with no verdict: the harness failed (listed as "error", never read as a measurement)."""
    return {"error": message, "phases": {}, "rule": {"verdict": "error"}, "supplementary_after_first_look": {"onset_t_x": None}}


def own_outcomes(bench):
    """{(method, run): outcome} of compare_methods.py in <bench>/benchmark.json, {} without that file."""
    path = os.path.join(bench, "benchmark.json")
    if not os.path.isfile(path):
        return {}
    with open(path) as handle:
        report = json.load(handle)
    return {(m, r): x.get("outcome") for m, v in report["methods"].items() for r, x in v["runs"].items()}


def checked_run(run_dir, truth, outcome):
    """bench_run, or error_run without resources.json (no run, bench_run.sh), with an "error" outcome of compare_methods.py
    or with a file that cannot be read."""
    if not os.path.isfile(os.path.join(run_dir, "resources.json")):
        return error_run("no resources.json: the run did not finish")
    if outcome == "error":
        return error_run("compare_methods.py: error")
    try:
        return bench_run(run_dir, truth)
    except (OSError, ValueError, KeyError) as error:
        return error_run(str(error))


def control_outcomes(bench):
    with open(os.path.join(bench, "benchmark.json")) as handle:
        report = json.load(handle)
    return {m: [x.get("outcome") for _, x in sorted(v["runs"].items())] for m, v in report["methods"].items()}


def list_runs(bench):
    out = {}
    for m in sorted(os.listdir(bench)):
        d = os.path.join(bench, m)
        if m in ("bag", "maps", "offsets") or not os.path.isdir(d):
            continue
        runs = sorted(r for r in os.listdir(d) if r.startswith("run") and os.path.isdir(os.path.join(d, r)))
        if runs:
            out[m] = runs
    return out


def bench(args):
    truth = Truth(read_tum(args.gt))
    outcomes = control_outcomes(args.control)
    own = own_outcomes(args.corridor)
    methods = {}
    for m, runs in list_runs(args.corridor).items():
        control = outcomes.get(m, [])
        passes = len(control) == CONTROL_RUNS and all(o == "pass" for o in control)
        methods[m] = {"control_outcomes": control, "control_pass": passes, "runs": {}}
        for r in runs:
            res = checked_run(os.path.join(args.corridor, m, r), truth, own.get((m, r)))
            res["rule"]["attributed"] = passes if res["rule"].get("verdict") == "drifts" else None
            methods[m]["runs"][r] = res
    return {"mode": "bench", "methods": methods}


# --- output ----------------------------------------------------------------------------------------------------------

def f(v, d=3):
    return "-" if v is None else f"{v:.{d}f}"


def render(report):
    lines = ["| World | Phase | Poses | e_x first / last [m] | max \\|e_x\\| [m] | max \\|e_y\\| / \\|e_z\\| [m] | max yaw error [deg] "
             "| State share | Inlier ratio median (min) |", "|---|---|---|---|---|---|---|---|---|"]
    runs = ([("corridor", report["corridor"]), ("control", report["control"])] if report["mode"] == "replay" else
            [(f"{m}/{r}", x) for m, v in report["methods"].items() for r, x in v["runs"].items()])
    for name, res in runs:
        if "error" in res:
            lines.append(f"| {name} | error: {res['error']} | | | | | | | |")
        for ph, d in res["phases"].items():
            if not d["n"]:
                lines.append(f"| {name} | {ph} | 0 | - | - | - | - | - | - |")
                continue
            lines.append(f"| {name} | {ph} | {d['n']} | {f(d['ex_first'])} / {f(d['ex_last'])} | {f(d['max_abs_ex'])} | "
                         f"{f(d['max_abs_ey'])} / {f(d['max_abs_ez'])} | {f(d['max_yaw_deg'])} | {f(d.get('tracking_share'))} | "
                         f"{f(d.get('inlier_median'))} ({f(d.get('inlier_min'))}) |")
    lines += ["", "| Run | Verdict | Silent (share) | Recovers in C | max \\|e_x\\| last 5 s [m] | Dip change [m] | Attributed "
              "| Onset t, x (after the first look) |", "|---|---|---|---|---|---|---|---|"]
    for name, res in runs:
        r = res["rule"]
        lines.append(f"| {name} | {r['verdict']} | {r.get('silent')} ({f(r.get('silent_share_B'))}) | {r.get('recovers_C')} | "
                     f"{f(r.get('max_abs_ex_last5'))} | {f(r.get('dip_change'))} | {r.get('attributed')} | "
                     f"{res['supplementary_after_first_look']['onset_t_x']} |")
    return "\n".join(lines) + "\n"


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest="mode", required=True)
    p = sub.add_parser("replay")
    p.add_argument("corridor")
    p.add_argument("control")
    p.add_argument("--run", default="run")
    p.add_argument("--json")
    p = sub.add_parser("bench")
    p.add_argument("corridor")
    p.add_argument("control")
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
