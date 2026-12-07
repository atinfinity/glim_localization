#!/usr/bin/env python3
"""Split the benchmark latency of the R2 node into stages (rule: https://github.com/atinfinity/glim_localization/issues/272#issuecomment-7474070114).

  python3 -I scripts/stage_breakdown.py --trace <run dir>... --no-trace <run dir>... [--out <prefix>]

A run dir is one bench/<method>/run<k> of sim/scripts/bench_run.sh. --trace runs have stages.csv
(SIM_BENCH_STAGE_TRACE=1); --no-trace runs only clouds.csv and poses.csv (they give the baseline latency for check 3).
Standard library only. Writes <prefix>.md and <prefix>.json (default: print Markdown to stdout).

Latency of a scan = recorder receives the pose (t10) minus recorder receives the cloud (t0), as in compare_methods.py.
Stages, all in ns on CLOCK_MONOTONIC: S1 = t1-t0 (signed), S2 = t2-t1, S3 = t3-t2, S4 = t6-t3 with t6 = t8 - processing_time,
S4a = clamp(t5-t3, 0, S4), S4b = S4-S4a, S5 = processing_time, S6 = t9-t8, S7 = t10-t9. After-pose publishing t11-t9 is
reported beside them and is not part of the latency. Join: trace stamp to the recorder's stamp within 1 ms.
Not checked here (they need other files): compare_methods outcome, load, foreign containers, commits or images, GPU evidence.
"""
import argparse
import bisect
import csv
import json
import os
import sys

WINDOW_S = 2.0  # the scan window starts 2 s after the first cloud (compare_methods.py)
STAMP_TOL_NS = 1000000  # the join: nearest millisecond
CLOSURE_NS = 1000
COVERAGE_MIN = 0.99
BOUND_STAGES = ("S1", "S4b", "S7")  # the stages the trace only bounds
BOUND_MAX_SHARE = 0.25
STAGES = ("S1", "S2", "S3", "S4", "S4a", "S4b", "S5", "S6", "S7")
SUM_STAGES = ("S1", "S2", "S3", "S4a", "S4b", "S5", "S6", "S7")  # S4 = S4a + S4b is shown, not added twice
MARKS = ("t1_in_ns", "t2_convert_ns", "t3_pre_ns", "t5_imu_ns", "t8_status_ns", "t9_pose_ns")
REQUIRED = tuple(m for m in MARKS if m != "t5_imu_ns")  # an empty t5 only puts all of S4 into S4b
PROBES = {"S1": "a probe of the transport into the node (DDS delivery)", "S7": "a probe of the transport out to the recorder",
          "S4b": "a measurement-only patch of GLIM's odometry thread under third_party/patches (not applied by default)"}


def stamp_ns(text):
    """'123.456000000' -> ns, exactly (no float)."""
    whole, _, frac = text.strip().partition(".")
    return int(whole) * 1000000000 + int((frac + "000000000")[:9])


def optional_int(text):
    return int(text) if text not in (None, "") else None


def read_recorder(run):
    with open(os.path.join(run, "clouds.csv")) as handle:
        clouds = sorted((int(r["stamp_ns"]), int(r["recv_ns"])) for r in csv.DictReader(handle))
    with open(os.path.join(run, "poses.csv")) as handle:
        poses = [(int(r["stamp_ns"]), int(r["recv_ns"])) for r in csv.DictReader(handle)]
    return clouds, poses


def nearest(stamps, value, tol):
    """The stamp of the sorted list nearest to value within tol, or None (linear scan from bisect)."""
    i = bisect.bisect_left(stamps, value)
    near = [stamps[j] for j in (i - 1, i) if 0 <= j < len(stamps)]
    best = min(near, key=lambda c: abs(c - value)) if near else None
    return best if best is not None and abs(best - value) <= tol else None


def scans_with_pose(clouds, poses):
    """(cloud stamp, t0, t10) of the clouds in the window that have a pose: the first pose per cloud, within 1 ms."""
    if not clouds:
        return []
    stamps = [s for s, _ in clouds]
    t0 = {}
    for s, r in clouds:
        t0.setdefault(s, r)
    start = stamps[0] + int(WINDOW_S * 1e9) - 1000
    t10 = {}
    for s, r in poses:
        c = nearest(stamps, s, STAMP_TOL_NS)
        if c is not None and c not in t10:
            t10[c] = r
    return [(s, t0[s], t10[s]) for s in sorted(t0) if s >= start and s in t10]


def read_trace(path):
    """{stamp ns: row} with the marks as ints or None; a row with an unreadable field is kept as None for that field."""
    rows = {}
    with open(path) as handle:
        for r in csv.DictReader(handle):
            try:
                row = {k: optional_int(r.get(k)) for k in MARKS + ("t11_last_ns",)}
                pt = r.get("processing_time_s")
                row["pt_ns"] = round(float(pt) * 1e9) if pt not in (None, "") else None
                rows[stamp_ns(r["stamp"])] = row
            except (ValueError, KeyError):
                continue
    return rows


def stages_of(t0, t10, row):
    """The stage durations in ns of one scan, or None when the row is not complete and monotone (t1<=t2<=t3<=t6<=t8<=t9)."""
    if row is None or any(row[k] is None for k in REQUIRED) or row["pt_ns"] is None:
        return None
    t1, t2, t3, t5, t8, t9 = (row[k] for k in MARKS)
    t6 = t8 - row["pt_ns"]
    if not t1 <= t2 <= t3 <= t6 <= t8 <= t9:
        return None
    s4 = t6 - t3
    s4a = 0 if t5 is None else min(max(t5 - t3, 0), s4)  # t5 can be before t3; none: all of S4 is S4b
    st = {"S1": t1 - t0, "S2": t2 - t1, "S3": t3 - t2, "S4": s4, "S4a": s4a, "S4b": s4 - s4a, "S5": t8 - t6, "S6": t9 - t8,
          "S7": t10 - t9}
    st["no_t5"] = t5 is None
    st["after"] = row["t11_last_ns"] - t9 if row["t11_last_ns"] is not None else None
    return st


def percentile(values, q):
    v = sorted(values)
    if not v:
        return None
    k = (len(v) - 1) * q
    lo = int(k)
    return v[lo] + (v[min(lo + 1, len(v) - 1)] - v[lo]) * (k - lo)


def mean(values):
    return sum(values) / len(values) if values else None


def analyse_run(run, traced):
    """The numbers of one run (ms), with its void reasons."""
    out = {"run": run, "trace": traced, "void": []}
    clouds, poses = read_recorder(run)
    scans = scans_with_pose(clouds, poses)
    lat = [(r - t0) for _, t0, r in scans]
    out.update(clouds=len(clouds), window_poses=len(scans),
               latency_median_ms=percentile(lat, 0.5) / 1e6 if lat else None,
               latency_mean_ms=mean(lat) / 1e6 if lat else None)
    if not os.path.exists(os.path.join(run, "resources.json")):
        out["void"].append("no resources.json: the recorder did not get every cloud, or the run did not finish")
    if not traced:
        if os.path.exists(os.path.join(run, "stages.csv")):
            out["void"].append("no-trace run was traced (GLIM_LOCALIZATION_STAGE_TRACE set?)")
        return out
    path = os.path.join(run, "stages.csv")
    if not os.path.exists(path):
        out["void"].append("no stages.csv in a run given as --trace")
        return out
    trace = read_trace(path)
    keys = sorted(trace)
    counted, closure_bad = [], 0
    for s, t0, t10 in scans:
        key = nearest(keys, s, STAMP_TOL_NS)
        st = stages_of(t0, t10, trace.get(key)) if key is not None else None
        if st is None:
            continue
        if abs(sum(st[k] for k in SUM_STAGES) - (t10 - t0)) > CLOSURE_NS:
            closure_bad += 1
        counted.append((t10 - t0, st))
    n = len(scans)
    out["counted"] = len(counted)
    out["coverage"] = len(counted) / n if n else 0.0
    out["closure_failures"] = closure_bad
    if out["coverage"] < COVERAGE_MIN:
        out["void"].append(f"coverage {100 * out['coverage']:.1f} % < 99 %")
    mean_lat = mean([latency for latency, _ in counted])
    out["counted_mean_latency_ms"] = mean_lat / 1e6 if counted else None
    table = {}
    out["scans_without_t5"] = sum(1 for _, st in counted if st["no_t5"])
    for name in STAGES + ("after",):
        v = [st[name] for _, st in counted if st[name] is not None]
        if v:
            m = mean(v)
            table[name] = {"mean_ms": m / 1e6, "median_ms": percentile(v, 0.5) / 1e6, "p95_ms": percentile(v, 0.95) / 1e6,
                           "share": (m / mean_lat if mean_lat else None) if name != "after" else None, "n": len(v)}
    out["stages"] = table
    if counted and mean_lat:
        bound = sum(table[k]["mean_ms"] for k in BOUND_STAGES)
        out["bound_share"] = bound * 1e6 / mean_lat
        worst = max(BOUND_STAGES, key=lambda k: table[k]["mean_ms"])
        out["resolved"] = out["bound_share"] <= BOUND_MAX_SHARE
        if not out["resolved"]:
            out["not_accounted"] = (f"not accounted for: {bound:.2f} ms in S1 + S4b + S7 (largest: {worst}); "
                                    f"next probe: {PROBES[worst]}")
    return out


def session_verdict(runs):
    """The four checks of the rule over a session (runs with and without the trace)."""
    traced = [r for r in runs if r["trace"] and r.get("counted")]
    plain = [r for r in runs if not r["trace"] and r["latency_median_ms"] is not None]
    v = {"coverage": bool(traced) and all(r["coverage"] >= COVERAGE_MIN for r in traced),
         "closure": bool(traced) and all(r["closure_failures"] == 0 for r in traced),
         "resolved": bool(traced) and all(r.get("resolved") for r in traced)}
    if traced and plain:
        a = percentile([r["latency_median_ms"] for r in traced], 0.5)
        b = percentile([r["latency_median_ms"] for r in plain], 0.5)
        v["trace_median_ms"], v["no_trace_median_ms"] = a, b
        v["limit_ms"] = max(1.0, 0.03 * b)
        v["undisturbed"] = abs(a - b) <= v["limit_ms"]
    else:
        v["undisturbed"] = None  # needs runs with and without the trace
    v["accounted_for"] = all(v[k] is True for k in ("coverage", "closure", "undisturbed", "resolved"))
    counts = {r["clouds"] for r in runs}
    v["same_clouds"] = len(counts) <= 1
    v["void"] = [f"{r['run']}: {x}" for r in runs for x in r["void"]] + ([] if v["same_clouds"] else ["runs have different clouds"])
    v["perturbed"] = v["undisturbed"] is False
    return v


def f(x, fmt="{:.2f}"):
    return "n/a" if x is None else fmt.format(x)


def markdown(runs, v):
    L = ["# Stage breakdown", "",
         "Rule: https://github.com/atinfinity/glim_localization/issues/272#issuecomment-7474070114. Latency = recorder receives the pose "
         "minus recorder receives the cloud. Share = mean of the stage over the counted scans / mean latency over the same scans "
         "(means add up, medians do not). S1 is signed. Scans counted: every scan with a pose from 2 s after the first cloud "
         "that has a complete trace row; none is removed for its value.", ""]
    if v["void"]:
        L += ["**Void, nothing concluded from the run or session:**"] + [f"- {x}" for x in v["void"]] + [""]
    for r in runs:
        label = "with trace" if r["trace"] else "without trace"
        L += [f"## {r['run']} ({label})", "",
              f"Scans with a pose in the window: {r['window_poses']}; median latency {f(r['latency_median_ms'])} ms."]
        if r["trace"] and "stages" in r:
            L += [f"Counted: {r['counted']} (coverage {100 * r['coverage']:.1f} %); mean latency {f(r['counted_mean_latency_ms'])} ms; "
                  f"scans without t5 (all of S4 in S4b): {r['scans_without_t5']}.", "",
                  "| Stage | Mean [ms] | Share | Median [ms] | p95 [ms] |", "| --- | --- | --- | --- | --- |"]
            names = {"S1": "S1 delivery in", "S2": "S2 convert", "S3": "S3 preprocess", "S4": "S4 queue wait",
                     "S4a": "- S4a wait for IMU data", "S4b": "- S4b pickup by the odometry thread", "S5": "S5 odometry",
                     "S6": "S6 publish up to the pose", "S7": "S7 delivery out"}
            for k, name in names.items():
                s = r["stages"].get(k)
                if s:
                    L.append(f"| {name} | {s['mean_ms']:.2f} | {100 * s['share']:.1f} % | {s['median_ms']:.2f} | {s['p95_ms']:.2f} |")
            a = r["stages"].get("after")
            if a:
                L.append(f"| after-pose publishing (beside, not in the latency) | {a['mean_ms']:.2f} | | {a['median_ms']:.2f} | {a['p95_ms']:.2f} |")
            L += ["", f"S1 + S4b + S7 = {100 * r.get('bound_share', 0):.1f} % of the mean latency (limit 25 %)."]
            if r.get("not_accounted"):
                L.append(f"**{r['not_accounted']}**")
        L.append("")
    L += ["## Accounted for", "",
          f"1. coverage (>= 99 % with a complete monotone row): {'yes' if v['coverage'] else 'NO'}",
          f"2. closure (stages sum to the latency within 1 us): {'yes' if v['closure'] else 'NO'}"]
    if v["undisturbed"] is None:
        L.append("3. the trace does not disturb: NOT CHECKED (needs runs with and without the trace)")
    else:
        L.append(f"3. the trace does not disturb (median with {v['trace_median_ms']:.2f} ms, without {v['no_trace_median_ms']:.2f} ms, "
                 f"limit max(1 ms, 3 %) = {v['limit_ms']:.2f} ms): {'yes' if v['undisturbed'] else 'NO'}")
    L.append(f"4. resolved (S1 + S4b + S7 at most 25 %): {'yes' if v['resolved'] else 'NO'}")
    L += ["", f"**Accounted for: {'yes' if v['accounted_for'] else 'no'}**"]
    if v["perturbed"]:
        L.append("The stage table is perturbed: no ranking is made from it.")
    return "\n".join(L) + "\n"


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--trace", nargs="*", default=[], metavar="RUN_DIR", help="runs with stages.csv")
    p.add_argument("--no-trace", nargs="*", default=[], metavar="RUN_DIR", help="runs without the trace")
    p.add_argument("--out", help="prefix of the .md and .json files (default: Markdown to stdout)")
    args = p.parse_args(argv)
    if not args.trace and not args.no_trace:
        p.error("give at least one run directory")
    try:
        runs = [analyse_run(d, True) for d in args.trace] + [analyse_run(d, False) for d in args.no_trace]
    except (OSError, ValueError, KeyError) as error:
        print(f"stage_breakdown: {error}", file=sys.stderr)
        return 1
    verdict = session_verdict(runs)
    text = markdown(runs, verdict)
    if args.out:
        with open(args.out + ".md", "w") as handle:
            handle.write(text)
        with open(args.out + ".json", "w") as handle:
            json.dump({"runs": runs, "session": verdict}, handle, indent=1)
    else:
        sys.stdout.write(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
