#!/usr/bin/env python3
"""Split the benchmark latency of the R2 node into stages (rule: https://github.com/atinfinity/glim_localization/issues/272#issuecomment-7474070114).

  python3 -I scripts/stage_breakdown.py --trace <run dir>... --no-trace <run dir>... [--out <prefix>]

A run dir is one bench/<method>/run<k> of sim/scripts/bench_run.sh. --trace runs have stages.csv
(SIM_BENCH_STAGE_TRACE=1); --no-trace runs only clouds.csv and poses.csv (they give the baseline latency for check 3).
Standard library only. Writes <prefix>.md and <prefix>.json (default: print Markdown to stdout).

Latency of a scan = recorder receives the pose (t10) minus recorder receives the cloud (t0), as in compare_methods.py.
Stages, all in ns on CLOCK_MONOTONIC: S1 = t1-t0 (signed), S2 = t2-t1, S3 = t3-t2, S4 = t6-t3 with t6 = t8 - processing_time,
S4a = clamp(t5-t3, 0, S4), S4b = S4-S4a, S5 = processing_time, S6 = t9-t8, S7 = t10-t9.
With the finish_time_s column (#325), t6 = t8 - finish_time instead and S5 = finish_time, split into S5a = processing_time
(the estimate) and S5b = finish_time - processing_time (the status evaluation, map quality and covariance, which the
old t6 put into S4b); a row with finish_time < processing_time is not counted. Without the column nothing changes.
With the t7_state_ns and state_time_s columns (#325: the pose goes out on the state of the frame, before its status
evaluation), t6 = t7 - state_time, S5 = state_time, S5a = processing_time, S5b = state_time - processing_time (the
inlier ratio and the state), S6 = t9 - t7; a row needs t1<=t2<=t3<=t6<=t7<=t9 and
processing_time <= state_time <= finish_time, and a row without t7 is not counted. The status evaluation after the pose
(finish_time - state_time) is reported beside the stages, like after-pose publishing t11-t9; neither is part of the
latency. A session whose traced runs mix the three kinds of stages.csv is void.
With the t3a_begin_ns, t3b_downsampled_ns and t3c_filtered_ns columns (#324: the steps of GLIM's preprocessing, from
its PreprocessCallbacks), S3 splits into S3a = t3a-t2 (copy-in of the points), S3b = t3b-t3a (downsampling),
S3c = t3c-t3b (distance filter, sort by time, sample) and S3d = t3-t3c (copy-out into the frame and the kNN search);
a row needs t2<=t3a<=t3b<=t3c<=t3 with every step set, or it is not counted. Without the columns S3 is not split, and
a session whose traced runs mix stages.csv with and without them is void. Join: trace stamp to the recorder's
stamp within 1 ms.
Not checked here (they need other files): compare_methods outcome, load, foreign containers, commits or images, GPU evidence.
"""
import argparse
import bisect
import csv
import hashlib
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
SPLIT_STAGES = ("S5a", "S5b")  # S5 = S5a + S5b, only with finish_time_s; shown, not added twice
PRE_STAGES = ("S3a", "S3b", "S3c", "S3d")  # S3 split by the preprocessing steps (#324); shown, not added twice
PRE_STEPS = ("t3a_begin_ns", "t3b_downsampled_ns", "t3c_filtered_ns")  # the columns of the steps, t2 < . < t3
BESIDE = ("after_eval", "after")  # the status evaluation after the pose (t7_state_ns only), after-pose publishing
TRACE_KINDS = ("plain", "finish_time", "state")  # stages.csv without finish_time_s, with it, with t7_state_ns too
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


def scans_with_pose(clouds, poses, windowed=True):
    """(cloud stamp, t0, t10) of the clouds that have a pose (first pose per cloud, within 1 ms); windowed: from 2 s on."""
    if not clouds:
        return []
    stamps = [s for s, _ in clouds]
    t0 = {}
    for s, r in clouds:
        t0.setdefault(s, r)
    start = stamps[0] + int(WINDOW_S * 1e9) - 1000 if windowed else stamps[0]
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
                ft = r.get("finish_time_s")
                row["ft_ns"] = round(float(ft) * 1e9) if ft not in (None, "") else None
                row["t7"] = optional_int(r.get("t7_state_ns"))
                st = r.get("state_time_s")
                row["st_ns"] = round(float(st) * 1e9) if st not in (None, "") else None
                row.update({k: optional_int(r.get(k)) for k in PRE_STEPS})
                rows[stamp_ns(r["stamp"])] = row
            except (ValueError, KeyError):
                continue
    return rows


def has_preprocess_steps(path):
    """Whether the stages.csv has the columns of the preprocessing steps (#324), from its header: a run with the
    columns and no step set is not one without them (its rows are not counted)."""
    with open(path) as handle:
        columns = csv.DictReader(handle).fieldnames or ()
    return all(k in columns for k in PRE_STEPS)


def trace_kind(trace):
    """Which stages.csv a run wrote (TRACE_KINDS), from its rows."""
    if any(row.get("t7") is not None for row in trace.values()):
        return "state"
    return "finish_time" if any(row.get("ft_ns") is not None for row in trace.values()) else "plain"


def stages_of(t0, t10, row, kind="plain", steps=False):
    """The stage durations in ns of one scan, or None when the row is not complete and monotone (t1<=t2<=t3<=t6<=t8<=t9;
    with the state: t1<=t2<=t3<=t6<=t7<=t9 and processing_time <= state_time <= finish_time; with the preprocessing
    steps: t2<=t3a<=t3b<=t3c<=t3 too)."""
    st = whole_stages_of(t0, t10, row, kind)
    return preprocess_steps_of(st, row) if st is not None and steps else st


def preprocess_steps_of(st, row):
    """st with S3 split into S3a..S3d (#324), or None when a step is unset or out of order."""
    t2, t3 = row["t2_convert_ns"], row["t3_pre_ns"]
    a, b, c = (row.get(k) for k in PRE_STEPS)
    if a is None or b is None or c is None or not t2 <= a <= b <= c <= t3:
        return None
    st.update(S3a=a - t2, S3b=b - a, S3c=c - b, S3d=t3 - c)
    return st


def whole_stages_of(t0, t10, row, kind="plain"):
    """stages_of without the preprocessing steps."""
    if row is None or any(row[k] is None for k in REQUIRED) or row["pt_ns"] is None:
        return None
    if kind == "state":
        return state_stages_of(t0, t10, row)
    t1, t2, t3, t5, t8, t9 = (row[k] for k in MARKS)
    ft = row.get("ft_ns")
    if ft is not None and ft < row["pt_ns"]:
        return None
    t6 = t8 - (row["pt_ns"] if ft is None else ft)
    if not t1 <= t2 <= t3 <= t6 <= t8 <= t9:
        return None
    s4 = t6 - t3
    s4a = 0 if t5 is None else min(max(t5 - t3, 0), s4)  # t5 can be before t3; none: all of S4 is S4b
    st = {"S1": t1 - t0, "S2": t2 - t1, "S3": t3 - t2, "S4": s4, "S4a": s4a, "S4b": s4 - s4a, "S5": t8 - t6, "S6": t9 - t8,
          "S7": t10 - t9}
    if ft is not None:
        st["S5a"], st["S5b"] = row["pt_ns"], ft - row["pt_ns"]
    st["no_t5"] = t5 is None
    st["after"] = row["t11_last_ns"] - t9 if row["t11_last_ns"] is not None else None
    return st


def state_stages_of(t0, t10, row):
    """stages_of for a trace with the state of the frame (#325): S5 ends at t7, where the pose is published from."""
    t1, t2, t3, t5, _, t9 = (row[k] for k in MARKS)
    t7, pt, st_ns, ft = row.get("t7"), row["pt_ns"], row.get("st_ns"), row.get("ft_ns")
    if t7 is None or st_ns is None or ft is None or not pt <= st_ns <= ft:
        return None
    t6 = t7 - st_ns
    if not t1 <= t2 <= t3 <= t6 <= t7 <= t9:
        return None
    s4 = t6 - t3
    s4a = 0 if t5 is None else min(max(t5 - t3, 0), s4)
    st = {"S1": t1 - t0, "S2": t2 - t1, "S3": t3 - t2, "S4": s4, "S4a": s4a, "S4b": s4 - s4a, "S5": st_ns, "S5a": pt,
          "S5b": st_ns - pt, "S6": t9 - t7, "S7": t10 - t9, "after_eval": ft - st_ns, "no_t5": t5 is None}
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
    # compare_methods.py latency_median_ms: all answered scans, no window. Shown beside, not used in any check
    # (mirrored, as compare_methods needs numpy; tests/test_stage_breakdown.py compares the two).
    every = [r - t0 for _, t0, r in scans_with_pose(clouds, poses, windowed=False)]
    out.update(clouds=len(clouds), window_poses=len(scans), clouds_sha=hashlib.sha256(
        repr(sorted({c for c, _ in clouds})).encode()).hexdigest(),
               benchmark_latency_median_ms=percentile(every, 0.5) / 1e6 if every else None,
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
        out.update(counted=0, coverage=0.0, closure_failures=0, counted_latency_median_ms=None)
        return out
    trace = read_trace(path)
    out["trace_kind"] = trace_kind(trace)
    out["finish_time"] = out["trace_kind"] != "plain"
    out["preprocess_steps"] = has_preprocess_steps(path)
    keys = sorted(trace)
    counted, closure_bad = [], 0
    for s, t0, t10 in scans:
        key = nearest(keys, s, STAMP_TOL_NS)
        st = stages_of(t0, t10, trace.get(key), out["trace_kind"], out["preprocess_steps"]) if key is not None else None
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
    out["counted_latency_median_ms"] = percentile([x for x, _ in counted], 0.5) / 1e6 if counted else None
    out["counted_mean_latency_ms"] = mean_lat / 1e6 if counted else None
    table = {}
    out["scans_without_t5"] = sum(1 for _, st in counted if st["no_t5"])
    for name in STAGES + PRE_STAGES + SPLIT_STAGES + BESIDE:
        v = [st[name] for _, st in counted if st.get(name) is not None]
        if v:
            m = mean(v)
            table[name] = {"mean_ms": m / 1e6, "median_ms": percentile(v, 0.5) / 1e6, "p95_ms": percentile(v, 0.95) / 1e6,
                           "share": (m / mean_lat if mean_lat else None) if name not in BESIDE else None, "n": len(v)}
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


def cell(runs):
    """Per stage over the runs with the trace: median of the per-run means and of the per-run shares, with min..max."""
    out = {}
    for name in STAGES + PRE_STAGES + SPLIT_STAGES + BESIDE:
        rows = [r["stages"][name] for r in runs if r["trace"] and r.get("stages", {}).get(name)]
        if not rows:
            continue
        out[name] = {"runs": len(rows)}
        for key in ("mean_ms", "share"):
            v = [x[key] for x in rows if x[key] is not None]
            if v:
                out[name][key] = {"median": percentile(v, 0.5), "min": min(v), "max": max(v)}
    return out


def session_verdict(runs):
    """The four checks of the rule over a session. Every --trace run takes part; one that cannot be evaluated fails."""
    traced = [r for r in runs if r["trace"]]
    plain = [r for r in runs if not r["trace"] and r["latency_median_ms"] is not None]
    v = {"coverage": bool(traced) and all(r.get("counted") and r["coverage"] >= COVERAGE_MIN for r in traced),
         "closure": bool(traced) and all(r.get("counted") and r["closure_failures"] == 0 for r in traced),
         "resolved": bool(traced) and all(r.get("resolved") is True for r in traced)}
    if traced and plain and all(r.get("counted_latency_median_ms") is not None for r in traced):
        a = percentile([r["counted_latency_median_ms"] for r in traced], 0.5)  # the counted scans
        b = percentile([r["latency_median_ms"] for r in plain], 0.5)  # the scans of the window
        v["trace_median_ms"], v["no_trace_median_ms"] = a, b
        v["limit_ms"] = max(1.0, 0.03 * b)
        v["undisturbed"] = abs(a - b) <= v["limit_ms"]
    else:
        v["undisturbed"] = None  # needs runs with and without the trace
    v["same_clouds"] = len({r["clouds_sha"] for r in runs}) <= 1
    # With finish_time_s, S4b no longer holds the status evaluation, and with t7_state_ns S5 and S6 end elsewhere: a cell
    # over two kinds of trace means nothing
    same_kind = len({r["trace_kind"] for r in traced if "trace_kind" in r}) <= 1
    # With the preprocessing steps a row needs them too, so the counted scans differ: S3 of the two kinds is not one cell
    same_steps = len({r["preprocess_steps"] for r in traced if "preprocess_steps" in r}) <= 1
    v["same_trace_columns"] = same_kind and same_steps
    v["void"] = ([f"{r['run']}: {x}" for r in runs for x in r["void"]] + ([] if v["same_clouds"] else ["runs have different clouds"])
                 + ([] if same_kind else
                    ["traced runs mix kinds of stages.csv (without finish_time_s, with it, with t7_state_ns)"])
                 + ([] if same_steps else
                    ["traced runs mix stages.csv with and without the preprocessing steps (t3a_begin_ns)"]))
    v["accounted_for"] = not v["void"] and all(v[k] is True for k in ("coverage", "closure", "undisturbed", "resolved"))
    v["perturbed"] = v["undisturbed"] is False
    v["cell"] = cell(runs)
    return v


def f(x, fmt="{:.2f}"):
    return "n/a" if x is None else fmt.format(x)


def markdown(runs, v):
    L = ["# Stage breakdown", "",
         "Rule: https://github.com/atinfinity/glim_localization/issues/272#issuecomment-7474070114. Latency = recorder receives the pose "
         "minus recorder receives the cloud. Share = mean of the stage over the counted scans / mean latency over the same scans "
         "(means add up, medians do not). S1 is signed. Scans counted: every scan with a pose from 2 s after the first cloud "
         "that has a complete trace row; none is removed for its value (the window governs: "
         "https://github.com/atinfinity/glim_localization/issues/272#issuecomment-7475560426).", ""]
    if v["void"]:
        L += ["**Void, nothing concluded from the run or session:**"] + [f"- {x}" for x in v["void"]] + [""]
    for r in runs:
        label = "with trace" if r["trace"] else "without trace"
        L += [f"## {r['run']} ({label})", "",
              f"Scans with a pose in the window: {r['window_poses']}; median latency {f(r['latency_median_ms'])} ms; "
              f"benchmark latency_median_ms (all answered scans; not used in any check) {f(r['benchmark_latency_median_ms'])} ms."]
        if r["trace"] and "stages" in r:
            L += [f"Counted: {r['counted']} (coverage {100 * r['coverage']:.1f} %); mean latency {f(r['counted_mean_latency_ms'])} ms; "
                  f"scans without t5 (all of S4 in S4b): {r['scans_without_t5']}.", "",
                  "| Stage | Mean [ms] | Share | Median [ms] | p95 [ms] |", "| --- | --- | --- | --- | --- |"]
            state = r.get("trace_kind") == "state"
            names = {"S1": "S1 delivery in", "S2": "S2 convert", "S3": "S3 preprocess",
                     "S3a": "- S3a copy-in", "S3b": "- S3b downsampling", "S3c": "- S3c filter, sort, sample",
                     "S3d": "- S3d copy-out and kNN", "S4": "S4 queue wait",
                     "S4a": "- S4a wait for IMU data", "S4b": "- S4b pickup by the odometry thread",
                     "S5": "S5 odometry up to the state" if state else "S5 odometry",
                     "S5a": "- S5a estimate (processing_time)",
                     "S5b": "- S5b state (inlier ratio)" if state else "- S5b status evaluation",
                     "S6": "S6 publish up to the pose", "S7": "S7 delivery out"}
            for k, name in names.items():
                s = r["stages"].get(k)
                if s:
                    L.append(f"| {name} | {s['mean_ms']:.2f} | {100 * s['share']:.1f} % | {s['median_ms']:.2f} | {s['p95_ms']:.2f} |")
            e = r["stages"].get("after_eval")
            if e:
                L.append(f"| status evaluation after the pose (beside, not in the latency) | {e['mean_ms']:.2f} | | {e['median_ms']:.2f} | {e['p95_ms']:.2f} |")
            a = r["stages"].get("after")
            if a:
                L.append(f"| after-pose publishing (beside, not in the latency) | {a['mean_ms']:.2f} | | {a['median_ms']:.2f} | {a['p95_ms']:.2f} |")
            L += ["", f"S1 + S4b + S7 = {f(100 * r['bound_share'], '{:.1f} %') if r.get('bound_share') is not None else 'n/a'} of the mean latency (limit 25 %)."]
            if r.get("not_accounted"):
                L.append(f"**{r['not_accounted']}**")
        L.append("")
    if v["cell"]:
        L += ["## Cell (runs with the trace): median of the runs, range min..max", "",
              "| Stage | Mean [ms] | Share |", "| --- | --- | --- |"]
        for k, c in v["cell"].items():
            sh = f"{100 * c['share']['median']:.1f} % ({100 * c['share']['min']:.1f}..{100 * c['share']['max']:.1f})" if "share" in c else ""
            m = c["mean_ms"]
            L.append(f"| {k} | {m['median']:.2f} ({m['min']:.2f}..{m['max']:.2f}) | {sh} |")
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
    methods = {os.path.basename(os.path.dirname(os.path.abspath(d))) for d in args.trace + args.no_trace
               if os.path.basename(os.path.abspath(d)).startswith("run")}
    if len(methods) > 1:  # bench/<method>/run<k>: one cell per call
        print(f"stage_breakdown: the run dirs mix methods ({', '.join(sorted(methods))}): one cell per call", file=sys.stderr)
        return 2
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
