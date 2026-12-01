"""The `basin` suite of scenarios.py (#162): initial poses around the true start, replayed over the whole recording with a
one-thread config. Rule, grid and prediction: docs/progress/2026-12-02-sim-y1-basin.md. It answers three questions:
- where the border of the basin lies along x and y (BORDER: per half axis, the run of `basin` cases from the smallest offset);
- whether a wrong pose is silent (SILENT_SHARE of the frames from FROM_S on whose error is above WRONG_M, or that have no
  pose, are TRACKING);
- whether the error of a wrong case is a period of the map (map_export.pcd above the floor, shifted along x or y) and whether
  the shipped yaw search changes the outcome.
Exit codes as scenarios.py: 1 when `exact` is not below EXACT_M from FROM_S on or the two runs of y_1 differ."""
import concurrent.futures
import csv
import json
import os
import platform
import sys

import numpy as np
from scipy.spatial import cKDTree

import scenarios as sc

AXIS_STEPS = (0.25, 0.5, 0.75, 1.0, 1.25, 1.5, 1.75, 2.0)
PLANE_STEPS = (-2.0, -1.5, -1.0, -0.5, 0.0, 0.5, 1.0, 1.5, 2.0)
SEARCH_OFFSETS = (("y", 1.0), ("y", -1.0), ("y", 2.0), ("y", -2.0))
SEARCH_MARGIN_M = 0.25  # the second bound: the offset plus this
FROM_S = 5.0
SETTLE_M = 0.1
EXACT_M = 0.05
WRONG_M = 1.0
SILENT_SHARE = 0.95
MIN_JUDGED = 10
PAIR_S = 0.01
FLOOR_Z = 0.3
SHIFTS = np.round(np.arange(0.0, 4.0 + 1e-9, 0.05), 2)
NEAR_M = 0.1
PERIOD_FROM = 0.5
PERIOD_FACTOR = 2.0
PERIOD_MATCH_M = 0.1
OPTION_CHANGE_M = 0.1
BROKEN = ("timeout", "evaluate_error", "error", "truncated")  # the run itself failed; anything else is a measurement


def make_cases():
    cases = [sc._case("exact", "exact", None, 0.0, end_s=None)]
    for axis in ("x", "y"):
        for sign in (1, -1):
            for t in AXIS_STEPS:
                cases.append(sc._case("axis", f"{axis}_{sc._tag(sign * t)}", f"{axis}{'+' if sign > 0 else '-'}", t,
                                      end_s=None, **{"d" + axis: sign * t}))
    for x in PLANE_STEPS:
        for y in PLANE_STEPS:
            if x and y:
                cases.append(sc._case("plane", f"xy_{sc._tag(x)}_{sc._tag(y)}", None, None, dx=x, dy=y, end_s=None))
    cases.append(sc._case("repeat", "y_1_again", None, None, dy=1.0, end_s=None))
    for axis, t in SEARCH_OFFSETS:
        for bound in (0.0, abs(t) + SEARCH_MARGIN_M):
            cases.append(sc._case("search", f"search_{axis}_{sc._tag(t)}_mt{bound:g}", None, t, end_s=None, yaw_search=True,
                                  max_translation=bound, source=f"{axis}_{sc._tag(t)}", **{"d" + axis: t}))
    return cases


def frame_errors(frames_rows, est_t, est_p, gt_t, gt_p):
    """[(t_s, state, error or None)] per frames.csv row; the error of the estimate at that stamp (paired with the ground truth
    within PAIR_S), None when the frame has no pose."""
    by_stamp = {}
    if len(est_t):
        idx = np.clip(np.searchsorted(gt_t, est_t), 1, len(gt_t) - 1)
        idx = np.where(np.abs(gt_t[idx - 1] - est_t) < np.abs(gt_t[idx] - est_t), idx - 1, idx)
        for k, t in enumerate(est_t):
            if abs(gt_t[idx[k]] - t) < PAIR_S:
                by_stamp[round(t * 1000)] = float(np.linalg.norm(est_p[k] - gt_p[idx[k]]))
    out = []
    for row in frames_rows:
        t = int(row["stamp_ns"]) / 1e9
        out.append((t, row["state"], by_stamp.get(round(t * 1000)) if row["result"] == "estimated" else None))
    return out


def classify(rows):
    """(class, settled_at_s) from frame_errors rows: basin / late / wrong (module docstring of the entry)."""
    t0 = rows[0][0] if rows else 0.0
    posed = [(t - t0, e) for t, _, e in rows if e is not None]
    if not posed or posed[-1][1] >= SETTLE_M:
        return "wrong", None
    settled = sc.settled_at([t for t, _ in posed], [e for _, e in posed], SETTLE_M)
    return ("basin" if settled <= FROM_S else "late"), settled


def silence(rows):
    """(verdict, judged frames, TRACKING share): verdict silent / reported / not_judged."""
    t0 = rows[0][0] if rows else 0.0
    judged = [s for t, s, e in rows if t - t0 >= FROM_S and (e is None or e > WRONG_M)]
    if len(judged) < MIN_JUDGED:
        return "not_judged", len(judged), None
    share = sum(s == "TRACKING" for s in judged) / len(judged)
    return ("silent" if share >= SILENT_SHARE else "reported"), len(judged), share


def borders(records):
    """{half axis: {"last_basin", "first_other"}} over the axis records."""
    out = {}
    for half in ("x+", "x-", "y+", "y-"):
        rows = sorted((r for r in records if r["group"] == "axis" and r["series"] == half), key=lambda r: r["offset"])
        last, first = None, None
        for r in rows:
            if r["class"] == "basin":
                last = r["offset"]
            else:
                first = r["offset"]
                break
        out[half] = {"last_basin": last, "first_other": first}
    return out


def read_pcd_xyz(path):
    with open(path, "rb") as handle:
        header = {}
        while True:
            line = handle.readline().decode().strip()
            key, _, value = line.partition(" ")
            header[key] = value.split()
            if key == "DATA":
                break
        if header["FIELDS"][:3] != ["x", "y", "z"] or header["DATA"] != ["binary"] or len(set(header["SIZE"])) != 1:
            raise ValueError(f"{path}: expected binary x y z of one size")
        dtype = {"4": "<f4", "8": "<f8"}[header["SIZE"][0]]
        n, k = int(header["POINTS"][0]), len(header["FIELDS"])
        return np.frombuffer(handle.read(), dtype=dtype, count=n * k).reshape(n, k)[:, :3].astype(float)


def overlap_curve(points, axis):
    """Overlap(s) for SHIFTS along axis 0 (x) or 1 (y): the share of points above FLOOR_Z with a point within NEAR_M after the shift."""
    p = points[points[:, 2] > FLOOR_Z]
    tree = cKDTree(p)
    values = []
    for s in SHIFTS:
        q = p.copy()
        q[:, axis] += s
        d, _ = tree.query(q, distance_upper_bound=NEAR_M)
        values.append(float(np.mean(np.isfinite(d))))
    return values


def periods(values):
    """The local maxima from PERIOD_FROM on that reach PERIOD_FACTOR times the median over PERIOD_FROM on. A run of equal values
    is one maximum when both neighbours are lower; it is reported at its middle shift (the lower one of two)."""
    tail = [v for s, v in zip(SHIFTS, values) if s >= PERIOD_FROM - 1e-9]
    median = float(np.median(tail))
    found = []
    i = 1
    while i < len(values) - 1:
        j = i
        while j + 1 < len(values) and values[j + 1] == values[i]:
            j += 1
        mid = (i + j) // 2
        if (j < len(values) - 1 and values[i - 1] < values[i] and values[j + 1] < values[i] and SHIFTS[mid] >= PERIOD_FROM - 1e-9
                and values[i] >= PERIOD_FACTOR * median):
            found.append(float(SHIFTS[mid]))
        i = j + 1
    return found, median


def matches_period(final_error, found_by_axis):
    """The period within PERIOD_MATCH_M of the largest horizontal component of the final error, or None."""
    axis = int(abs(final_error[1]) > abs(final_error[0]))
    size = abs(final_error[axis])
    near = [s for s in found_by_axis["xy"[axis]] if abs(s - size) <= PERIOD_MATCH_M]
    return ("xy"[axis], min(near, key=lambda s: abs(s - size))) if near else None


def option_change(search, plain):
    if search["class"] != plain["class"]:
        return True
    a, b = search.get("final_error_xyz"), plain.get("final_error_xyz")
    if a is None or b is None:
        return a is not b
    return float(np.linalg.norm(np.subtract(a, b))) > OPTION_CHANGE_M


def judge(records):
    """The checks of the suite: failures (exit 1)."""
    by = {r["name"]: r for r in records}
    failures = [f"{r['name']}: {r['outcome']}" for r in records if r["outcome"] in BROKEN or r["outcome"].startswith("exit")
                or r.get("class") == "error"]
    exact = by.get("exact")
    if exact is None or exact["class"] != "basin" or exact.get("max_error_from_5s") is None or exact["max_error_from_5s"] >= EXACT_M:
        failures.append(f"exact: expected below {EXACT_M} m from {FROM_S} s on, got {exact and exact.get('max_error_from_5s')}")
    if by.get("y_1_again", {}).get("diffs"):
        failures.append("y_1 is not deterministic: " + "; ".join(by["y_1_again"]["diffs"]))
    return failures


def measure(record, ctx):
    dest = os.path.join(ctx["out"], "runs", record["name"])
    frames_rows = []
    if os.path.isfile(os.path.join(dest, "frames.csv")):  # a rejected search ends before the first frame
        with open(os.path.join(dest, "frames.csv")) as handle:
            frames_rows = list(csv.DictReader(handle))
    traj = os.path.join(dest, "traj_localization.txt")
    est_t, est_p = sc.read_tum(traj) if os.path.isfile(traj) and os.path.getsize(traj) else (np.array([]), np.zeros((0, 3)))
    rows = frame_errors(frames_rows, est_t, est_p, *sc.read_tum(os.path.join(ctx["data"], "traj_gt.txt")))
    record["class"], record["settled_from_s"] = classify(rows)
    record["silence"], record["judged_frames"], record["tracking_share"] = silence(rows)
    t0 = rows[0][0] if rows else 0.0
    late = [e for t, _, e in rows if t - t0 >= FROM_S and e is not None]
    record["max_error_from_5s"] = max(late) if late else None
    ratios = [float(r["inlier_ratio"]) for r, (t, _, e) in zip(frames_rows, rows)
              if t - t0 >= FROM_S and r["result"] == "estimated" and (e is None or e > WRONG_M)]
    record["median_inlier_wrong"] = float(np.median(ratios)) if ratios else None
    ratios = [float(r["inlier_ratio"]) for r, (t, _, _) in zip(frames_rows, rows) if t - t0 >= FROM_S and r["result"] == "estimated"]
    record["median_inlier_from_5s"] = float(np.median(ratios)) if ratios else None


def fmt(v, d=2):
    return "-" if v is None else f"{v:.{d}f}"


def render(report):
    lines = [f"# Scenarios: basin", "", f"Dataset `{report['dataset_sha256'][:8]}`, map `{report['map_sha256'][:8]}`, "
             f"replay `{report['replay_sha256'][:8]}`, code `{report['code_commit']}`, {report['machine']}, one-thread config.", ""]
    lines += [f"FAIL: {f}" for f in report["failures"]] + ([""] if report["failures"] else [])
    lines += ["| Case | Class | Settled [s] | Final error xyz [m] | Silence | Judged | TRACKING share | Inlier (wrong / all from 5 s) | Search | Period |",
              "|---|---|---|---|---|---|---|---|---|---|"]
    for r in report["results"]:
        search = r.get("init_search") or {}
        lines.append(f"| {r['name']} | {r['class']} | {fmt(r['settled_from_s'], 1)} | "
                     f"{', '.join(f'{v:.2f}' for v in r['final_error_xyz']) if r.get('final_error_xyz') else '-'} | {r['silence']} | "
                     f"{r['judged_frames']} | {fmt(r['tracking_share'], 3)} | {fmt(r['median_inlier_wrong'], 3)} / {fmt(r['median_inlier_from_5s'], 3)} | "
                     f"{search.get('result', '-')} {search.get('reason', '') or ''} {'(changes)' if r.get('option_changes') else ''} | "
                     f"{'%s %.2f' % tuple(r['period']) if r.get('period') else '-'} |")
    lines += ["", "| Half axis | Last basin [m] | First other [m] |", "|---|---|---|"]
    lines += [f"| {h} | {b['last_basin']} | {b['first_other']} |" for h, b in report["borders"].items()]
    for axis in "xy":
        p = report["periods"][axis]
        lines.append(f"\nPeriods along {axis}: {p['found'] or 'none'} (median overlap {p['median']:.4f}; "
                     f"overlap at 2.5 m {p['curve'][int(round(2.5 / 0.05))]:.4f})")
    return "\n".join(lines) + "\n"


def run(args):
    rec = args.recording
    try:
        ctx = sc.prepare(args)
        ctx["config"] = os.path.join(ctx["out"], "config")
        thread_keys = sc.one_thread_config(os.path.join(rec, "config"), ctx["config"])
        cases = make_cases()
        for bound in sorted({c["max_translation"] for c in cases if c["yaw_search"]}):
            ctx["config_search"][bound] = sc.make_search_config(ctx["config"], ctx["out"], bound)
        points = read_pcd_xyz(os.path.join(rec, "map_export.pcd"))
    except (RuntimeError, ValueError, OSError, KeyError) as error:
        sys.stderr.write(f"error: {error}\n")
        return 2
    with concurrent.futures.ThreadPoolExecutor(max_workers=args.jobs) as pool:
        records = list(pool.map(lambda case: sc.run_case(case, ctx), cases))
    curves = {"xy"[a]: overlap_curve(points, a) for a in (0, 1)}
    found = {k: periods(v) for k, v in curves.items()}
    by = {r["name"]: r for r in records}
    for r in records:
        try:
            measure(r, ctx)
        except (OSError, ValueError, IndexError) as error:
            r.update({"class": "error", "settled_from_s": None, "silence": "not_judged", "judged_frames": 0, "tracking_share": None,
                      "max_error_from_5s": None, "median_inlier_wrong": None, "median_inlier_from_5s": None, "error": str(error)})
        if r["class"] == "wrong" and r.get("final_error_xyz"):
            r["period"] = matches_period(r["final_error_xyz"], {k: v[0] for k, v in found.items()})
    for r in records:
        if r["group"] == "search" and r["source"] in by:
            r["option_changes"] = option_change(r, by[r["source"]])
    by["y_1_again"]["diffs"] = sc.compare_runs(os.path.join(ctx["out"], "runs", "y_1"), os.path.join(ctx["out"], "runs", "y_1_again"))
    report = {"suite": "basin", "machine": platform.machine(), "dataset_sha256": sc.tree_sha256(ctx["data"]),
              "map_sha256": sc.tree_sha256(ctx["map"]), "config_sha256": sc.tree_sha256(os.path.join(rec, "config")),
              "replay_sha256": sc.file_sha256(ctx["replay"]), "code_commit": os.environ.get("SIM_SCENARIOS_COMMIT") or sc.code_commit(),
              "threads": thread_keys, "borders": borders(records),
              "periods": {k: {"found": found[k][0], "median": found[k][1], "curve": curves[k]} for k in curves},
              "results": records}
    report["failures"] = judge(records)
    with open(os.path.join(ctx["out"], "results.json"), "w") as handle:
        json.dump(report, handle, indent=2)
    text = render(report)
    with open(os.path.join(ctx["out"], "results.md"), "w") as handle:
        handle.write(text)
    print(text)
    for f in report["failures"]:
        sys.stderr.write(f"FAIL: {f}\n")
    return 1 if report["failures"] else 0
