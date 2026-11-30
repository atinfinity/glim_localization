#!/usr/bin/env python3
"""Join the inlier ratio of each replayed frame with its own pose error and score thresholds for degraded_inlier_ratio.

  calibrate_degraded.py --source offsets=<suite dir> --source mapchange=<suite dir> [--source drops=<suite dir>]
                        --gt <dataset>/traj_gt.txt --out <dir> [--allow-mixed-code]

Reads stored suite runs only. A suite dir has results.json (suite, dataset_sha256, results[].name; optional code_commit,
core_tree, threads, changed_share / pierced_share per result) and runs/<name>/frames.csv + traj_localization.txt. The
source name must equal `suite` (offsets, mapchange, drops, boundary_full), each suite dir may be given once, and the
digest of the directory of --gt (names and contents, as the suites compute it) must equal every dataset_sha256.
Frames are rows with result == estimated and state != INITIALIZING (counted apart: start search, rows after a reset).
Join: exact stamp_ns against the ground truth; a frames.csv row without a ground-truth stamp is an error, a frame
without a pose line is counted, never interpolated. Classes: good = below 0.1 m and 1 deg, bad = above 0.5 m or 5 deg.
Rules per threshold: single frame (good frames below it = false DEGRADED, bad frames at or above it = missed) and
"5 frames in a row below it", scored per bad episode (a maximal run of bad frames, broken by any other row): good
frames flagged, episodes of at least 5 frames never flagged (missed), the delay from the episode start to the flag;
shorter episodes are counted apart. "Separating" = no false DEGRADED and nothing missed. Per mapchange variant: its
changed_share and pierced_share against the ratios of its good frames; shown also when the interval is withheld.
"insufficient" (exit 1, no table, no interval) unless each class has MIN_PER_CLASS frames and bad frames come from
MIN_BAD_SOURCES of offsets / mapchange (drops reuse the baseline's scans). The baseline (base_a of mapchange, drops,
else `exact` of offsets) is counted once, from the first source in BASELINE_ORDER; base_b, control_* and
negative_control are never counted. Different core_tree values are refused without --allow-mixed-code.
Every refused or failed run leaves calibration.json with status error and no calibration.md.
"""
import argparse
import csv
import hashlib
import json
import math
import os
import statistics
import sys
from decimal import Decimal

GOOD_T_M, GOOD_R_DEG, BAD_T_M, BAD_R_DEG = 0.1, 1.0, 0.5, 5.0
MIN_PER_CLASS, MIN_BAD_SOURCES, STREAK = 100, 2, 5
THRESHOLDS = [round(0.1 + 0.05 * i, 2) for i in range(17)]  # 0.1 .. 0.9
SEPARATING_MAX_SHARE = 0.0  # a threshold separates with no false DEGRADED and no missed bad frame or episode
SUITE_NAMES = ("offsets", "mapchange", "drops", "boundary_full")
TWO_SOURCES = ("offsets", "mapchange")  # the sources whose bad frames count
BASELINE_ORDER = ("mapchange", "drops", "offsets")
SKIP_NAMES, SKIP_PREFIX = ("base_b", "negative_control"), "control_"
NOT_RECORDED = "not recorded"
EXPECTED_ERRORS = (OSError, ValueError, KeyError, TypeError, AttributeError, ArithmeticError, csv.Error)


class CalibrationError(Exception):
    pass


def tree_sha256(path):
    """One digest over the relative names and contents of every file under path (as the suites compute it)."""
    digest = hashlib.sha256()
    for root, dirs, files in os.walk(path):
        dirs.sort()
        for name in sorted(files):
            full = os.path.join(root, name)
            digest.update(os.path.relpath(full, path).encode() + b"\0")
            with open(full, "rb") as handle:
                for block in iter(lambda: handle.read(1 << 20), b""):
                    digest.update(block)
    return digest.hexdigest()


def read_tum(path):
    """stamp_ns -> (tx ty tz qx qy qz qw); the stamp is parsed as a decimal, so the join is exact."""
    poses = {}
    for line in open(path):
        v = line.split()
        if not v or v[0].startswith("#"):
            continue
        ns = int(Decimal(v[0]) * 1000000000)
        if len(v) != 8 or ns in poses:
            raise CalibrationError(f"{path}: bad or duplicate line {line.strip()[:60]}")
        poses[ns] = tuple(float(x) for x in v[1:])
        if not all(math.isfinite(x) for x in poses[ns]):
            raise CalibrationError(f"{path}: non-finite value in line {line.strip()[:60]}")
    return poses


def pose_error(est, gt):
    """(translation m, rotation deg); the rotation is 2 acos(|<q1, q2>|) of the normalised quaternions."""
    dot = abs(sum(a * b for a, b in zip(est[3:], gt[3:]))) / (math.hypot(*est[3:]) * math.hypot(*gt[3:]))
    return math.dist(est[:3], gt[:3]), math.degrees(2.0 * math.acos(min(1.0, dot)))


def classify(err_t, err_r):
    if err_t < GOOD_T_M and err_r < GOOD_R_DEG:
        return "good"
    if err_t > BAD_T_M or err_r > BAD_R_DEG:
        return "bad"
    return None


def load_suite(name, path):
    try:
        with open(os.path.join(path, "results.json")) as f:
            meta = json.load(f)
    except (OSError, ValueError) as e:
        raise CalibrationError(f"source {name}: cannot read results.json: {e}")
    if not isinstance(meta, dict) or not meta.get("dataset_sha256") or not isinstance(meta.get("results"), list):
        raise CalibrationError(f"source {name}: results.json needs dataset_sha256 and results")
    if meta.get("suite") != name or name not in SUITE_NAMES:
        raise CalibrationError(f"source {name!r} is a suite {meta.get('suite')!r}; the name must equal `suite` "
                               f"and be one of {', '.join(SUITE_NAMES)}")
    return meta


def provenance(metas, allow_mixed):
    info = {n: {k: m.get(k, NOT_RECORDED) for k in ("code_commit", "core_tree", "code_dirty")} for n, m in metas.items()}
    for n, m in metas.items():  # threads: one-thread config when the suite rewrote num_threads
        keys = [r.get("key") for r in (m.get("threads") or {}).get("rewritten", [])]
        info[n]["threads"] = "one-thread config" if "num_threads" in keys else NOT_RECORDED
    trees = {v["core_tree"] for v in info.values()} - {NOT_RECORDED}
    if len(trees) > 1 and not allow_mixed:
        raise CalibrationError("sources have different core_tree values (" + ", ".join(
            f"{n}={str(v['core_tree'])[:12]}" for n, v in info.items()) + "); pass --allow-mixed-code to pool them")
    return info, len(trees) > 1


def run_names(src, path, meta):
    names = [e["name"] for e in meta["results"]]
    if len(set(names)) != len(names):
        raise CalibrationError(f"source {src}: repeated run name in results[]")
    return names + [n for n in ("base_a", "base_b") if n not in names
                    and os.path.isfile(os.path.join(path, "runs", n, "frames.csv"))]


def baseline_candidates(sources):
    """{source: run name}: base_a of the suite (also when only under `baselines`), else `exact`."""
    out = {}
    for src, path, meta in sources:
        names = run_names(src, path, meta)
        pick = [n for n in ("base_a", "exact") if n in names]
        if pick:
            out[src] = pick[0]
    return out


def load_runs(sources, gt):
    """Runs {source, name, rows (stamp_ns, ratio or None, class)}, the runs left out, the join counts, the baseline."""
    runs, listed, counts = [], [], {}
    cands = baseline_candidates(sources)
    counted = next((s for s in BASELINE_ORDER if s in cands), None)
    baseline = {"counted_from": counted, "candidates": [{"source": s, "run": n} for s, n in cands.items()]}
    for src, path, meta in sources:
        for name in run_names(src, path, meta):
            label, why = src, None
            if name in SKIP_NAMES or name.startswith(SKIP_PREFIX):
                why = "skipped by name"
            elif cands.get(src) == name:
                label = "baseline"
                if src != counted:
                    why = f"baseline not counted (counted from {counted}, fixed order {', '.join(BASELINE_ORDER)})"
            run_dir = os.path.join(path, "runs", name)
            if not why and not os.path.isfile(os.path.join(run_dir, "frames.csv")):
                why = "no frames.csv"
            if why:
                listed.append({"source": src, "run": name, "why": why})
                continue
            tpath = os.path.join(run_dir, "traj_localization.txt")
            est = read_tum(tpath) if os.path.isfile(tpath) else None
            c = counts.setdefault(label, {"no_pose": 0, "pose_without_frame": 0})
            rows, init, seen, stamps = [], 0, set(), set()
            with open(os.path.join(run_dir, "frames.csv"), newline="") as f:
                for r in csv.DictReader(f):
                    ns, estimated = int(r["stamp_ns"]), r["result"] == "estimated"
                    if ns in stamps:
                        raise CalibrationError(f"{src}/{name}: duplicate stamp_ns {ns} in frames.csv")
                    stamps.add(ns)
                    init += estimated and r["state"] == "INITIALIZING"
                    if estimated:
                        seen.add(ns)
                        if ns not in gt:
                            raise CalibrationError(f"{src}/{name}: frames.csv stamp {ns} has no ground-truth stamp")
                    usable = estimated and r["state"] != "INITIALIZING"
                    if usable and est is None:
                        raise CalibrationError(f"{src}/{name}: usable rows but no traj_localization.txt")
                    if usable and not math.isfinite(float(r["inlier_ratio"])):
                        raise CalibrationError(f"{src}/{name}: non-finite inlier_ratio at stamp_ns {ns}")
                    cls = classify(*pose_error(est[ns], gt[ns])) if usable and ns in est else None
                    c["no_pose"] += usable and ns not in est
                    rows.append((ns, float(r["inlier_ratio"]) if usable else None, cls))
            c["pose_without_frame"] += len(set(est or ()) - seen)
            if all(r[1] is None for r in rows):
                listed.append({"source": src, "run": name, "why": "no tracking rows (listed, not an error)"})
            else:
                runs.append({"source": label, "name": name, "rows": rows, "from": src, "initializing": init})
    return runs, listed, counts, baseline


def flagged(rows, th):
    """Per row: True when STREAK usable frames in a row (this one last) are below th."""
    out, streak = [], 0
    for _, ratio, _ in rows:
        streak = streak + 1 if ratio is not None and ratio < th else 0
        out.append(streak >= STREAK)
    return out


def episodes(rows):
    """(first, last) row index of each maximal run of bad frames; any other row (also a skipped one) ends it."""
    out, start = [], None
    for i, (_, ratio, cls) in enumerate(rows + [(0, None, None)]):
        if ratio is not None and cls == "bad":
            start = i if start is None else start
        elif start is not None:
            out.append((start, i - 1))
            start = None
    return out


def count_classes(runs):
    per = {}
    for r in runs:
        c = per.setdefault(r["source"], dict.fromkeys(("runs", "initializing", "usable", "good", "bad", "left_out"), 0))
        c["runs"] += 1
        c["initializing"] += r["initializing"]
        for _, ratio, cls in r["rows"]:
            if ratio is not None:
                c["usable"] += 1
                c[cls or "left_out"] += 1
    return per


def decide(per):
    """Reasons why the data cannot give an interval (empty: enough)."""
    why = [f"{k} frames {n} < {MIN_PER_CLASS}" for k in ("good", "bad")
           if (n := sum(c[k] for c in per.values())) < MIN_PER_CLASS]
    srcs = sorted(s for s, c in per.items() if c["bad"] and s in TWO_SOURCES)
    if len(srcs) < MIN_BAD_SOURCES:
        why.append(f"bad frames from {len(srcs)} source(s) {srcs}, need {MIN_BAD_SOURCES} of {', '.join(TWO_SOURCES)}")
    return why


def threshold_table(runs):
    cls = [c for r in runs for _, ra, c in r["rows"] if ra is not None]
    good, bad = cls.count("good"), cls.count("bad")
    table = []
    for th in THRESHOLDS:
        fg = mb = fg5 = missed_ep = n_ep = short = short_frames = 0
        delays = []
        for r in runs:
            rows, fl = r["rows"], flagged(r["rows"], th)
            for i, (_, ratio, c) in enumerate(rows):
                if c == "good":
                    fg += ratio < th
                    fg5 += fl[i]
                elif c == "bad":
                    mb += ratio >= th
            for s, e in episodes(rows):
                if e - s + 1 < STREAK:
                    short += 1
                    short_frames += e - s + 1
                    continue
                n_ep += 1
                hit = next((j for j in range(s, e + 1) if fl[j]), None)
                if hit is None:
                    missed_ep += 1
                else:
                    delays.append((rows[hit][0] - rows[s][0]) / 1e9)
        table.append({
            "threshold": th, "false_degraded": fg / good, "missed": mb / bad, "false_degraded_5": fg5 / good,
            "episodes": n_ep, "episodes_missed": missed_ep, "episodes_short": short, "short_bad_frames": short_frames,
            "delay_median_s": statistics.median(delays) if delays else None, "delay_max_s": max(delays, default=None),
            "false_degraded_n": fg, "missed_n": mb, "false_degraded_5_n": fg5})
    return table


def separating(table, rule):
    def ok(t):
        if rule == "single":
            return max(t["false_degraded"], t["missed"]) <= SEPARATING_MAX_SHARE
        return t["false_degraded_5"] <= SEPARATING_MAX_SHARE and t["episodes"] > 0 and t["episodes_missed"] == 0
    ok_rows = [t for t in table if ok(t)]
    ths = [t["threshold"] for t in ok_rows]
    out = {"thresholds": ths, "interval": [min(ths), max(ths)] if ths else None}
    if rule == "5":  # what the line covers: the short episodes and the late flags are not hidden
        delays = [t["delay_max_s"] for t in ok_rows if t["delay_max_s"] is not None]
        out.update(scored_episodes=table[0]["episodes"], short_episodes=table[0]["episodes_short"],
                   short_bad_frames=table[0]["short_bad_frames"], largest_delay_s=max(delays, default=None))
    return out


def variant_rows(runs, meta):
    """One row per mapchange variant: its change size against the ratios of its good frames."""
    by_name = {e["name"]: e for e in meta["results"]}
    out = []
    for r in runs:
        if r["source"] != "mapchange":
            continue
        e = by_name.get(r["name"], {})
        ch, pi = e.get("changed_share"), e.get("pierced_share")
        vals = sorted(ra for _, ra, c in r["rows"] if c == "good")
        out.append({
            "name": r["name"], "changed_share": ch, "pierced_share": pi,
            "share_sum": ch + pi if ch is not None and pi is not None else None,
            "good": len(vals), "bad": sum(c == "bad" for _, _, c in r["rows"]),
            "ratio_min": vals[0] if vals else None, "ratio_p5": vals[int(0.05 * (len(vals) - 1))] if vals else None,
            "ratio_median": statistics.median(vals) if vals else None})
    return out


def analyze(sources, gt, allow_mixed=False):
    info, mixed = provenance({n: m for n, _, m in sources}, allow_mixed)
    runs, listed, join, baseline = load_runs(sources, gt)
    per = count_classes(runs)
    for c in baseline["candidates"]:
        c["provenance"] = info[c["source"]]
    if baseline["counted_from"]:
        info["baseline"] = dict(info[baseline["counted_from"]], from_source=baseline["counted_from"])
    meta = {n: m for n, _, m in sources}.get("mapchange", {"results": []})
    res = {"status": "ok", "provenance": info, "mixed_core_tree": mixed, "per_source": per, "join": join,
           "baseline": baseline, "listed": listed, "variants": variant_rows(runs, meta),
           "totals": {k: sum(c[k] for c in per.values()) for k in ("usable", "good", "bad", "left_out")}}
    if why := decide(per):
        return dict(res, status="insufficient", reasons=why)
    res["table"] = table = threshold_table(runs)
    res["separating_single"] = separating(table, "single")
    res["separating_5"] = separating(table, "5")
    return res


def render(res):
    f = lambda v, d=3: "-" if v is None else f"{v:.{d}f}"  # noqa: E731
    lines = ["| source | threads | code_commit | core_tree | runs | initializing (apart) | usable | good | bad | left out |",
             "|---|---|---|---|---|---|---|---|---|---|"]
    for s, c in res["per_source"].items():
        p = res["provenance"].get(s, {})
        lines.append(f"| {s} | {p.get('threads')} | {str(p.get('code_commit'))[:12]} | {str(p.get('core_tree'))[:12]} | "
                     + " | ".join(str(c[k]) for k in ("runs", "initializing", "usable", "good", "bad", "left_out")) + " |")
    b = res["baseline"]
    lines.append(f"Baseline counted once, from {b['counted_from']} (fixed order mapchange, drops, offsets); candidates: " + (
        ", ".join(f"{c['source']}/{c['run']} (commit {str(c['provenance']['code_commit'])[:12]}, core_tree "
                  f"{str(c['provenance']['core_tree'])[:12]}, {c['provenance']['threads']})" for c in b["candidates"])
        or "none"))
    lines.append("Join: " + "; ".join(f"{s}: {c['no_pose']} frame(s) without a pose line, {c['pose_without_frame']} pose "
                                      f"line(s) without a frame" for s, c in res["join"].items()))
    if res["mixed_core_tree"]:
        lines.append("WARNING: mixed core_tree (--allow-mixed-code): " + ", ".join(
            f"{n}={v['core_tree']}" for n, v in res["provenance"].items()))
    lines += [f"- listed: {i['source']}/{i['run']}: {i['why']}" for i in res["listed"]]
    if res["variants"]:
        lines += ["", "| mapchange variant | changed_share | pierced_share | sum | good | bad | min ratio | p5 | median |",
                  "|---|---|---|---|---|---|---|---|---|"]
        lines += [f"| {v['name']} | {f(v['changed_share'], 4)} | {f(v['pierced_share'], 4)} | {f(v['share_sum'], 4)} | "
                  f"{v['good']} | {v['bad']} | {f(v['ratio_min'])} | {f(v['ratio_p5'])} | {f(v['ratio_median'])} |"
                  for v in res["variants"]]
    if res["status"] != "ok":
        return "\n".join(lines + [f"Result: {res['status']}: " + "; ".join(res["reasons"]) + ". No interval is given."])
    lines += ["", "| threshold | false DEGRADED (n) | missed (n) | false DEGRADED 5 in a row (n) | episodes missed / total | "
              "short episodes | delay median s | delay max s |", "|---|---|---|---|---|---|---|---|"]
    lines += [f"| {r['threshold']:.2f} | {f(r['false_degraded'])} ({r['false_degraded_n']}) | {f(r['missed'])} "
              f"({r['missed_n']}) | {f(r['false_degraded_5'])} ({r['false_degraded_5_n']}) | "
              f"{r['episodes_missed']} / {r['episodes']} | {r['episodes_short']} | {f(r['delay_median_s'], 2)} | "
              f"{f(r['delay_max_s'], 2)} |" for r in res["table"]]
    for key, label in (("separating_single", "single frame"), ("separating_5", "5 in a row")):
        iv = res[key]["interval"]
        sep = res[key]
        lines.append(f"Separating thresholds ({label}): " + (
            f"{iv[0]:.2f} to {iv[1]:.2f}" if iv else "none, no threshold separates the classes") + (
            f"; scored episodes {sep['scored_episodes']}, short episodes {sep['short_episodes']} "
            f"({sep['short_bad_frames']} bad frames not scored), largest flag delay inside the interval "
            f"{f(sep['largest_delay_s'], 2)} s" if key == "separating_5" else ""))
    return "\n".join(lines)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--source", action="append", default=[], metavar="NAME=DIR")
    ap.add_argument("--gt", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--allow-mixed-code", action="store_true")
    args = ap.parse_args(argv)
    os.makedirs(args.out, exist_ok=True)
    for name in ("calibration.json", "calibration.md"):  # no stale output after a refused or failed run
        if os.path.exists(os.path.join(args.out, name)):
            os.remove(os.path.join(args.out, name))
    text = None
    try:
        sources, real = [], set()
        for s in args.source:
            name, _, path = s.partition("=")
            if not path or name in [x[0] for x in sources] or os.path.realpath(path) in real:
                raise CalibrationError(f"bad or repeated --source {s!r}")
            real.add(os.path.realpath(path))
            sources.append((name, path, load_suite(name, path)))
        if not sources:
            raise CalibrationError("no --source given")
        digest = tree_sha256(os.path.dirname(os.path.abspath(args.gt)))
        for name, _, meta in sources:
            if meta["dataset_sha256"] != digest:
                raise CalibrationError(f"source {name}: dataset_sha256 {str(meta['dataset_sha256'])[:12]} is not the "
                                       f"digest {digest[:12]} of the directory of --gt")
        res = analyze(sources, read_tum(args.gt), args.allow_mixed_code)
        text = render(res)
    except (CalibrationError, *EXPECTED_ERRORS) as e:
        res = {"status": "error", "error": f"{type(e).__name__}: {e}" if not isinstance(e, CalibrationError) else str(e)}
        print(f"error: {res['error']}", file=sys.stderr)
    with open(os.path.join(args.out, "calibration.json"), "w") as f:
        json.dump(res, f, indent=1)
    if text is not None:
        with open(os.path.join(args.out, "calibration.md"), "w") as f:
            f.write(text + "\n")
        print(text)
    return 0 if res["status"] == "ok" else 1


if __name__ == "__main__":
    sys.exit(main())
