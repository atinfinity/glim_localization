#!/usr/bin/env python3
"""Verdict of the local map rule (issue 229, docs/progress/2026-12-07-local-map-plan.md) on the output of local_map_measure.sh.

  local_map_verdict.py <root>

Exit 0: all four lines pass. 1: a line fails. 3: a run is missing or invalid (the verdict is not given, never a pass). Standard
library only. Every comparison is the stricter reading fixed on the issue; no number is rounded before it is compared.
Layout of <root>: pilot.json; route/<arm>_<i>/{run.json,builds.csv,messages.csv} for arm false, today, opt1, opt2;
node_static/<arm>_<i>/result.json for false, today, opt1; yard/<arm>_<i>/{status.csv,run.json} for A, B, C (B: view/messages.csv); i = 1..3.
Any other directory of these (<arm>_<i>.invalid-<k>) is listed, not read.
  1. Held points (newest ~/map message + newest ~/local_map message), the largest of the three option 1 runs times 4 at most the
     smallest of the three today runs (at most 25 %, integers).
  2. VmHWM [kB], median of 3, option 1 not above today: on the harness and on the node (no tolerance).
  3. processing_time of the yard from 2 s after the first status: per run median and p95 (nearest rank); per arm the median of
     the 3 runs. B minus A at most max(5 % of A, the range of the 3 runs of A), for both.
  4. Build time (query start to publish start) of the pooled option 1 builds, p95 at most 200 ms; every ~/local_map message at most
     5 000 000 serialized bytes.
Invalid: a missing run or file, an arm or map that is not the expected one (the 5 GB switch of pilot.json: either VmHWM above
5 000 000 000 bytes means the fallback map), a yard run with a backlog drop, LOST, a harness failure, no scan played, a frame
without a status (statuses of frames, resets left out, differ from scans_played) or a drain timeout.
"""
import csv
import json
import math
import os
import re
import statistics
import sys
from fractions import Fraction

ARMS = {"route": ("false", "today", "opt1", "opt2"), "node_static": ("false", "today", "opt1"), "yard": ("A", "B", "C")}
REPS = (1, 2, 3)
LIMIT_BYTES = 5_000_000_000  # the 5 GB switch, in bytes
BUILD_LIMIT_NS = 200_000_000
MESSAGE_LIMIT = 5_000_000
SKIP_S = 2.0


class Invalid(Exception):
    pass


def load_json(path):
    try:
        with open(path) as f:
            return json.load(f)
    except (OSError, ValueError) as e:
        raise Invalid(f"{path}: {e}")


def load_csv(path, columns):
    try:
        with open(path, newline="") as f:
            rows = list(csv.DictReader(f))
    except OSError as e:
        raise Invalid(f"{path}: {e}")
    if not rows or not set(columns) <= set(rows[0]):
        raise Invalid(f"{path}: no rows or the columns {columns} are missing")
    try:
        return [{c: r[c] for c in columns} for r in rows]
    except KeyError:
        raise Invalid(f"{path}: a short row")


def number(value, what, integer=False):
    try:
        v = int(value) if integer else float(value)
    except (TypeError, ValueError):
        raise Invalid(f"{what} is not a number: {value!r}")
    if isinstance(value, bool) or math.isnan(v) or math.isinf(v):
        raise Invalid(f"{what} is not a finite number: {value!r}")
    return v


def expected_map(root):
    pilot = load_json(os.path.join(root, "pilot.json"))
    kb = [number(pilot.get(k), "pilot " + k, True) for k in ("node_vm_hwm_kb", "harness_vm_hwm_kb")]
    label = "fallback" if max(kb) * 1024 > LIMIT_BYTES else "M"
    if pilot.get("map_used") != label:
        raise Invalid(f"pilot.json: map_used is {pilot.get('map_used')!r}, its numbers say {label}")
    return label


def run_dir(root, kind, arm, rep):
    path = os.path.join(root, kind, f"{arm}_{rep}")
    if not os.path.isdir(path):
        raise Invalid(f"{path} is missing")
    return path


def check_run(info, arm, label, path):
    # The harness writes the map directory (<root>/maps/<label>), the node run the label
    if info.get("arm") != arm or os.path.basename(os.path.normpath(str(info.get("map", "")))) != label:
        raise Invalid(f"{path}: arm/map are {info.get('arm')!r}/{info.get('map')!r}, expected {arm}/{label}")
    return number(info.get("vm_hwm_kb"), path + " vm_hwm_kb", True)


def exact(value):
    """A decimal as written in the file, so that 5 % is compared without rounding."""
    number(value, "processing_time")
    return Fraction(value)


def percentile95(values):
    ordered = sorted(values)
    return ordered[math.ceil(0.95 * len(ordered)) - 1]  # nearest rank, the higher value


def held_max(path):
    """Largest number of points held at once: the newest ~/map message plus the newest ~/local_map message."""
    rows = load_csv(path, ("recv_ns", "topic", "points", "serialized_bytes"))
    newest, best, sizes = {"map": 0, "local_map": 0}, 0, []
    for r in sorted(rows, key=lambda r: number(r["recv_ns"], "recv_ns", True)):
        kind = "local_map" if r["topic"].endswith("/local_map") else "map" if r["topic"].endswith("/map") else None
        if kind is None:
            raise Invalid(f"{path}: unknown topic {r['topic']!r}")
        newest[kind] = number(r["points"], "points", True)
        best = max(best, newest["map"] + newest["local_map"])
        if kind == "local_map":
            sizes.append(number(r["serialized_bytes"], "serialized_bytes", True))
    return best, sizes


def yard_run(path):
    """(median, p95, frames, final state) of processing_time from SKIP_S after the first status; raises Invalid."""
    info = load_json(os.path.join(path, "run.json"))
    rows = load_csv(os.path.join(path, "status.csv"), ("stamp", "state", "input_backlog_drops", "processing_time", "reset_count"))
    if info.get("harness_failed") is not False or number(info.get("scans_played"), path + " scans_played", True) <= 0:
        raise Invalid(f"{path}: harness failed or no scan played")
    if info.get("drain") == "timeout":
        raise Invalid(f"{path}: the queue did not drain")
    if any(r["state"] == "LOST" for r in rows) or info.get("final_state") == "LOST":
        raise Invalid(f"{path}: LOST")
    if max(number(r["input_backlog_drops"], "drops", True) for r in rows) > 0:
        raise Invalid(f"{path}: a backlog drop")
    frames, previous = 0, 0
    for r in rows:  # a status of a reset is not the status of a frame
        frames += number(r["reset_count"], "reset_count", True) == previous
        previous = number(r["reset_count"], "reset_count", True)
    if frames != info["scans_played"]:
        raise Invalid(f"{path}: {frames} frame statuses for {info['scans_played']} scans")
    first = number(rows[0]["stamp"], "stamp")
    times = [exact(r["processing_time"]) for r in rows if number(r["stamp"], "stamp") >= first + SKIP_S]
    if not times:
        raise Invalid(f"{path}: no status 2 s after the first")
    return statistics.median(times), percentile95(times)


def judge(root):
    label = expected_map(root)
    lines, notes = {}, []
    for kind, arms in ARMS.items():
        base = os.path.join(root, kind)
        for name in sorted(os.listdir(base)) if os.path.isdir(base) else []:
            if not re.fullmatch(r"[A-Za-z0-9]+_[1-3]", name):
                notes.append(f"excluded, not read: {kind}/{name}")
    route = {a: [run_dir(root, "route", a, i) for i in REPS] for a in ARMS["route"]}
    vm = {"route": {}, "node": {}}
    held, builds = {}, []
    for arm, dirs in route.items():
        vm["route"][arm] = [check_run(load_json(os.path.join(d, "run.json")), arm, label, d) for d in dirs]
        held[arm] = [held_max(os.path.join(d, "messages.csv")) for d in dirs]
    for d in route["opt1"]:
        rows = load_csv(os.path.join(d, "builds.csv"), ("query_start_ns", "publish_start_ns", "publish_end_ns"))
        for r in rows:
            q, s, e = (number(r[k], k, True) for k in ("query_start_ns", "publish_start_ns", "publish_end_ns"))
            if not q <= s <= e:
                raise Invalid(f"{d}/builds.csv: times out of order")
            builds.append(s - q)
    for arm in ARMS["node_static"]:
        for i in REPS:
            d = run_dir(root, "node_static", arm, i)
            vm["node"].setdefault(arm, []).append(check_run(load_json(os.path.join(d, "result.json")), arm, label, d))
    yard = {a: [yard_run(run_dir(root, "yard", a, i)) for i in REPS] for a in ARMS["yard"]}
    b_dirs = [run_dir(root, "yard", "B", i) for i in REPS]
    published = [len(held_max(os.path.join(d, "view", "messages.csv"))[1]) for d in b_dirs]

    # Line 1
    top, bottom = max(h for h, _ in held["opt1"]), min(h for h, _ in held["today"])
    lines[1] = (4 * top <= bottom, f"held max opt1 {top} points, today min {bottom}: {top / bottom:.4f} (limit 0.25)")
    # Line 2, twice
    for key, text in (("route", "harness"), ("node", "node")):
        m1, m0 = statistics.median(vm[key]["opt1"]), statistics.median(vm[key]["today"])
        lines[f"2 {text}"] = (m1 <= m0, f"VmHWM median opt1 {m1} kB, today {m0} kB (limit: not above)")
    # Line 3
    result3, texts = True, []
    for idx, name in ((0, "median"), (1, "p95")):
        per = {a: statistics.median(r[idx] for r in yard[a]) for a in yard}
        spread = max(r[idx] for r in yard["A"]) - min(r[idx] for r in yard["A"])
        allowed = max(Fraction(5, 100) * per["A"], spread)
        result3 = result3 and per["B"] - per["A"] <= allowed
        texts.append(f"{name} A {float(per['A']):.6f} B {float(per['B']):.6f} C {float(per['C']):.6f} s, allowed +{float(allowed):.6f}")
    lines[3] = (result3, "; ".join(texts) + f"; clouds published in B: {published}")
    # Line 4
    sizes = [s for _, group in held["opt1"] for s in group]
    if not builds or not sizes:
        raise Invalid("the option 1 runs have no build or no ~/local_map message")
    p95, big = percentile95(builds), max(sizes)
    lines[4] = (p95 <= BUILD_LIMIT_NS and big <= MESSAGE_LIMIT,
                f"build p95 {p95 / 1e6:.3f} ms over {len(builds)} builds (limit 200), largest message {big} bytes (limit 5000000)")
    return lines, notes


def main(argv):
    if len(argv) != 2:
        print(__doc__)
        return 2
    try:
        lines, notes = judge(argv[1])
    except Invalid as e:
        print(f"INVALID: {e}")
        return 3
    for note in notes:
        print(note)
    for key, (ok, text) in lines.items():
        print(f"line {key}: {'PASS' if ok else 'FAIL'}: {text}")
    ok = all(v[0] for v in lines.values())
    print("VERDICT:", "PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv))
