#!/usr/bin/env python3
"""Verdict of the local map rule (issue 229, docs/progress/2026-12-07-local-map-plan.md) as retried with a 3.0 m overview
(issue 310, docs/progress/2026-12-08-local-map-retry-rule.md) on the output of local_map_measure.sh. The verdict of issue 229
is this script as of 17a9c22; a root of those runs (option 1 at 2.0 m) is invalid here.

  local_map_verdict.py <root>

Exit 0: every line passes. 1: a line fails. 3: a run is missing or invalid (the verdict is not given, never a pass). Standard
library only. Every comparison is the stricter reading fixed on the issue; no number is rounded before it is compared.
Layout of <root>: pilot.json; route/<arm>_<i>/{run.json,builds.csv,messages.csv} for arm false, today, opt1, opt2;
node_static/<arm>_<i>/{result.json,view/messages.csv} for false, today, opt1; yard/<arm>_<i>/{status.csv,run.json} for A, B, C
(B: view/messages.csv); i = 1..3; each of these run directories also host_check.json (the host driver's container and load check).
Any other directory of these (<arm>_<i>.invalid-<k>) is listed, not read.
  1. Held points (the ~/map message + the largest ~/local_map message of the run, whatever order they arrived in), the largest of
     the three option 1 runs times 4 at most the smallest of the three today runs (at most 25 %, integers).
  2. VmHWM [kB], median of 3, option 1 not above today: on the harness and on the node (no tolerance).
  3. processing_time of the yard from 2 s after the first status: per run median and p95 (nearest rank); per arm the median of
     the 3 runs. B minus A at most max(5 % of A, the range of the 3 runs of A), for both.
  4 build. Build time (query start to publish start) of the pooled option 1 builds, p95 at most 200 ms.
  4 ~/map. Every ~/map message a viewer received in an option 1 run (3 route, 3 node-static option 1, 3 yard B: 9 messages) at
     most 5 000 000 serialized bytes.
  4 ~/local_map. Every ~/local_map message a viewer received in an option 1 run (3 route, 3 yard B) at most 5 000 000 bytes.
Invalid: a missing run or file, a run without host_check.json or whose host check is not ok (a foreign or missing container
after it) or whose run exit is not 0, an arm or map that is not the expected one (the 5 GB switch of pilot.json: either VmHWM
above 5 000 000 000 bytes means the fallback map), a node-static option 1 or yard B config whose map_cloud_voxel is not 3.0, a
yard B viewer without exactly one ~/map message, a route run whose settings (run.json values) are not those of its arm or whose route
is not the fixed one (460 s, 60 s standing, 4601 poses), a lost message (the viewer must hold exactly one ~/map message, of
published_map_points points, when publish_map is on and none when it is off, and exactly build_count ~/local_map messages, the
rows of builds.csv), a node-static run whose viewer did not get exactly one ~/map message (today, option 1) or got any
(false), a yard run whose cell is not its arm, a B run whose viewer got no ~/local_map message, a yard run with a
backlog drop, LOST, a harness failure, no scan played, a frame without a status (statuses of frames, resets left out, differ from
scans_played) or a drain timeout. An empty messages.csv (header only) is valid where the arm publishes nothing.
"""
import csv
import json
import math
import os
import re
import statistics
import sys
from fractions import Fraction

OVERVIEW_VOXEL = 3.0  # issue 310; 2.0 in issue 229
# The localization_ros keys of each arm (as local_map_measure.sh sets them) and the fixed route of the harness. "today" is the
# shipped config before issue 310 made option 1 the shipped one
SETTINGS = {
    "false": {"publish_map": False, "publish_local_map": False},
    "today": {"publish_map": True, "map_cloud_voxel": 0.5, "publish_local_map": False},
    "opt1": {"publish_map": True, "map_cloud_voxel": OVERVIEW_VOXEL, "publish_local_map": True},
    "opt2": {"publish_map": False, "publish_local_map": True},
}
ROUTE = {"duration_s": 460, "stand_s": 60, "pose_count": 4601}
ARMS = {"route": ("false", "today", "opt1", "opt2"), "node_static": ("false", "today", "opt1"), "yard": ("A", "B", "C")}
REPS = (1, 2, 3)
LIMIT_BYTES = 5_000_000_000  # the 5 GB switch, in bytes
BUILD_LIMIT_NS = 200_000_000
MAP_MESSAGE_LIMIT = 5_000_000  # each ~/map message
LOCAL_MESSAGE_LIMIT = 5_000_000  # each ~/local_map message
SKIP_S = 2.0


class Invalid(Exception):
    pass


def load_json(path):
    try:
        with open(path) as f:
            return json.load(f)
    except (OSError, ValueError) as e:
        raise Invalid(f"{path}: {e}")


def load_csv(path, columns, empty_ok=False):
    """The rows of a CSV file with these columns; a file with the header and no row is valid only with empty_ok."""
    try:
        with open(path, newline="") as f:
            reader = csv.DictReader(f)
            rows = list(reader)
            header = reader.fieldnames or []
    except OSError as e:
        raise Invalid(f"{path}: {e}")
    if not set(columns) <= set(header):
        raise Invalid(f"{path}: the columns {columns} are missing")
    if not rows and not empty_ok:
        raise Invalid(f"{path}: no rows")
    if any(r[c] is None for r in rows for c in columns):
        raise Invalid(f"{path}: a short row")
    return [{c: r[c] for c in columns} for r in rows]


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
    check = load_json(os.path.join(path, "host_check.json"))
    if check.get("ok") is not True or check.get("run_exit") != 0:
        raise Invalid(f"{path}: the host check is {check.get('ok')!r}, run exit {check.get('run_exit')!r}: not a measured run")
    return path


def check_run(info, arm, label, path):
    # The harness writes the map directory (<root>/maps/<label>), the node run the label
    if info.get("arm") != arm or os.path.basename(os.path.normpath(str(info.get("map", "")))) != label:
        raise Invalid(f"{path}: arm/map are {info.get('arm')!r}/{info.get('map')!r}, expected {arm}/{label}")
    return number(info.get("vm_hwm_kb"), path + " vm_hwm_kb", True)


def check_route_run(info, arm, path):
    """The settings and the route of a harness run are those of its arm and of the fixed route."""
    values = info.get("values")
    if not isinstance(values, dict):
        raise Invalid(f"{path}: run.json has no values")
    for key, want in SETTINGS[arm].items():
        got = values.get(key)
        if isinstance(want, bool):
            ok = got in (0, 1) and bool(got) == want  # the harness writes 1 or 0 (also true or false)
        else:
            ok = isinstance(got, (int, float)) and not isinstance(got, bool) and got == want
        if not ok:
            raise Invalid(f"{path}: {key} is {got!r}, the arm {arm} sets {want!r}")
    route = info.get("route") or {}
    got = {"duration_s": route.get("duration_s"), "stand_s": route.get("stand_s"), "pose_count": info.get("pose_count")}
    if any(number(got[k], f"{path} {k}") != v for k, v in ROUTE.items()):
        raise Invalid(f"{path}: route {got}, the fixed route is {ROUTE}")


def topic_kind(path, topic):
    if topic.endswith("/local_map"):
        return "local_map"
    if topic.endswith("/map"):
        return "map"
    raise Invalid(f"{path}: unknown topic {topic!r}")


def check_complete(info, rows, builds, path):
    """No message is lost: every message the harness published (run.json, builds.csv) is in the viewer's messages.csv."""
    maps = [number(r["points"], "points", True) for r in rows if topic_kind(path, r["topic"]) == "map"]
    locals_ = sum(topic_kind(path, r["topic"]) == "local_map" for r in rows)
    published = number(info.get("published_map_points"), path + " published_map_points", True)
    count = number(info.get("build_count"), path + " build_count", True)
    if info["values"].get("publish_map"):
        if maps != [published] or published <= 0:
            raise Invalid(f"{path}: the viewer got ~/map messages of {maps} points, the harness published one of {published}")
    elif maps or published != 0:
        raise Invalid(f"{path}: publish_map is off, yet ~/map messages {maps} (published {published})")
    if count != len(builds) or locals_ != count:
        raise Invalid(f"{path}: {locals_} ~/local_map messages at the viewer, build_count {count}, {len(builds)} rows in builds.csv")


def exact(value):
    """A decimal as written in the file, so that 5 % is compared without rounding."""
    number(value, "processing_time")
    return Fraction(value)


def percentile95(values):
    ordered = sorted(values)
    return ordered[math.ceil(0.95 * len(ordered)) - 1]  # nearest rank, the higher value


def load_messages(path):
    """The viewer's messages.csv; header only is valid (an arm that publishes nothing)."""
    return load_csv(path, ("recv_ns", "topic", "points", "serialized_bytes"), empty_ok=True)


def held_max(path, rows):
    """Points held at most, read the stricter way: the largest ~/map message plus the largest ~/local_map message, whatever order
    they arrived in. Also the serialized sizes per topic: {"map": [...], "local_map": [...]}."""
    largest, sizes = {"map": 0, "local_map": 0}, {"map": [], "local_map": []}
    for r in rows:
        kind = topic_kind(path, r["topic"])
        largest[kind] = max(largest[kind], number(r["points"], "points", True))
        sizes[kind].append(number(r["serialized_bytes"], "serialized_bytes", True))
    return largest["map"] + largest["local_map"], sizes


def config_value(path, key):
    """The number of a key in a config file with comments (the regex of set_keys in local_map_measure.sh)."""
    try:
        with open(path) as f:
            found = re.findall(r'"%s"\s*:\s*([^,\n}]+)' % re.escape(key), f.read())
    except OSError as e:
        raise Invalid(f"{path}: {e}")
    if len(found) != 1:
        raise Invalid(f"{path}: {len(found)} keys {key}, expected 1")
    return number(found[0].strip(), f"{path} {key}")


def check_overview(path):
    voxel = config_value(path, "map_cloud_voxel")
    if voxel != OVERVIEW_VOXEL:
        raise Invalid(f"{path}: map_cloud_voxel is {voxel}, option 1 uses {OVERVIEW_VOXEL}")


YARD_POINTS_QOS = {"profile": "sensor_data", "reliability": "reliable", "depth": 5}  # arm R of sim/scripts/ros_config.py


def yard_run(path, arm):
    """(median, p95) of processing_time from SKIP_S after the first status; raises Invalid."""
    info = load_json(os.path.join(path, "run.json"))
    if info.get("cell") != arm:
        raise Invalid(f"{path}: cell is {info.get('cell')!r}, expected {arm}")
    ref = load_json(os.path.join(path, "config", "arm_ref.json"))  # the cloud QoS as written (ros_config.py --arm R)
    if ref.get("arm") != "R" or ref.get("points_qos") != YARD_POINTS_QOS:
        raise Invalid(f"{path}: the clouds are not subscribed reliable, depth 5 (config/arm_ref.json)")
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
    big = {"map": [], "local_map": []}  # (bytes, run) of every message of an option 1 run, per topic
    for arm, dirs in route.items():
        vm["route"][arm], held[arm] = [], []
        for d in dirs:
            info = load_json(os.path.join(d, "run.json"))
            vm["route"][arm].append(check_run(info, arm, label, d))
            check_route_run(info, arm, d)
            rows = load_messages(os.path.join(d, "messages.csv"))
            built = load_csv(os.path.join(d, "builds.csv"), ("query_start_ns", "publish_start_ns", "publish_end_ns"), empty_ok=True)
            check_complete(info, rows, built, d)
            held[arm].append(held_max(d, rows))
            for kind, group in held[arm][-1][1].items():
                big[kind] += [(b, d) for b in group] if arm == "opt1" else []
            for r in built if arm == "opt1" else []:
                q, s, e = (number(r[k], k, True) for k in ("query_start_ns", "publish_start_ns", "publish_end_ns"))
                if not q <= s <= e:
                    raise Invalid(f"{d}/builds.csv: times out of order")
                builds.append(s - q)
    for arm in ARMS["node_static"]:
        for i in REPS:
            d = run_dir(root, "node_static", arm, i)
            vm["node"].setdefault(arm, []).append(check_run(load_json(os.path.join(d, "result.json")), arm, label, d))
            # The viewer beside the node: the one latched ~/map message of today and option 1 reached a subscriber, none for false
            path = os.path.join(d, "view", "messages.csv")
            sizes = held_max(path, load_messages(path))[1]
            maps = len(sizes["map"])
            if maps != (0 if arm == "false" else 1):
                raise Invalid(f"{path}: {maps} ~/map messages, expected {0 if arm == 'false' else 1}")
            if arm == "opt1":
                check_overview(os.path.join(d, "config", "r2", "config_ros.json"))
                big["map"] += [(b, d) for b in sizes["map"]]
    yard = {a: [yard_run(run_dir(root, "yard", a, i), a) for i in REPS] for a in ARMS["yard"]}
    published = []
    for i in REPS:  # B is option 1 with a subscriber: a run without a single ~/local_map message did not measure it
        d = run_dir(root, "yard", "B", i)
        check_overview(os.path.join(d, "config", "config_ros.json"))
        path = os.path.join(d, "view", "messages.csv")
        sizes = held_max(path, load_messages(path))[1]
        published.append(len(sizes["local_map"]))
        if published[-1] == 0:
            raise Invalid(f"{path}: no ~/local_map message in a B run")
        if len(sizes["map"]) != 1:
            raise Invalid(f"{path}: {len(sizes['map'])} ~/map messages in a B run, expected 1")
        for kind, group in sizes.items():
            big[kind] += [(b, d) for b in group]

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
    # Line 4, per topic: every ~/map and every ~/local_map message a viewer received in an option 1 run
    if not builds or not any(sizes["local_map"] for _, sizes in held["opt1"]):
        raise Invalid("the option 1 runs have no build or no ~/local_map message")
    if len(big["map"]) != 3 * len(REPS):
        raise Invalid(f"{len(big['map'])} ~/map messages in the option 1 runs, expected {3 * len(REPS)}")
    p95 = percentile95(builds)
    lines["4 build"] = (p95 <= BUILD_LIMIT_NS, f"p95 {p95 / 1e6:.3f} ms over {len(builds)} builds (limit 200)")
    for kind, limit in (("map", MAP_MESSAGE_LIMIT), ("local_map", LOCAL_MESSAGE_LIMIT)):
        size, where = max(big[kind])
        lines[f"4 ~/{kind}"] = (size <= limit, f"largest of {len(big[kind])} messages {size} bytes in "
                                f"{os.path.relpath(where, root)} (limit {limit})")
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
