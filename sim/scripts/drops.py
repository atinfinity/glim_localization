#!/usr/bin/env python3
"""The `drops` suite of scenarios.py (docs/sim_eval.md, "IMU dropouts and frame drops"; issue 9, Step 2).

Runs inside the development container, through scripts/sim_scenarios.sh <out name> drops. Every case replays a derived dataset
(scripts/replay_drop.py: hard links to the point files, a new imu.csv and meta.json) of the finished recording over its whole
length, from the exact first pose, with its map and a derived config in which every `*num_threads` key is 1 (a run with 2 threads
is not byte-deterministic, and the cases are single runs). The recording is replayed twice with this config first (base_a, base_b);
if they differ the suite ends "error: baseline not deterministic" and prints no case. Nothing is tuned after a result: the places,
durations, seeds, margins and limits below were fixed before the first run (docs/progress/2026-11-30-sim-drops.md).

Cases (all times in seconds since the first frame; the segment times of sim/worlds/sim_eval_room.sdf are converted with the
offset measured from the ground truth: first frame stamp minus the start of the scripted motion):
  imu_<place>_<dur>   --drop-imu, place hold (1.0), slalom (centre of the first sine segment, segment time 9.0), turn (centre of
                      the first 90 deg bump, 16.5) and t20 (20.0, which is a straight, not the slalom: 19 to 25 s); dur 0.02, 0.1,
                      0.3, 0.45, 0.6, 2.0. hold and t20 start at the place, slalom and turn are centred. --on-imu-gap reset.
  abort_t20_0p3       0.3 s at t20 with --on-imu-gap abort.
  frames_<place>_<n>  --drop-frames from the centre of slalom and turn, n = 1, 5, 10, 30 frames in a row.
  keep_2, keep_3      --keep-every 2 and 3 (5 Hz, 3.3 Hz).
  random_p10, p30     --drop-random 0.1 and 0.3 with the smallest seed >= 1 for which the first and the last frame are kept
                      (chosen from the tool's output alone, before any replay).
  control_nothing     the tool with no drop option: must equal base_a (five items below).

Checks that cannot be empty. Every case: each requested option removed something (meta.json "drop") and the removed IMU samples equal
the samples of the source imu.csv inside the window as counted here, not as read from the tool; for frames the removed stamps equal
the stamps computed here from the source. A completed run (exit 0 or 1 with the frames of the dataset): the stamps in frames.csv are
exactly the source stamps minus the removed ones and sum(num_imu_fed) is base_a's sum minus the removed samples. An aborted run
(exit 3): the baseline's header, k >= 1 rows that are the first k stamps of base_a, the last stamp at START - 1.0 .. START + DUR + 0.1
and, for the rows up to START - 0.5 (at least one), the baseline's num_imu_fed. Anything else is "error" (the amendment: what is neither
completed nor aborted), for a pinned and a recorded-only case alike, and ends the suite with exit 1: a run that ends LOST (exit 1 whose
last row is LOST) has only the leading stamps of the expected list checked, carries the problem "the run ended LOST", and fails every
pin of its case by an explicit rule (pin_results), whatever its exit code or summary. An error never satisfies a pin. A case definition with an IMU window that
starts before 0.5 s or ends later than 1 s before the last frame, or that removes the first or the last frame, is refused (the sum of
num_imu_fed does not follow the removed samples there).

The places above are the room's. The yard (sim/worlds/sim_eval_yard.sdf, 2 m/s) has its own profile in PROFILES, chosen by the
first ground-truth position, with the places hold (1.0), ramp (centre of the speed ramp 0 -> 2 m/s, segment time 3.5), straight
(12.0), turn (22.0) and slalom (44.0) and the abort case at straight; a ramp case also records the error of the first estimate after the
window (error_after_end_m), and results.json gets places.profile. Every other start is refused (exit 2).

Pins (the other cases are recorded): 0.02 s: exit 0, 0 resets. 0.1, 0.3, 0.45 s: imu_gap_resets exactly 1, and at all four places
the error stays below 0.05 m from at most 3.0 s after the window end on (the estimates after the window end, settled_at of
scenarios.py with limit 0.05). 0.6, 2.0 s and the abort case: exit 3. frames_*_1 and keep_2: replay exit 0, evaluate.py --settle 3
--max-trans 0.1 --max-rot-deg 1 passes and 0 resets. Precondition: base_a stays below 0.05 m from 3 s on, else "error: baseline".
control_nothing against base_a: traj_localization.txt bytes; frames.csv header, rows and every column except t_load_ms,
t_preprocess_ms, t_odometry_ms; summary.json except map_load_seconds, odometry_setup_seconds, wall_seconds, init_search.seconds (scenarios.compare_runs);
dataset files bytes-equal except meta.json, meta.json equal as JSON without "drop"; "drop" records 0 frames and 0 samples removed.

Outputs: <out>/scenarios/drops/results.json, results.md, config/ (the one-thread config), data/<case>, runs/<case>. Exit codes as
scenarios.py: 0 ok, 1 a check failed (an error, a pin, the control or the baseline), 2 bad arguments or a setup error.
"""
import concurrent.futures
import csv
import json
import math
import os
import platform
import shutil
import subprocess
import sys
import time
from decimal import Decimal

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import scenarios as sc  # noqa: E402
rr = sc.rr

DROP_TOOL = os.path.join(rr.REPO_ROOT, "scripts", "replay_drop.py")
NS = 10**9

ROOM, YARD = "sim_eval_room", "sim_eval_yard"
# What is tied to a world (docs/sim_eval.md, "Drops in the yard"), chosen by the first ground-truth position. start = that position;
# ramp = (peak speed in m/s, duration in s) of the cosine speed ramp that starts RAMP_START_S into the scripted motion;
# segment_time_s = the centres of the places in segment time (the <segment> list of sim/worlds/<world>.sdf), converted with the measured
# offset; fixed_place_s = places in seconds since the first frame; places = the cases' order; centred = places whose IMU window is
# centred on the place (the others start at it); frames = places of the frame drops, which start at the centre;
# turn_bump_half_s = half the bump segment; abort = place and duration of the abort case. scripts/tests/test_sim_drops.py checks the
# table against the segment list of the world file.
PROFILES = {
    ROOM: {"start": (3.0, 3.0, 1.0), "ramp": (1.0, 2.0),
           "segment_time_s": {"slalom": Decimal("9.0"), "turn": Decimal("16.5")},
           "fixed_place_s": {"hold": Decimal("1.0"), "t20": Decimal("20.0")},  # t20 is inside the straight of 19 to 25 s
           "places": ("hold", "slalom", "turn", "t20"), "centred": ("slalom", "turn"), "frames": ("slalom", "turn"),
           "turn_bump_half_s": 2.5, "abort": ("t20", "0.3")},
    YARD: {"start": (4.0, 4.0, 1.0), "ramp": (2.0, 3.0),
           "segment_time_s": {"ramp": Decimal("3.5"), "turn": Decimal("22.0"), "slalom": Decimal("44.0")},
           "fixed_place_s": {"hold": Decimal("1.0"), "straight": Decimal("12.0")},  # the straight of 5 to 19 s
           "places": ("hold", "ramp", "straight", "turn", "slalom"), "centred": ("ramp", "turn", "slalom"), "frames": ("turn", "slalom"),
           "turn_bump_half_s": 3.0, "abort": ("straight", "0.3")},
}
START_TOLERANCE_M = 0.01
IMU_DURATIONS = ("0.02", "0.1", "0.3", "0.45", "0.6", "2.0")
RESET_DURATIONS = ("0.1", "0.3", "0.45")  # expected: one reset, back below 0.05 m
ABORT_DURATIONS = ("0.6", "2.0")  # expected: exit 3
FRAME_COUNTS = (1, 5, 10, 30)
KEEP_EVERY = (2, 3)
RANDOM_PS = ("0.1", "0.3")
SEED_MAX = 1000

MIN_START_S = Decimal("0.5")  # an IMU window starts at 0.5 s or later
TAIL_MARGIN_S = Decimal("1.0")  # and ends at least 1 s before the last frame
ABORT_BEFORE_S = Decimal("1.0")  # the aborted run's last stamp is not earlier than START - 1.0
ABORT_AFTER_S = Decimal("0.1")  # nor later than START + DUR + 0.1
ABORT_FED_S = Decimal("0.5")  # rows up to START - 0.5 have the baseline's num_imu_fed
SETTLE_LIMIT_M = 0.05
SETTLE_WITHIN_S = 3.0
BASELINE_QUIET_FROM_S = 3.0  # base_a stays below SETTLE_LIMIT_M from here on
GUARD_YAW_PEAK_S = 0.1  # the peak of the ground-truth yaw rate within this of the computed turn centre
RAMP_CROSS_M = 0.5  # the ramp of the speed (segment 2 to 4 s) is placed by the time the pose is this far from the start
RAMP_START_S = 2.0
RAMP_TOLERANCE_M = 0.05
HOLD_TOLERANCE_M = 0.01

FRAMES_COLUMNS = ("stamp_ns", "result", "state", "reset_count", "num_imu_fed", "inlier_ratio")  # columns this module reads
PIN_EXIT3 = "exit_3"
PIN_EXIT0 = "exit_0"
PIN_RESETS0 = "resets_0"
PIN_RESETS1 = "resets_1"
PIN_SETTLE = "settled_within_3s"
PIN_EVAL = "evaluate_pass"


class SuiteError(RuntimeError):
    """A setup error or an error that ends the suite before any case is judged."""


# ---------------------------------------------------------------------------------------------------------
# Places and cases
# ---------------------------------------------------------------------------------------------------------

def ramp_distance(s, speed=1.0, dur=2.0):
    """Distance travelled s seconds into the speed ramp 0 -> speed of the scripted motion (cosine ramp over dur s)."""
    return speed * (s / 2.0 - dur * math.sin(math.pi * s / dur) / (2.0 * math.pi))


def read_gt(path):
    rows = [line.split() for line in open(path) if line.strip() and not line.startswith("#")]
    values = np.array([[float(v) for v in row[:8]] for row in rows])
    return values[:, 0], values[:, 1:4], values[:, 4:8]


def motion_start_s(t, xyz, profile):
    """The time (gt clock) at which the scripted motion started, from the ground truth: the pose is RAMP_CROSS_M from where it
    stood in the hold at the time the ramp covers that distance. Checks the hold (still until 1.5 s into the motion) and the
    distance at the end of the ramp (profile["ramp"]). Raises SuiteError if the profile does not fit."""
    speed, dur = profile["ramp"]
    start = xyz[t <= t[0] + 0.5]
    p0 = np.median(start[:, :2], axis=0)
    dist = np.linalg.norm(xyz[:, :2] - p0, axis=1)
    over = np.nonzero(dist >= RAMP_CROSS_M)[0]
    if not len(over) or over[0] == 0:
        raise SuiteError("the ground truth never moves 0.5 m from its start (or already has at its first pose)")
    i = over[0]
    t_cross = t[i - 1] + (t[i] - t[i - 1]) * (RAMP_CROSS_M - dist[i - 1]) / (dist[i] - dist[i - 1])
    lo, hi = 0.0, dur
    for _ in range(60):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if ramp_distance(mid, speed, dur) < RAMP_CROSS_M else (lo, mid)
    start_t = t_cross - RAMP_START_S - lo
    for when, expected, what in ((start_t + 1.5, 0.0, "the hold"), (start_t + RAMP_START_S + dur, speed * dur / 2, "the end of the ramp")):
        at = float(np.interp(when, t, dist))
        limit = HOLD_TOLERANCE_M if expected == 0.0 else RAMP_TOLERANCE_M
        if abs(at - expected) > limit:
            raise SuiteError(f"the ground truth does not follow the scripted profile: {at:.4f} m from the start at {what} "
                             f"({when:.3f} s), expected {expected:.2f} m +- {limit}")
    return float(start_t)


def yaw_of(quat):
    qx, qy, qz, qw = quat.T
    return np.unwrap(np.arctan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz)))


def yaw_rate_peak_s(t, quat, lo, hi, half=0.25):
    """The time of the largest |yaw rate| (central difference over +-half s) among the gt stamps in [lo, hi]."""
    yaw = yaw_of(quat)
    rate = (np.interp(t + half, t, yaw) - np.interp(t - half, t, yaw)) / (2 * half)
    inside = (t >= lo) & (t <= hi)
    if not inside.any():
        raise SuiteError(f"no ground truth between {lo:.2f} and {hi:.2f} s")
    index = np.nonzero(inside)[0][np.argmax(np.abs(rate[inside]))]
    return float(t[index])


def choose_profile(gt_path):
    """(name, profile) of the world whose start position is the first ground-truth position; SuiteError for any other start."""
    first = read_gt(gt_path)[1][0]
    for name, profile in PROFILES.items():
        if np.allclose(first, profile["start"], atol=START_TOLERANCE_M, rtol=0):
            return name, profile
    known = ", ".join(f"{n} {tuple(p['start'])}" for n, p in PROFILES.items())
    raise SuiteError(f"the ground truth starts at {first.round(3).tolist()}, which is no known world ({known})")


def measure_places(gt_path, first_ns, profile=None):
    """(offset, places, guard): offset = first frame stamp - motion start in ms-exact Decimal seconds; places = the centre or
    start of each place in seconds since the first frame; guard = the measured and computed turn centre."""
    profile = profile or choose_profile(gt_path)[1]
    t, xyz, quat = read_gt(gt_path)
    first_s = first_ns / NS
    offset = Decimal(f"{first_s - motion_start_s(t, xyz, profile):.3f}")
    places = dict(profile["fixed_place_s"])
    for name, segment in profile["segment_time_s"].items():
        places[name] = segment - offset
    turn = float(places["turn"])
    peak = yaw_rate_peak_s(t - first_s, quat, turn - profile["turn_bump_half_s"], turn + profile["turn_bump_half_s"])
    guard = {"turn_centre_s": turn, "yaw_rate_peak_s": peak, "limit_s": GUARD_YAW_PEAK_S}
    if abs(peak - turn) > GUARD_YAW_PEAK_S:
        raise SuiteError(f"the peak of the ground-truth yaw rate ({peak:.3f} s) is not within {GUARD_YAW_PEAK_S} s of the "
                         f"computed turn centre ({turn:.3f} s): the segment times do not fit the recording")
    return offset, places, guard


def text(value):
    """A Decimal as plain decimal text (no exponent), without trailing zeros but with at least one decimal."""
    out = format(value.normalize(), "f")
    return out if "." in out else out + ".0"


def tag(value):
    return str(value).replace(".", "p")


def make_cases(places, last_rel_s, profile=None):
    """The cases of the suite in report order, with the arguments of replay_drop.py and the pins. Raises SuiteError for a case
    definition that is refused (IMU window too early or too late)."""
    profile = profile or PROFILES[ROOM]
    cases = [{"name": "control_nothing", "kind": "control", "tool_args": [], "pins": []}]
    for place in profile["places"]:
        for dur in IMU_DURATIONS:
            half = Decimal(dur) / 2 if place in profile["centred"] else Decimal(0)
            start = places[place] - half
            cases.append({
                "name": f"imu_{place}_{tag(dur)}", "kind": "imu", "place": place, "dur_s": dur, "start_s": text(start),
                "tool_args": ["--drop-imu", f"{text(start)}:{dur}"], "on_imu_gap": "reset", "pins": imu_pins(dur)})
    place, dur = profile["abort"]
    cases.append({"name": f"abort_{place}_{tag(dur)}", "kind": "imu", "place": place, "dur_s": dur, "start_s": text(places[place]),
                  "tool_args": ["--drop-imu", f"{text(places[place])}:{dur}"], "on_imu_gap": "abort", "pins": [PIN_EXIT3]})
    for place in profile["frames"]:
        for count in FRAME_COUNTS:
            cases.append({"name": f"frames_{place}_{count}", "kind": "frames", "place": place, "count": count,
                          "start_s": text(places[place]), "tool_args": ["--drop-frames", f"{text(places[place])}:{count}"],
                          "on_imu_gap": "reset", "pins": [PIN_EVAL, PIN_RESETS0] if count == 1 else []})
    for n in KEEP_EVERY:
        cases.append({"name": f"keep_{n}", "kind": "keep", "n": n, "tool_args": ["--keep-every", str(n)], "on_imu_gap": "reset",
                      "pins": [PIN_EVAL, PIN_RESETS0] if n == 2 else []})
    for p in RANDOM_PS:
        cases.append({"name": f"random_p{int(Decimal(p) * 100)}", "kind": "random", "p": p, "tool_args": None, "on_imu_gap": "reset",
                      "pins": []})
    for case in cases:
        case.setdefault("on_imu_gap", "reset")
        if case["kind"] == "imu":
            start, dur = Decimal(case["start_s"]), Decimal(case["dur_s"])
            if start < MIN_START_S or start + dur > Decimal(last_rel_s) - TAIL_MARGIN_S:
                raise SuiteError(f"{case['name']}: the IMU window {start}..{start + dur} s is refused (it must start at "
                                 f"{MIN_START_S} s or later and end {TAIL_MARGIN_S} s before the last frame at {last_rel_s} s)")
    return cases


def imu_pins(dur):
    if dur == "0.02":
        return [PIN_EXIT0, PIN_RESETS0]
    if dur in RESET_DURATIONS:
        return [PIN_RESETS1, PIN_SETTLE]
    return [PIN_EXIT3]


# ---------------------------------------------------------------------------------------------------------
# The source and the expected removals (counted here, not read from the tool)
# ---------------------------------------------------------------------------------------------------------

def load_source(data):
    points = os.path.join(data, "points")
    stamps = sorted(int(f[:-4]) for f in os.listdir(points) if f.endswith(".bin"))
    with open(os.path.join(data, "imu.csv")) as handle:
        all_lines = handle.read().splitlines()
    lines = [line for line in all_lines[1:] if line.strip()]
    imu = [int(line.split(",", 1)[0]) for line in lines]
    if not stamps or not imu:
        raise SuiteError(f"{data} has no frames or no IMU samples")
    return {"stamps": stamps, "first_ns": stamps[0], "last_ns": stamps[-1], "imu": imu, "imu_lines": lines}


def seconds_ns(value):
    return int(Decimal(value) * NS)


def count_imu_removed(source, start_s, dur_s):
    lo = seconds_ns(start_s)
    hi = lo + seconds_ns(dur_s)
    return sum(1 for s in source["imu"] if lo <= s - source["first_ns"] < hi)


def expected_imu_lines(case, source):
    """The lines of the source imu.csv that must remain: all of them, minus the window of an IMU case."""
    if case["kind"] != "imu":
        return list(source["imu_lines"])
    lo = seconds_ns(case["start_s"])
    hi = lo + seconds_ns(case["dur_s"])
    return [line for line, s in zip(source["imu_lines"], source["imu"]) if not lo <= s - source["first_ns"] < hi]


def expected_removed_frames(case, source):
    """The stamps a frame option must remove, computed from the source stamps; None for the random option."""
    stamps = source["stamps"]
    if case["kind"] == "frames":
        lo = seconds_ns(case["start_s"])
        first = next((i for i, s in enumerate(stamps) if s - source["first_ns"] >= lo), None)
        if first is None:
            return set()
        return set(stamps[first:first + case["count"]])
    if case["kind"] == "keep":
        return {s for i, s in enumerate(stamps) if i % case["n"] != 0}
    return set() if case["kind"] in ("imu", "control") else None


def refuse_end_frames(removed, source):
    if source["stamps"][0] in removed or source["stamps"][-1] in removed:
        return "the case removes the first or the last frame"
    return None


# ---------------------------------------------------------------------------------------------------------
# Deriving the datasets
# ---------------------------------------------------------------------------------------------------------

def derive(source_dir, dest, tool_args, log, timeout):
    """Run replay_drop.py; returns (exit code, the drop record of the output meta.json or None)."""
    shutil.rmtree(dest, ignore_errors=True)
    os.makedirs(os.path.dirname(dest), exist_ok=True)
    code = rr.run_logged(rr.py(DROP_TOOL, source_dir, "--out", dest, *tool_args), log, timeout)
    if code != 0 or not os.path.isfile(os.path.join(dest, "meta.json")):
        return code, None
    return code, json.load(open(os.path.join(dest, "meta.json"))).get("drop")


def choose_random(case, source_dir, dest, source, log, timeout):
    """The smallest seed >= 1 for which the tool's output keeps the first and the last frame; the dataset stays in dest.
    Returns (seed, rejected [(seed, reason)], exit code, drop record)."""
    rejected = []
    for seed in range(1, SEED_MAX + 1):
        code, drop = derive(source_dir, dest, ["--drop-random", case["p"], "--seed", str(seed)], log, timeout)
        if code != 0 or drop is None:
            return seed, rejected, code, None  # the tool refused: the case is an error
        removed = set(drop["removed_frame_stamps_ns"])
        reason = refuse_end_frames(removed, source)
        if reason is None:
            return seed, rejected, code, drop
        rejected.append([seed, reason])
    raise SuiteError(f"{case['name']}: no seed up to {SEED_MAX} keeps the first and the last frame")


def check_derived(case, drop, dest, source):
    """The count checks of one derived dataset against what is counted here: the problems, and the removed IMU count and the
    removed stamps (as counted here; for the random option, as the tool recorded and checked against the files)."""
    problems = []
    removed_tool = set(drop["removed_frame_stamps_ns"])
    expected = expected_removed_frames(case, source)
    if expected is not None and removed_tool != expected:
        problems.append(f"the tool removed other frames than the {len(expected)} computed here ({len(removed_tool)} removed)")
    if not removed_tool <= set(source["stamps"]):
        problems.append("the tool removed stamps that are not in the source")
    kept_files = sorted(int(f[:-4]) for f in os.listdir(os.path.join(dest, "points")) if f.endswith(".bin"))
    if kept_files != [s for s in source["stamps"] if s not in removed_tool]:
        problems.append("the point files of the derived dataset are not the source's minus the removed frames")
    reason = refuse_end_frames(removed_tool, source)
    if reason:
        problems.append(reason)
    imu_removed = 0
    if case["kind"] == "imu":
        imu_removed = count_imu_removed(source, case["start_s"], case["dur_s"])
        if imu_removed < 1:
            problems.append("no IMU sample in the window (counted here)")
        if drop["imu"]["removed"] != imu_removed:
            problems.append(f"the tool removed {drop['imu']['removed']} IMU samples, counted here {imu_removed}")
    elif drop["imu"]["removed"] != 0:
        problems.append(f"the tool removed {drop['imu']['removed']} IMU samples, none were requested")
    with open(os.path.join(dest, "imu.csv")) as handle:
        derived_lines = [line for line in handle.read().splitlines()[1:] if line.strip()]
    if len(derived_lines) != len(source["imu"]) - imu_removed:
        problems.append(f"imu.csv of the derived dataset has {len(derived_lines)} samples, expected {len(source['imu']) - imu_removed}")
    elif derived_lines != expected_imu_lines(case, source):
        problems.append("imu.csv of the derived dataset is not the source's samples (as lines) minus the window")
    if case["kind"] in ("frames", "keep", "random") and not removed_tool:
        problems.append("the frame option removed no frame")
    if case["kind"] == "imu" and removed_tool:
        problems.append("an IMU option removed frames")
    return problems, imu_removed, removed_tool


# ---------------------------------------------------------------------------------------------------------
# Reading and judging a run
# ---------------------------------------------------------------------------------------------------------

def read_frames_csv(path):
    with open(path, newline="") as handle:
        reader = csv.DictReader(handle)
        header = list(reader.fieldnames or [])
        return header, list(reader)


def inlier_numbers(rows):
    ratios = [float(r["inlier_ratio"]) for r in rows if r["result"] == "estimated"]
    if not ratios:
        return {"inlier_min": None, "inlier_p5": None, "inlier_median": None}
    return {"inlier_min": float(np.min(ratios)), "inlier_p5": float(np.percentile(ratios, 5)), "inlier_median": float(np.median(ratios))}


def state_sequence(rows):
    runs = []
    for r in rows:
        if runs and runs[-1][0] == r["state"]:
            runs[-1][1] += 1
        else:
            runs.append([r["state"], 1])
    return " -> ".join(f"{s} x{n}" for s, n in runs)


def pair_errors(traj, gt):
    """(stamps in s, translation errors in m) of the estimates that pair with a ground truth stamp within 10 ms."""
    est_t, est_p = sc.read_tum(traj)
    gt_t, gt_p = sc.read_tum(gt)
    idx = np.clip(np.searchsorted(gt_t, est_t), 1, len(gt_t) - 1)
    idx = np.where(np.abs(gt_t[idx - 1] - est_t) < np.abs(gt_t[idx] - est_t), idx - 1, idx)
    ok = np.abs(gt_t[idx] - est_t) < 0.01
    return est_t[ok], np.linalg.norm(est_p[ok] - gt_p[idx[ok]], axis=1)


def settled_after(stamps, errors, window_end_s, first_s):
    """Seconds after the window end from which the error stays below SETTLE_LIMIT_M to the end of the run, over the estimates
    at or after the window end; None when it never does."""
    keep = stamps - first_s >= window_end_s
    settled = sc.settled_at(stamps[keep], errors[keep], SETTLE_LIMIT_M)
    return None if settled is None else float(settled - first_s - window_end_s)


def check_completed(rows, expected_stamps, fed_expected, fed_baseline):
    problems = []
    got = [int(r["stamp_ns"]) for r in rows]
    if sorted(got) != expected_stamps:
        missing = len(set(expected_stamps) - set(got))
        extra = len(set(got) - set(expected_stamps))
        problems.append(f"frames.csv stamps differ from the source stamps minus the removed ones ({len(got)} rows, expected "
                        f"{len(expected_stamps)}; {missing} missing, {extra} extra)")
    fed = sum(int(r["num_imu_fed"]) for r in rows)
    if fed != fed_expected:
        problems.append(f"sum of num_imu_fed is {fed}, expected {fed_expected} (baseline {fed_baseline} minus the removed samples)")
    return problems


def check_prefix(header, rows, expected_stamps, base_header):
    problems = []
    if header != base_header:
        problems.append("frames.csv header differs from the baseline's")
    if not rows:
        return problems + ["frames.csv has no rows"]
    got = [int(r["stamp_ns"]) for r in rows]
    if got != expected_stamps[:len(got)]:
        problems.append("the stamps of frames.csv are not the leading stamps of the expected list (a prefix, in order)")
    return problems


def check_aborted(case, header, rows, source, base_header, base_rows):
    problems = check_prefix(header, rows, source["stamps"], base_header)
    if problems:
        return problems
    start, dur = Decimal(case["start_s"]), Decimal(case["dur_s"])
    t_last = Decimal(int(rows[-1]["stamp_ns"]) - source["first_ns"]) / NS
    if not (start - ABORT_BEFORE_S <= t_last <= start + dur + ABORT_AFTER_S):
        problems.append(f"the run stopped at {t_last} s, outside {start - ABORT_BEFORE_S} .. {start + dur + ABORT_AFTER_S} s")
    early = [r for r in rows if Decimal(int(r["stamp_ns"]) - source["first_ns"]) / NS <= start - ABORT_FED_S]
    if not early:
        problems.append("no row up to START - 0.5 s to compare num_imu_fed")
    for r in early:
        if r["num_imu_fed"] != base_rows[int(r["stamp_ns"])]["num_imu_fed"]:
            problems.append(f"num_imu_fed differs from the baseline at stamp {r['stamp_ns']}")
            break
    return problems


def read_summary(run):
    path = os.path.join(run, "summary.json")
    return json.load(open(path)) if os.path.isfile(path) else None


def judge(case, rc, run, source, base, removed_stamps, imu_removed, gt, ctx):
    """Fills the outcome, status-relevant fields and the problems of one case from its run directory. base = the baseline's
    {header, rows (by stamp), fed_sum}."""
    record = {"replay_exit": rc, "outcome": "error", "problems": [], "rows": None, "t_last_s": None, "resets": None,
              "eval_exit": None, "ate_trans_max_m": None, "ate_rot_max_deg": None, "settled_after_end_s": None,
              "inlier_min": None, "inlier_p5": None, "inlier_median": None, "states": None}
    problems = record["problems"]
    if rc is None:
        problems.append("timeout")
        return record
    frames_path = os.path.join(run, "frames.csv")
    header, rows = read_frames_csv(frames_path) if os.path.isfile(frames_path) else ([], [])
    record["rows"] = len(rows)
    if rows:
        record["t_last_s"] = (int(rows[-1]["stamp_ns"]) - source["first_ns"]) / NS
        record.update(inlier_numbers(rows))
        record["states"] = state_sequence(rows)
    summary = read_summary(run)
    if summary is not None:
        record["resets"] = summary.get("imu_gap_resets")
    expected = [s for s in source["stamps"] if s not in removed_stamps]
    if rc == 3:
        if case["kind"] == "imu":
            problems += check_aborted(case, header, rows, source, base["header"], base["rows"])
        else:
            problems.append("exit 3 in a case without an IMU drop")
        record["outcome"] = "aborted"
        return record
    if rc not in (0, 1):
        problems.append(f"exit code {rc}")
        return record
    if rc == 1 and rows and rows[-1]["state"] == "LOST":
        problems += check_prefix(header, rows, expected, base["header"])
        problems.append("the run ended LOST (neither completed nor aborted)")
        record["outcome"] = "lost"
    else:
        problems += check_completed(rows, expected, base["fed_sum"] - imu_removed, base["fed_sum"])
        if header != base["header"]:
            problems.append("frames.csv header differs from the baseline's")
        if summary is None:
            problems.append("summary.json is missing")
    traj = os.path.join(run, "traj_localization.txt")
    if os.path.isfile(traj) and os.path.getsize(traj) > 0:
        record["eval_exit"] = sc.evaluate(traj, frames_path, gt, run, ctx, rc != 0)
        report = os.path.join(run, "eval.json")
        if os.path.isfile(report):
            errors = json.load(open(report))["errors"]
            record["ate_trans_max_m"] = errors["ate_trans_m"]["max"]
            record["ate_rot_max_deg"] = errors["ate_rot_deg"]["max"]
        if case["kind"] == "imu":
            stamps, errs = pair_errors(traj, gt)
            end = Decimal(case["start_s"]) + Decimal(case["dur_s"])
            record["settled_after_end_s"] = settled_after(stamps, errs, float(end), source["first_ns"] / NS) if len(stamps) else None
            if case["place"] == "ramp":  # the speed changes in the gap: the error of the first estimate after it (the yard only)
                after = errs[stamps - source["first_ns"] / NS >= float(end)]
                record["error_after_end_m"] = float(after[0]) if len(after) else None
    if problems:
        return record
    if record["outcome"] != "lost":
        if rc == 0:
            if record["eval_exit"] == 0 and record["ate_trans_max_m"] is not None:
                record["outcome"] = "pass"
            elif record["eval_exit"] == 1 and record["ate_trans_max_m"] is not None:
                record["outcome"] = "inaccurate"
            else:
                problems.append("evaluate.py gave no result")
        else:
            record["outcome"] = "low_tracking"
    return record


def pin_results(case, record):
    """{pin: "pass" | "fail" | "error"}. A run that did not stop the way a pin says (exit 3 where the pin needs a completed
    run, or the reverse) fails it, even when its other checks have problems. Otherwise an error never passes a pin."""
    rc = record["replay_exit"]
    if record["outcome"] == "lost":  # explicit: a run that lost its pose satisfies no pin, whatever its exit code or summary
        return {pin: "fail" for pin in case["pins"]}
    out = {}
    for pin in case["pins"]:
        if pin == PIN_EXIT3:
            wrong_exit = rc in (0, 1)
        elif pin == PIN_EXIT0:
            wrong_exit = rc == 3
        else:
            wrong_exit = rc == 3 or (pin == PIN_EVAL and rc == 1)
        if wrong_exit:
            out[pin] = "fail"
        elif record["problems"]:
            out[pin] = "error"
        elif pin == PIN_EXIT3:
            out[pin] = "pass" if rc == 3 else "fail"
        elif pin == PIN_EXIT0:
            out[pin] = "pass" if rc == 0 else "fail"
        elif pin == PIN_RESETS0:
            out[pin] = "pass" if record["resets"] == 0 else "fail"
        elif pin == PIN_RESETS1:
            out[pin] = "pass" if record["resets"] == 1 else "fail"
        elif pin == PIN_SETTLE:
            out[pin] = "pass" if record["settled_after_end_s"] is not None and record["settled_after_end_s"] <= SETTLE_WITHIN_S else "fail"
        elif pin == PIN_EVAL:
            out[pin] = "pass" if rc == 0 and record["outcome"] == "pass" else "fail"
        else:
            raise ValueError(pin)
    return out


def case_status(case, record, pins):
    if record["outcome"] == "lost":  # neither completed nor aborted: error, also when a pin fails (the pins are shown as fail)
        return "error"
    if any(v == "fail" for v in pins.values()):
        return "fail"
    if record["problems"] or any(v == "error" for v in pins.values()):
        return "error"
    return "pass" if pins else "recorded"


# ---------------------------------------------------------------------------------------------------------
# The control and the baseline
# ---------------------------------------------------------------------------------------------------------

def compare_control(base_run, control_run, source_dir, control_data):
    """The five items of the nothing-drop control: a list of differences, empty when all hold."""
    diffs = [f"run: {d}" for d in sc.compare_runs(base_run, control_run)]
    files = sc.compare_trees(source_dir, control_data)
    if files != ["meta.json"]:
        diffs.append(f"dataset: files that differ or exist on one side only: {files}")
    meta_a = json.load(open(os.path.join(source_dir, "meta.json")))
    meta_b = json.load(open(os.path.join(control_data, "meta.json")))
    drop = meta_b.pop("drop", None)
    if meta_a != meta_b:
        diffs.append("dataset: meta.json differs beyond the drop record")
    if drop is None or drop["frames"]["removed"] != 0 or drop["imu"]["removed"] != 0:
        diffs.append(f"dataset: the drop record does not say 0 frames and 0 samples removed: {drop and (drop['frames'], drop['imu'])}")
    return diffs


def replay(ctx, data, name, on_imu_gap, init_pose):
    """Replay one dataset (one-thread config, the recording's map); returns (exit code or None, wall seconds)."""
    run = os.path.join(ctx["out"], "runs", name)
    shutil.rmtree(run, ignore_errors=True)
    os.makedirs(os.path.dirname(run), exist_ok=True)
    cmd = [ctx["replay"], "--data", data, "--config", ctx["config"], "--map", ctx["map"], "--out", run,
           "--init-pose", *(f"{v:.17g}" for v in init_pose), "--on-imu-gap", on_imu_gap]
    began = time.monotonic()
    rc = rr.run_logged(cmd, run + ".log", ctx["timeout"])
    return rc, time.monotonic() - began


def baseline(ctx, source, init_pose):
    """base_a and base_b: the original dataset twice. Returns the baseline numbers; raises SuiteError when a replay has no
    result, the two differ (scenarios.compare_runs), or base_a is not quiet (below 0.05 m) from 3 s on."""
    walls = {}
    for name in ("base_a", "base_b"):
        rc, walls[name] = replay(ctx, ctx["data"], name, "reset", init_pose)
        if rc != 0:
            raise SuiteError(f"{name}: replay exit {rc}")
    run_a, run_b = (os.path.join(ctx["out"], "runs", n) for n in ("base_a", "base_b"))
    diffs = sc.compare_runs(run_a, run_b)
    if diffs:
        raise SuiteError("baseline not deterministic: " + "; ".join(diffs))
    gt = os.path.join(ctx["data"], "traj_gt.txt")
    frames = os.path.join(run_a, "frames.csv")
    eval_exit = sc.evaluate(os.path.join(run_a, "traj_localization.txt"), frames, gt, run_a, ctx, False)
    header, rows = read_frames_csv(frames)
    if [int(r["stamp_ns"]) for r in rows] != source["stamps"]:
        raise SuiteError("base_a: the stamps of frames.csv are not the stamps of the dataset")
    stamps, errors = pair_errors(os.path.join(run_a, "traj_localization.txt"), gt)
    late = errors[stamps - source["first_ns"] / NS >= BASELINE_QUIET_FROM_S]
    if eval_exit != 0 or not len(late) or not float(late.max()) < SETTLE_LIMIT_M:  # `not (max < limit)`: a NaN must not pass
        raise SuiteError(f"baseline: base_a is not below {SETTLE_LIMIT_M} m from {BASELINE_QUIET_FROM_S} s on "
                         f"(evaluate exit {eval_exit}, max {None if not len(late) else float(late.max()):.4f} m)")
    return {"header": header, "rows": {int(r["stamp_ns"]): r for r in rows}, "fed_sum": sum(int(r["num_imu_fed"]) for r in rows),
            "late_max_m": float(late.max()), "wall_s": walls, "frames": len(rows), **inlier_numbers(rows),
            "states": state_sequence(rows), "resets": read_summary(run_a).get("imu_gap_resets")}


# ---------------------------------------------------------------------------------------------------------
# Report
# ---------------------------------------------------------------------------------------------------------

def fmt(value, digits=3):
    return "-" if value is None else f"{value:.{digits}f}"


def render_markdown(report):
    lines = ["# Scenarios: drops", "",
             f"Recording dataset sha256 `{report['dataset_sha256']}`, map `{report['map_sha256']}`, config "
             f"`{report['config_sha256']}`, one-thread config `{report['threads']['config_sha256']}`. Machine {report['machine']}.", ""]
    lines += [f"FAIL: {f}" for f in report["failures"]] + ([""] if report["failures"] else [])
    base = report["baseline"]
    lines += [f"Baseline (base_a = base_b): {base['frames']} frames, below {SETTLE_LIMIT_M} m from {BASELINE_QUIET_FROM_S:g} s on "
              f"(max {fmt(base['late_max_m'], 4)} m), sum of num_imu_fed {base['fed_sum']}, replay wall {fmt(base['wall_s']['base_a'], 1)} s "
              f"and {fmt(base['wall_s']['base_b'], 1)} s.", "",
              "| Case | Status | Outcome | Exit | Resets | Rows | Last stamp [s] | ATE max [m] | Settled after end [s] | Inlier min / p5 / median | Pins |",
              "|---|---|---|---|---|---|---|---|---|---|---|"]
    for r in report["results"]:
        pins = ", ".join(f"{k} {v}" for k, v in r["pins"].items()) or "-"
        problems = ("; ".join(r["problems"])) if r["problems"] else ""
        lines.append(f"| {r['name']} | {r['status']} | {r['outcome']} | {r['replay_exit']} | {r['resets']} | {r['rows']} "
                     f"| {fmt(r['t_last_s'], 1)} | {fmt(r['ate_trans_max_m'], 4)} | {fmt(r['settled_after_end_s'], 1)} "
                     f"| {fmt(r['inlier_min'])} / {fmt(r['inlier_p5'])} / {fmt(r['inlier_median'])} | {pins} {problems} |")
    return "\n".join(lines) + "\n"


# ---------------------------------------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------------------------------------

def run_case(case, ctx, source, base, init_pose):
    """Replay one derived case and judge it; returns the record."""
    record = {k: v for k, v in case.items() if k not in ("removed_stamps", "derive_problems", "drop")}
    record["removed_frames"] = len(case["removed_stamps"])
    if case.get("drop"):
        record["drop"] = {k: v for k, v in case["drop"].items() if k != "removed_frame_stamps_ns"}
    data = os.path.join(ctx["out"], "data", case["name"])
    record["pins"] = {}
    if case.get("derive_problems"):
        record.update(replay_exit=None, outcome="error", problems=list(case["derive_problems"]), rows=None, t_last_s=None,
                      resets=None, eval_exit=None, ate_trans_max_m=None, ate_rot_max_deg=None, settled_after_end_s=None,
                      inlier_min=None, inlier_p5=None, inlier_median=None, states=None, wall_s=None)
        record["pins"] = pin_results(case, record)
        record["status"] = case_status(case, record, record["pins"])
        return record
    try:
        rc, wall = replay(ctx, data, case["name"], case["on_imu_gap"], init_pose)
        record.update(judge(case, rc, os.path.join(ctx["out"], "runs", case["name"]), source, base, set(case["removed_stamps"]),
                            case["imu_removed_counted"], os.path.join(ctx["data"], "traj_gt.txt"), ctx))
        record["wall_s"] = wall
    except Exception as error:  # noqa: BLE001 - one broken case must not lose the others
        record.update(replay_exit=None, outcome="error", problems=[f"{type(error).__name__}: {error}"], wall_s=None)
        for key in ("rows", "t_last_s", "resets", "eval_exit", "ate_trans_max_m", "ate_rot_max_deg", "settled_after_end_s",
                    "inlier_min", "inlier_p5", "inlier_median", "states"):
            record.setdefault(key, None)
    record["pins"] = pin_results(case, record)
    record["status"] = case_status(case, record, record["pins"])
    return record


def prepare_case(case, ctx, source, timeout):
    """Derive the dataset of one case and run the count checks that need no replay; returns the case with the removed stamps,
    the counted IMU samples and the derive problems."""
    case = dict(case)
    dest = os.path.join(ctx["out"], "data", case["name"])
    log = os.path.join(ctx["out"], "data", case["name"] + ".derive.log")
    problems = []
    if case["kind"] == "random":
        seed, rejected, code, drop = choose_random(case, ctx["data"], dest, source, log, timeout)
        case.update(seed=seed, seeds_rejected=rejected, tool_args=["--drop-random", case["p"], "--seed", str(seed)])
    else:
        expected = expected_removed_frames(case, source)
        if expected:
            reason = refuse_end_frames(expected, source)
            if reason:
                raise SuiteError(f"{case['name']}: {reason} (case definition refused)")
        code, drop = derive(ctx["data"], dest, case["tool_args"], log, timeout)
    if drop is None:
        tail = open(log, errors="replace").read().strip().splitlines()[-1:] if os.path.isfile(log) else []
        problems.append(f"replay_drop.py exit {code}: {' '.join(tail)}")
        case.update(removed_stamps=[], imu_removed_counted=0, drop=None)
    elif case["kind"] == "control":
        case.update(removed_stamps=[], imu_removed_counted=0, drop=drop)
    else:
        problems, imu_removed, removed = check_derived(case, drop, dest, source)
        case.update(removed_stamps=sorted(removed), imu_removed_counted=imu_removed, drop=drop)
    case["derive_problems"] = problems
    return case


def run(args):
    """The suite, called by scenarios.main for `drops`. Exit codes as scenarios.py."""
    rec = args.recording
    try:
        out = os.path.join(rec, "scenarios", "drops")
        for path in (".sim_eval_out", "dataset/meta.json", "dataset/traj_gt.txt", "dataset/points", "dataset/imu.csv", "map", "config"):
            if not os.path.exists(os.path.join(rec, path)):
                raise SuiteError(f"{rec}/{path} is missing (a finished scripts/sim_eval.sh output is needed)")
            if path == ".sim_eval_out":  # a recording of ours: from here on an exit 2 never leaves the results of an earlier run
                shutil.rmtree(out, ignore_errors=True)
                os.makedirs(out)
        replay_bin = os.path.join(args.build_dir, "tools", "glim_localization_replay")
        if not os.access(replay_bin, os.X_OK):
            raise SuiteError(f"{replay_bin} is not built (run scripts/build_core.sh first)")
        if not os.path.isfile(DROP_TOOL):
            raise SuiteError(f"{DROP_TOOL} is missing")
        data = os.path.join(rec, "dataset")
        source = load_source(data)
        last_rel = Decimal(source["last_ns"] - source["first_ns"]) / NS
        profile_name, profile = choose_profile(os.path.join(data, "traj_gt.txt"))
        offset, places, guard = measure_places(os.path.join(data, "traj_gt.txt"), source["first_ns"], profile)
        cases = make_cases(places, text(last_rel), profile)
        ctx = {"out": out, "replay": replay_bin, "data": data, "map": os.path.join(rec, "map"), "config": os.path.join(out, "config"),
               "stamps_ns": source["stamps"], "timeout": args.timeout}
        thread_keys = sc.one_thread_config(os.path.join(rec, "config"), ctx["config"])
        prepared = []
        with concurrent.futures.ThreadPoolExecutor(max_workers=args.jobs) as pool:
            random_cases = [c for c in cases if c["kind"] == "random"]
            others = [c for c in cases if c["kind"] != "random"]
            prepared = list(pool.map(lambda c: prepare_case(c, ctx, source, args.timeout), others))
        prepared += [prepare_case(c, ctx, source, args.timeout) for c in random_cases]  # seeds: before any replay
        order = {c["name"]: i for i, c in enumerate(cases)}
        prepared.sort(key=lambda c: order[c["name"]])
    except (SuiteError, RuntimeError, ValueError, OSError) as error:
        sys.stderr.write(f"error: {error}\n")
        return 2

    init_pose = [*sc.first_gt_pose(data)[0], *sc.first_gt_pose(data)[1]]
    try:
        base = baseline(ctx, source, init_pose)
    except (SuiteError, OSError, ValueError) as error:
        sys.stderr.write(f"error: {error}\n")
        return 1

    control = next(c for c in prepared if c["kind"] == "control")
    with concurrent.futures.ThreadPoolExecutor(max_workers=args.jobs) as pool:
        records = list(pool.map(lambda c: run_case(c, ctx, source, base, init_pose), prepared))

    failures = []
    control_diffs = None
    control_record = next(r for r in records if r["kind"] == "control")
    if control_record["problems"]:
        control_record["status"] = "error"
    else:
        try:
            control_diffs = compare_control(os.path.join(out, "runs", "base_a"), os.path.join(out, "runs", "control_nothing"), data,
                                            os.path.join(out, "data", "control_nothing"))
        except (OSError, ValueError, KeyError) as error:
            control_diffs = [f"comparison failed: {error}"]
        control_record["status"] = "fail" if control_diffs else "pass"
        control_record["control_diffs"] = control_diffs
    for r in records:
        print(f"{r['name']}: {r['status']}; {r['outcome']}, exit {r['replay_exit']}, resets {r['resets']}, rows {r['rows']}, "
              f"ATE max {fmt(r['ate_trans_max_m'], 4)} m, wall {fmt(r.get('wall_s'), 1)} s"
              + ("; " + "; ".join(r["problems"]) if r["problems"] else ""))
        if r["status"] in ("error", "fail"):
            what = r["problems"] or [f"{k} {v}" for k, v in r["pins"].items() if v != "pass"] or r.get("control_diffs") or ["control"]
            failures.append(f"{r['name']}: {r['status']}: {'; '.join(what)}")

    report = {
        "suite": "drops", "machine": platform.machine(), "dataset_sha256": sc.tree_sha256(data),
        "map_sha256": sc.tree_sha256(os.path.join(rec, "map")), "config_sha256": sc.tree_sha256(os.path.join(rec, "config")),
        "criteria": {"end_s": None, "settle_s": sc.SETTLE_S, "max_trans_m": sc.MAX_TRANS_M, "max_rot_deg": sc.MAX_ROT_DEG,
                     "settle_limit_m": SETTLE_LIMIT_M, "settle_within_s": SETTLE_WITHIN_S,
                     "baseline_quiet_from_s": BASELINE_QUIET_FROM_S, "min_start_s": str(MIN_START_S),
                     "tail_margin_s": str(TAIL_MARGIN_S), "abort_before_s": str(ABORT_BEFORE_S), "abort_after_s": str(ABORT_AFTER_S),
                     "abort_fed_s": str(ABORT_FED_S), "yaw_peak_guard_s": GUARD_YAW_PEAK_S,
                     "seed_rule": "smallest integer seed >= 1 for which the tool's output keeps the first and the last frame"},
        "timeout_s": args.timeout, "replay_sha256": sc.file_sha256(replay_bin), "drop_tool_sha256": sc.file_sha256(DROP_TOOL),
        "code_commit": os.environ.get("SIM_SCENARIOS_COMMIT") or sc.code_commit(),
        "code_dirty": os.environ.get("SIM_SCENARIOS_DIRTY"), "code_base": os.environ.get("SIM_SCENARIOS_BASE"),
        "core_tree": os.environ.get("SIM_SCENARIOS_CORE_TREE"), "image_id": os.environ.get("SIM_SCENARIOS_IMAGE"),
        "threads": {"rewritten": thread_keys, "config_sha256": sc.tree_sha256(ctx["config"])},
        "places": {"segment_to_first_frame_offset_s": str(offset), "since_first_frame_s": {k: str(v) for k, v in places.items()},
                   "yaw_rate_guard": guard, **({} if profile_name == ROOM else {"profile": profile_name})},
        "source": {"frames": len(source["stamps"]), "imu_samples": len(source["imu"]), "first_stamp_ns": source["first_ns"],
                   "last_stamp_ns": source["last_ns"]},
        "baseline": {k: v for k, v in base.items() if k != "rows"},
        "results": records,
        "failures": failures,
    }
    with open(os.path.join(out, "results.json"), "w") as handle:
        json.dump(report, handle, indent=2, default=str)
        handle.write("\n")
    markdown = render_markdown(report)
    with open(os.path.join(out, "results.md"), "w") as handle:
        handle.write(markdown)
    print(markdown)
    if failures:
        for failure in failures:
            sys.stderr.write(f"FAIL: {failure}\n")
        return 1
    print("PASS: scenarios drops")
    return 0
