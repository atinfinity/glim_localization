"""Tests of sim/scripts/drops.py with no data: the places, the cases, the count checks, the pins and the comparison of the nothing-drop
control as pure functions, and the whole suite against a fake replay tool on a synthetic recording (the real scripts/replay_drop.py
derives the datasets and the real scripts/evaluate.py judges the runs)."""
import json
import math
import os
import random
import shutil
import stat
import struct
import sys
import textwrap
import xml.etree.ElementTree as ET
from decimal import Decimal

import numpy as np
import pytest

REPO = os.path.join(os.path.dirname(__file__), "..", "..")
sys.path.insert(0, os.path.join(REPO, "sim", "scripts"))
import drops  # noqa: E402
import scenarios  # noqa: E402

TOOL = os.path.join(REPO, "scripts", "replay_drop.py")
FRAME_PERIOD_NS = 100_000_000
FRAMES = 301  # 30 s at 10 Hz; (FRAMES - 1) divisible by 2 and 3, so keep_2 and keep_3 keep the last frame
IMU_PERIOD_NS = 5_000_000  # 200 Hz on the 5 ms grid: window ends fall on samples, so a closed window is visible
SEGMENTS = (  # duration, v0, v1, yaw shape (sim/worlds/sim_eval_room.sdf)
    (2, 0, 0, None), (2, 0, 1, None), (10, 1, 1, ("sine", 0.3, 2)), (5, 1, 1, ("bump", 0.6283185, 1)), (6, 1, 1, None),
    (5, 1, 1, ("bump", 0.6283185, 1)), (7, 1, 1, ("sine", 0.3, 1)), (5, 1, 1, ("bump", 0.6283185, 1)), (4, 1, 1, None),
)


def sdf_segments(world):
    """The <segment> list of sim/worlds/<world>.sdf as (duration, v0, v1, yaw shape) of SEGMENTS."""
    root = ET.parse(os.path.join(REPO, "sim", "worlds", f"{world}.sdf")).getroot()
    return [(float(e.get("duration")), float(e.get("v0")), float(e.get("v1")),
             (e.get("w"), float(e.get("w_amp")), float(e.get("w_cycles", 1))) if e.get("w") else None) for e in root.iter("segment")]


def gt_rows(motion_start=0.0, until=31.0, bump_shift=0.0, segments=SEGMENTS, origin=3.0):
    """Ground truth at 100 Hz in the scripted profile; the motion starts motion_start s after the first stamp."""
    dt = 0.001
    n = int(round(until / dt)) + 1
    t = np.arange(n) * dt
    speed = np.zeros(n)
    rate = np.zeros(n)
    seg_t = t - motion_start
    start = 0.0
    for duration, v0, v1, shape in segments:
        inside = (seg_t >= start) & (seg_t < start + duration)
        s = np.clip((seg_t - start) / duration, 0, 1)
        speed[inside] = (v0 + (v1 - v0) * (1 - np.cos(np.pi * s)) / 2)[inside]
        if shape:
            if shape[0] == "sine":
                w = shape[1] * np.sin(2 * np.pi * shape[2] * s)
            else:
                s2 = np.clip((seg_t - start - bump_shift) / duration, 0, 1)
                w = shape[1] * (1 - np.cos(2 * np.pi * s2)) / 2
            rate[inside] = w[inside]
        start += duration
    speed[seg_t >= start] = segments[-1][2]
    yaw = np.cumsum(rate) * dt
    x = origin + np.cumsum(speed * np.cos(yaw)) * dt
    y = origin + np.cumsum(speed * np.sin(yaw)) * dt
    keep = np.arange(0, n, 10)
    return [(float(t[i]), float(x[i]), float(y[i]), 1.0, float(yaw[i])) for i in keep]


def write_gt(path, rows):
    with open(path, "w") as handle:
        handle.write("# timestamp tx ty tz qx qy qz qw\n")
        for t, x, y, z, yaw in rows:
            handle.write(f"{t:.9f} {x:.9f} {y:.9f} {z:.9f} 0 0 {math.sin(yaw / 2):.9f} {math.cos(yaw / 2):.9f}\n")


def cloud(stamp):
    return struct.pack("<4sIqIIII", b"GLRP", 1, stamp, 1, 3, 20, 0) + bytes(20)


def write_dataset(root, motion_start=0.0, bump_shift=0.0, frames=FRAMES, **world):
    (root / "points").mkdir(parents=True)
    for k in range(frames):
        stamp = k * FRAME_PERIOD_NS
        (root / "points" / f"{stamp:019d}.bin").write_bytes(cloud(stamp))
    last = (frames - 1) * FRAME_PERIOD_NS
    rows = ["stamp_ns,acc_x,acc_y,acc_z,gyro_x,gyro_y,gyro_z"]
    rows += [f"{s},0.1,0.2,9.8,0.001,0.002,0.003" for s in range(0, last + 1, IMU_PERIOD_NS)]
    (root / "imu.csv").write_text("\n".join(rows) + "\n")
    write_gt(root / "traj_gt.txt", gt_rows(motion_start, (frames - 1) / 10.0, bump_shift, **world))
    (root / "meta.json").write_text(json.dumps({
        "format": "glim_localization_replay", "version": 1, "stamp_definition": "first_point", "per_point_time": False,
        "num_frames": frames, "num_imu": len(rows) - 1, "conversion": {"bag": "bag"}}, indent=2) + "\n")


FAKE_REPLAY = textwrap.dedent('''\
    #!{python}
    """A stand-in for glim_localization_replay: the ground truth plus 1 mm, the IMU gap rules of the real one in short."""
    import json, os, re, sys, time
    argv = sys.argv[1:]
    opt = {{a: argv[i + 1] for i, a in enumerate(argv) if a.startswith("--") and i + 1 < len(argv)}}
    data, out, config, mode = opt["--data"], opt["--out"], opt["--config"], opt["--on-imu-gap"]
    name = os.path.basename(out)
    env = lambda key: name in os.environ.get(key, "").split(",")
    for fname in os.listdir(config):
        if fname.endswith(".json"):
            for value in re.findall(r'num_threads"\\s*:\\s*(-?\\d+)', open(os.path.join(config, fname)).read()):
                if value != "1":
                    sys.exit(2)  # the suite must hand over the one-thread config
    stamps = sorted(int(f[:-4]) for f in os.listdir(os.path.join(data, "points")))
    imu = [int(l.split(",")[0]) for l in open(os.path.join(data, "imu.csv")).read().splitlines()[1:]]
    gt = {{}}
    for l in open(os.path.join(data, "traj_gt.txt")):
        if l.strip() and not l.startswith("#"):
            f = l.split()
            gt[round(float(f[0]) * 1e9)] = f
    if not os.path.isfile(os.path.join(opt["--map"], "map.pcd")):
        sys.exit(2)  # the recording's map
    first = next(iter(sorted(gt.items())))[1]
    given = [float(v) for v in argv[argv.index("--init-pose") + 1:argv.index("--init-pose") + 8]]
    if any(abs(a - float(b)) > 1e-6 for a, b in zip(given, first[1:8])):
        sys.exit(2)  # the exact first pose of the ground truth
    os.makedirs(out)

    def gap_in(lo, hi):
        inside = [s for s in imu if lo <= s <= hi]
        before = [s for s in imu if s < lo]
        pts = ([before[-1]] if before else []) + inside
        return max((b - a for a, b in zip(pts, pts[1:])), default=0) / 1e9

    rows, resets, last_pose, fed_upto, episode = [], 0, None, -1, False
    columns = "stamp_ns,result,frame_id,state,reset_count,num_points_raw,num_points_preprocessed,num_imu_fed,t_load_ms,t_preprocess_ms,t_odometry_ms,inlier_ratio,residual,num_map_factors"
    estimated = 0
    aborted = False
    for k, t in enumerate(stamps):
        if env("FAKE_LOST") and estimated == int(os.environ.get("FAKE_LOST_AT", "30")):
            rows.append((t, "estimated", "LOST", resets, 0, 0.1))
            break
        if last_pose is None:
            if k == 0:
                rows.append((t, "skipped_no_imu", "INITIALIZING", resets, 0, 0.0))
                continue
        else:
            if not env("FAKE_NO_GAP_RULE"):
                lo = last_pose if not episode else t - 150_000_000
                gap = gap_in(lo, t)
                if gap > 0.05:
                    if mode == "reset" and gap <= 0.5:
                        episode = True
                        rows.append((t, "skipped_imu_gap", "TRACKING", resets, 0, 0.0))
                        continue
                    aborted = True
                    break
        if episode:
            episode = False
            resets += 1
        fed = len([s for s in imu if fed_upto < s <= t])
        fed_upto = t
        last_pose = t
        estimated += 1
        state = "INITIALIZING" if estimated <= 4 else "TRACKING"
        rows.append((t, "estimated", state, resets, fed, 0.9 + 0.00001 * k))
    if env("FAKE_DROP_ROW") and len(rows) > 5:
        del rows[3]
    nondet = env("FAKE_NONDET")
    with open(os.path.join(out, "frames.csv"), "w") as f:
        f.write(columns + "\\n")
        for (t, result, state, rc, fed, ratio) in rows:
            ratio_text = f"{{ratio:.6f}}" + ("1" if nondet else "")
            f.write(f"{{t}},{{result}},{{k}},{{state}},{{rc}},100,90,{{fed}},{{time.time() % 1:.3f}},{{time.time() % 1:.3f}},{{time.time() % 1:.3f}},{{ratio_text}},0.1,5\\n".replace("{{k}}", "0"))
    bad_after = env("FAKE_BAD_ERROR")
    seen_reset = False
    with open(os.path.join(out, "traj_localization.txt"), "w") as f:
        for (t, result, state, rc, fed, ratio) in rows:
            if result != "estimated" or t not in gt:
                continue
            g = gt[t]
            error = 0.001 + (1.0 if bad_after and rc >= 1 else 0.0) + (0.07 if env("FAKE_QUIET_ERROR") else 0.0) + (t / 1e13 if env("FAKE_STAMP_ERROR") else 0.0)
            f.write(" ".join([g[0], f"{{float(g[1]) + error:.9f}}", *g[2:]]) + "\\n")
    if aborted:
        sys.exit(3)
    lost = env("FAKE_LOST") and rows and rows[-1][2] == "LOST"
    if lost and not env("FAKE_LOST_SUMMARY"):
        sys.exit(1)  # like the real tool: no summary.json when the localizer is lost
    if env("FAKE_EXIT_1"):
        sys.exit(1)
    json.dump({{"num_frames": len(rows), "imu_gap_resets": resets + (1 if env("FAKE_EXTRA_RESET") else 0), "tracking_ratio": 1.0,
               "min_tracking_ratio": 0.9, "map_load_seconds": time.time() % 1, "wall_seconds": time.time() % 1}},
              open(os.path.join(out, "summary.json"), "w"))
    if lost:
        sys.exit(1)
''')


def write_recording(tmp_path, motion_start=0.0, bump_shift=0.0, **world):
    rec = tmp_path / "rec"
    write_dataset(rec / "dataset", motion_start, bump_shift, **world)
    (rec / "map").mkdir()
    (rec / "map" / "map.pcd").write_text("map\n")
    (rec / "config").mkdir()
    (rec / ".sim_eval_out").write_text("marker\n")
    (rec / "config" / "config_odometry_localization_cpu.json").write_text(
        '{\n  "odometry_estimation": {\n    "init_yaw_search_num_threads": 0,\n    "num_threads": 2\n  }\n}\n')
    (rec / "config" / "config_preprocess.json").write_text('{\n  "preprocess": {\n    "num_threads": 2\n  }\n}\n')
    build = tmp_path / "build"
    (build / "tools").mkdir(parents=True)
    path = build / "tools" / "glim_localization_replay"
    path.write_text(FAKE_REPLAY.format(python=sys.executable))
    path.chmod(path.stat().st_mode | stat.S_IXUSR)
    return rec, build


@pytest.fixture(scope="module")
def recording(tmp_path_factory):
    return write_recording(tmp_path_factory.mktemp("good"))


@pytest.fixture
def suite_env(monkeypatch):
    for key in ("FAKE_LOST", "FAKE_NONDET", "FAKE_NO_GAP_RULE", "FAKE_DROP_ROW", "FAKE_BAD_ERROR", "FAKE_EXTRA_RESET", "FAKE_QUIET_ERROR", "FAKE_LOST_SUMMARY", "FAKE_EXIT_1", "FAKE_LOST_AT"):
        monkeypatch.delenv(key, raising=False)
    monkeypatch.setenv("SIM_SCENARIOS_COMMIT", "feedbeef")
    monkeypatch.setenv("SIM_SCENARIOS_DIRTY", "no")
    return monkeypatch


def run_suite(rec, build, jobs=2):
    return scenarios.main([str(rec), "drops", "--build-dir", str(build), "--jobs", str(jobs), "--timeout", "120"])


def load_report(rec):
    return json.load(open(rec / "scenarios" / "drops" / "results.json"))


def only(monkeypatch, *names):
    """Run the suite on a subset of the cases (a mutation test needs the one case it is about)."""
    original = drops.make_cases
    monkeypatch.setattr(drops, "make_cases", lambda places, last, profile=None: [c for c in original(places, last, profile) if c["name"] in names])


def by_name(report):
    return {r["name"]: r for r in report["results"]}


# --- places ---------------------------------------------------------------------------------------------------------

@pytest.mark.parametrize("motion_start", [0.0, 0.5, 0.25])
def test_the_motion_start_is_measured_from_the_ground_truth(tmp_path, motion_start):
    write_gt(tmp_path / "gt.txt", gt_rows(motion_start))
    offset, places, guard = drops.measure_places(str(tmp_path / "gt.txt"), 0)
    shift = Decimal(f"{motion_start:.3f}")
    assert offset == Decimal("0.001") - shift  # the pose is 0.5 m from the start 1 ms after the cosine ramp's 0.5 m point
    assert places["slalom"] == Decimal("8.999") + shift and places["turn"] == Decimal("16.499") + shift
    assert places["hold"] == Decimal("1.0") and places["t20"] == Decimal("20.0")
    assert guard["yaw_rate_peak_s"] == pytest.approx(float(places["turn"]), abs=0.02)


def test_a_first_frame_later_than_the_motion_start_moves_the_places_earlier(tmp_path):
    write_gt(tmp_path / "gt.txt", gt_rows(0.0))
    offset, places, _ = drops.measure_places(str(tmp_path / "gt.txt"), 100_000_000)  # the first frame is 0.1 s into the motion
    assert offset == Decimal("0.101")
    assert places["slalom"] == Decimal("8.899") and places["turn"] == Decimal("16.399")
    assert places["hold"] == Decimal("1.0") and places["t20"] == Decimal("20.0")  # since the first frame, not segment times


def test_a_turn_that_is_not_where_the_segment_list_says_fails_the_guard(tmp_path):
    write_gt(tmp_path / "gt.txt", gt_rows(0.0, bump_shift=0.4))
    with pytest.raises(drops.SuiteError, match="yaw rate"):
        drops.measure_places(str(tmp_path / "gt.txt"), 0)


def test_a_ground_truth_that_moves_in_the_hold_or_not_at_all_is_refused(tmp_path):
    rows = gt_rows(0.0)
    moving = [(t, x + 0.2 * t, y, z, yaw) for t, x, y, z, yaw in rows]  # drifts during the hold
    write_gt(tmp_path / "moving.txt", moving)
    with pytest.raises(drops.SuiteError):
        drops.measure_places(str(tmp_path / "moving.txt"), 0)
    write_gt(tmp_path / "still.txt", [(t, 3.0, 3.0, 1.0, 0.0) for t, *_ in rows])
    with pytest.raises(drops.SuiteError, match="never moves"):
        drops.measure_places(str(tmp_path / "still.txt"), 0)


# --- cases ----------------------------------------------------------------------------------------------------------

PLACES = {"hold": Decimal("1.0"), "slalom": Decimal("8.999"), "turn": Decimal("16.499"), "t20": Decimal("20.0")}


def test_the_cases_are_the_designed_set():
    cases = drops.make_cases(PLACES, "60.0")
    names = [c["name"] for c in cases]
    assert len(names) == len(set(names)) == 38
    assert names[0] == "control_nothing"
    assert sum(c["name"].startswith("imu_") for c in cases) == 24
    assert [n for n in names if n.startswith(("abort", "frames", "keep", "random"))] == [
        "abort_t20_0p3", *[f"frames_{p}_{n}" for p in ("slalom", "turn") for n in (1, 5, 10, 30)], "keep_2", "keep_3", "random_p10",
        "random_p30"]
    by = {c["name"]: c for c in cases}
    assert by["imu_hold_0p3"]["tool_args"] == ["--drop-imu", "1.0:0.3"]
    assert by["imu_t20_2p0"]["tool_args"] == ["--drop-imu", "20.0:2.0"]
    assert by["imu_slalom_0p45"]["tool_args"] == ["--drop-imu", "8.774:0.45"]  # centred: 8.999 - 0.225
    assert by["imu_turn_2p0"]["tool_args"] == ["--drop-imu", "15.499:2.0"]
    assert by["frames_turn_30"]["tool_args"] == ["--drop-frames", "16.499:30"]
    assert by["abort_t20_0p3"]["on_imu_gap"] == "abort" and by["imu_t20_0p3"]["on_imu_gap"] == "reset"


def test_the_pins_are_the_pinned_ones():
    by = {c["name"]: c["pins"] for c in drops.make_cases(PLACES, "60.0")}
    for place in drops.PROFILES[drops.ROOM]["places"]:
        assert by[f"imu_{place}_0p02"] == ["exit_0", "resets_0"]
        for dur in ("0p6", "2p0"):
            assert by[f"imu_{place}_{dur}"] == ["exit_3"]
        for dur in ("0p1", "0p3", "0p45"):
            assert by[f"imu_{place}_{dur}"] == ["resets_1", "settled_within_3s"]
    assert by["abort_t20_0p3"] == ["exit_3"]
    assert by["frames_slalom_1"] == by["frames_turn_1"] == by["keep_2"] == ["evaluate_pass", "resets_0"]
    for name in ("frames_slalom_5", "frames_slalom_10", "frames_turn_30", "keep_3", "random_p10", "random_p30", "control_nothing"):
        assert by[name] == []


@pytest.mark.parametrize("places, last", [
    ({**PLACES, "hold": Decimal("0.4")}, "60.0"),  # starts before 0.5 s
    (PLACES, "22.9"),  # the 2 s window at 20 s ends later than 1 s before the last frame
    ({**PLACES, "slalom": Decimal("0.9")}, "60.0"),  # centred 2 s window starts at -0.1 s
])
def test_an_imu_window_too_early_or_too_late_is_refused(places, last):
    with pytest.raises(drops.SuiteError, match="refused"):
        drops.make_cases(places, last)


def test_the_window_just_inside_the_margins_is_accepted():
    drops.make_cases({**PLACES, "hold": Decimal("0.5")}, "60.0")
    drops.make_cases(PLACES, "23.0")


def source_of(stamps_s, imu_ns):
    return {"stamps": [round(s * 1e9) for s in stamps_s], "first_ns": round(stamps_s[0] * 1e9), "last_ns": round(stamps_s[-1] * 1e9),
            "imu": list(imu_ns)}


def test_the_imu_count_is_half_open_and_exact():
    src = source_of([5.0, 5.1], [5_000_000_000 + k * 5_000_000 for k in range(0, 400)])  # on the 5 ms grid from the first frame
    assert drops.count_imu_removed(src, "1.0", "0.02") == 4  # 1.000 .. 1.015: the sample at 1.020 is not in
    assert drops.count_imu_removed(src, "1.0", "0.1") == 20
    assert drops.count_imu_removed(src, "0.0", "0.005") == 1
    assert drops.count_imu_removed(src, "500.0", "1.0") == 0


def test_the_expected_frame_removals_are_computed_from_the_source_stamps():
    src = source_of([k / 10 for k in range(0, 50)], [1])
    case = {"kind": "frames", "start_s": "1.999", "count": 3}
    assert drops.expected_removed_frames(case, src) == {2_000_000_000, 2_100_000_000, 2_200_000_000}
    case = {"kind": "frames", "start_s": "2.0", "count": 1}
    assert drops.expected_removed_frames(case, src) == {2_000_000_000}
    assert drops.expected_removed_frames({"kind": "keep", "n": 3}, src) == {s for i, s in enumerate(src["stamps"]) if i % 3}
    assert drops.expected_removed_frames({"kind": "random"}, src) is None
    assert drops.refuse_end_frames({src["stamps"][0]}, src) and drops.refuse_end_frames({src["stamps"][-1]}, src)
    assert drops.refuse_end_frames({src["stamps"][1]}, src) is None


def test_the_random_seed_is_the_smallest_that_keeps_the_first_and_the_last_frame(tmp_path):
    write_dataset(tmp_path / "src", frames=40)
    src = drops.load_source(str(tmp_path / "src"))
    n = len(src["stamps"])

    def rule(seed, p):  # the tool's draw, written out here
        rng = random.Random(seed)
        draws = [rng.random() < p for _ in range(n)]
        return not draws[0] and not draws[-1]

    p = 0.4
    first_ok = next(s for s in range(1, 100) if rule(s, p))
    assert first_ok > 1, "the test needs a P for which seed 1 does not qualify"
    case = {"name": "random_x", "p": str(p)}
    seed, rejected, code, drop = drops.choose_random(case, str(tmp_path / "src"), str(tmp_path / "dest"), src, str(tmp_path / "log"), 60)
    assert seed == first_ok and code == 0 and [s for s, _ in rejected] == list(range(1, first_ok))
    assert src["stamps"][0] not in drop["removed_frame_stamps_ns"] and src["stamps"][-1] not in drop["removed_frame_stamps_ns"]
    assert drop["drop_random"]["seed"] == seed and os.path.isdir(tmp_path / "dest")


# --- judging a run --------------------------------------------------------------------------------------------------

def rows_for(stamps, fed=2):
    return [{"stamp_ns": str(s), "result": "estimated", "state": "TRACKING", "num_imu_fed": str(fed), "inlier_ratio": "0.9"}
            for s in stamps]


def test_a_completed_run_needs_exactly_the_source_stamps_minus_the_removed_and_the_fed_count():
    stamps = list(range(0, 1000, 100))
    rows = rows_for(stamps)
    assert drops.check_completed(rows, stamps, 20, 20) == []
    assert drops.check_completed(rows[:-1], stamps, 18, 20)  # a row missing
    assert drops.check_completed(rows + rows[:1], stamps, 22, 20)  # a duplicate
    swapped = rows_for(stamps[:-1] + [999])
    assert drops.check_completed(swapped, stamps, 20, 20), "same row count, another stamp"
    assert drops.check_completed(rows, stamps, 19, 20), "the fed count must follow the removed samples"


def aborted_case():
    return {"kind": "imu", "start_s": "1.0", "dur_s": "0.6"}


def test_an_aborted_run_is_a_prefix_of_the_baseline_that_stops_at_the_gap():
    stamps = [k * 100_000_000 for k in range(0, 40)]
    src = source_of([s / 1e9 for s in stamps], [1])
    header = ["stamp_ns", "result"]
    base = {int(r["stamp_ns"]): r for r in rows_for(stamps)}

    def check(rows):
        return drops.check_aborted(aborted_case(), header, rows, src, header, base)

    assert check(rows_for(stamps[:17])) == []  # last stamp 1.6 s: START + DUR
    assert check(rows_for(stamps[:18])) == []  # 1.7 s: START + DUR + 0.1
    assert any("outside" in p for p in check(rows_for(stamps[:19])))  # 1.8 s: later than the gap
    assert check(rows_for(stamps[:11])) == []  # 1.0 s = START - 0 .. fine, the lower bound is START - 1.0
    assert not any("outside" in p for p in check(rows_for(stamps[:1])))  # last stamp 0.0 s = START - 1.0: still allowed


def test_an_aborted_run_with_a_row_removed_from_the_middle_or_another_header_is_an_error():
    stamps = [k * 100_000_000 for k in range(0, 40)]
    src = source_of([s / 1e9 for s in stamps], [1])
    header = ["stamp_ns", "result"]
    base = {int(r["stamp_ns"]): r for r in rows_for(stamps)}
    middle = rows_for(stamps[:17])
    del middle[8]
    assert any("prefix" in p for p in drops.check_aborted(aborted_case(), header, middle, src, header, base))
    shifted = rows_for(stamps[1:17])  # the same count as the prefix of 16, not the first ones
    assert any("prefix" in p for p in drops.check_aborted(aborted_case(), header, shifted, src, header, base))
    assert any("header" in p for p in drops.check_aborted(aborted_case(), ["stamp_ns"], rows_for(stamps[:17]), src, header, base))
    assert any("no rows" in p for p in drops.check_aborted(aborted_case(), header, [], src, header, base))


def test_an_aborted_run_has_the_baseline_fed_count_before_the_window():
    stamps = [k * 100_000_000 for k in range(0, 40)]
    src = source_of([s / 1e9 for s in stamps], [1])
    header = ["stamp_ns", "result"]
    base = {int(r["stamp_ns"]): r for r in rows_for(stamps)}
    rows = rows_for(stamps[:17])
    rows[2]["num_imu_fed"] = "3"  # at 0.2 s <= START - 0.5
    assert any("num_imu_fed" in p for p in drops.check_aborted(aborted_case(), header, rows, src, header, base))
    rows = rows_for(stamps[:17])
    rows[8]["num_imu_fed"] = "3"  # at 0.8 s, inside the margin: not compared
    assert drops.check_aborted(aborted_case(), header, rows, src, header, base) == []
    early = {**aborted_case(), "start_s": "0.4"}  # no row up to START - 0.5 s
    assert any("no row" in p for p in drops.check_aborted(early, header, rows_for(stamps[:5]), src, header, base))


def record_of(**fields):
    base = {"replay_exit": 0, "problems": [], "resets": 0, "outcome": "pass", "settled_after_end_s": 1.0}
    base.update(fields)
    return base


def test_a_wrong_exit_fails_the_pin_even_when_the_checks_found_problems_and_an_error_never_passes():
    exit0 = {"pins": ["exit_0", "resets_0"]}
    assert drops.pin_results(exit0, record_of(replay_exit=3, problems=["x"])) == {"exit_0": "fail", "resets_0": "fail"}
    assert drops.pin_results(exit0, record_of(problems=["x"])) == {"exit_0": "error", "resets_0": "error"}
    assert drops.case_status(exit0, record_of(problems=["x"]), {"exit_0": "error"}) == "error"
    exit3 = {"pins": ["exit_3"]}
    assert drops.pin_results(exit3, record_of(replay_exit=0)) == {"exit_3": "fail"}
    assert drops.pin_results(exit3, record_of(replay_exit=3, outcome="aborted")) == {"exit_3": "pass"}
    assert drops.pin_results(exit3, record_of(replay_exit=None, problems=["timeout"])) == {"exit_3": "error"}
    assert drops.pin_results(exit3, record_of(replay_exit=2, problems=["exit code 2"])) == {"exit_3": "error"}
    assert drops.case_status(exit3, record_of(replay_exit=0), {"exit_3": "fail"}) == "fail"


def test_the_reset_and_settle_pins_read_the_numbers():
    pins = {"pins": ["resets_1", "settled_within_3s"]}
    assert drops.pin_results(pins, record_of(resets=1, settled_after_end_s=3.0)) == {"resets_1": "pass", "settled_within_3s": "pass"}
    assert drops.pin_results(pins, record_of(resets=2, settled_after_end_s=3.1)) == {"resets_1": "fail", "settled_within_3s": "fail"}
    assert drops.pin_results(pins, record_of(resets=0, settled_after_end_s=None))["settled_within_3s"] == "fail"
    assert drops.pin_results({"pins": ["evaluate_pass"]}, record_of(outcome="inaccurate")) == {"evaluate_pass": "fail"}
    assert drops.pin_results({"pins": ["evaluate_pass"]}, record_of(replay_exit=1, outcome="lost")) == {"evaluate_pass": "fail"}


def test_the_settle_time_counts_the_estimates_after_the_window_end_with_the_limit_of_5_cm():
    stamps = np.arange(0.0, 10.0, 0.1)
    errors = np.where(stamps < 4.0, 0.2, 0.01)
    assert drops.settled_after(stamps, errors, 2.0, 0.0) == pytest.approx(2.0)  # settles at 4.0 s, window end 2.0
    assert drops.settled_after(stamps, errors, 5.0, 0.0) == pytest.approx(0.0)  # already below at the first frame after the end
    assert drops.settled_after(stamps, np.where(stamps > 9.5, 0.2, 0.01), 5.0, 0.0) is None  # not below at the end
    assert drops.settled_after(stamps, np.full(100, 0.07), 5.0, 0.0) is None  # between 0.05 and 0.1 m: not settled
    assert drops.settled_after(stamps + 100.0, errors, 2.0, 100.0) == pytest.approx(2.0)


# --- the control ----------------------------------------------------------------------------------------------------

def write_run(path, ratio="0.9", traj="0 1 2 3 0 0 0 1\n", timing="1.0", wall=3.0):
    path.mkdir(parents=True)
    (path / "traj_localization.txt").write_text(traj)
    (path / "frames.csv").write_text(f"stamp_ns,result,t_load_ms,t_preprocess_ms,t_odometry_ms,inlier_ratio\n0,estimated,{timing},{timing},{timing},{ratio}\n")
    (path / "summary.json").write_text(json.dumps({"num_frames": 1, "wall_seconds": wall, "map_load_seconds": wall}))


def write_pair(tmp_path, drop=None):
    src, derived = tmp_path / "src", tmp_path / "derived"
    for root in (src, derived):
        (root / "points").mkdir(parents=True)
        (root / "points" / "a.bin").write_bytes(b"x")
        (root / "imu.csv").write_text("i\n")
    meta = {"format": "f", "num_frames": 1}
    (src / "meta.json").write_text(json.dumps(meta))
    drop = drop or {"frames": {"removed": 0}, "imu": {"removed": 0}}
    (derived / "meta.json").write_text(json.dumps({**meta, "drop": drop}))
    return src, derived


def test_the_control_holds_when_only_timing_and_the_drop_record_differ(tmp_path):
    write_run(tmp_path / "a")
    write_run(tmp_path / "b", timing="2.5", wall=9.0)
    src, derived = write_pair(tmp_path)
    assert drops.compare_control(str(tmp_path / "a"), str(tmp_path / "b"), str(src), str(derived)) == []


@pytest.mark.parametrize("change, expected", [
    ({"ratio": "0.9000001"}, "inlier_ratio"),  # one changed digit in a column that is compared
    ({"traj": "0 1 2 3 0 0 0 1.0\n"}, "traj_localization.txt"),
])
def test_the_control_fails_for_a_changed_digit_in_the_trajectory_or_a_compared_column(tmp_path, change, expected):
    write_run(tmp_path / "a")
    write_run(tmp_path / "b", **change)
    src, derived = write_pair(tmp_path)
    diffs = drops.compare_control(str(tmp_path / "a"), str(tmp_path / "b"), str(src), str(derived))
    assert diffs and expected in " ".join(diffs)


def test_the_control_fails_for_a_dataset_that_differs_or_a_drop_record_with_removals(tmp_path):
    write_run(tmp_path / "a")
    write_run(tmp_path / "b")
    src, derived = write_pair(tmp_path)
    (derived / "points" / "a.bin").write_bytes(b"y")
    assert any("dataset: files" in d for d in drops.compare_control(str(tmp_path / "a"), str(tmp_path / "b"), str(src), str(derived)))
    (derived / "points" / "a.bin").write_bytes(b"x")
    (derived / "extra.txt").write_text("e")
    assert any("extra.txt" in d for d in drops.compare_control(str(tmp_path / "a"), str(tmp_path / "b"), str(src), str(derived)))
    (derived / "extra.txt").unlink()
    src2, derived2 = write_pair(tmp_path / "two", drop={"frames": {"removed": 1}, "imu": {"removed": 0}})
    diffs = drops.compare_control(str(tmp_path / "a"), str(tmp_path / "b"), str(src2), str(derived2))
    assert any("drop record" in d for d in diffs)
    meta = json.loads((derived / "meta.json").read_text())
    meta["num_frames"] = 2
    (derived / "meta.json").write_text(json.dumps(meta))
    assert any("meta.json differs" in d for d in drops.compare_control(str(tmp_path / "a"), str(tmp_path / "b"), str(src), str(derived)))


def test_the_control_is_not_a_run_compared_with_itself(tmp_path):
    write_run(tmp_path / "a")
    write_run(tmp_path / "b", ratio="0.8")
    src, derived = write_pair(tmp_path)
    assert drops.compare_control(str(tmp_path / "a"), str(tmp_path / "a"), str(src), str(derived)) == []
    assert drops.compare_control(str(tmp_path / "a"), str(tmp_path / "b"), str(src), str(derived)) != []


# --- the whole suite against the fake replay ------------------------------------------------------------------------

@pytest.fixture(scope="module")
def good_report(recording):
    rec, build = recording
    mp = pytest.MonkeyPatch()
    for key in ("FAKE_LOST", "FAKE_NONDET", "FAKE_NO_GAP_RULE", "FAKE_DROP_ROW", "FAKE_BAD_ERROR", "FAKE_EXTRA_RESET", "FAKE_QUIET_ERROR", "FAKE_LOST_SUMMARY", "FAKE_EXIT_1", "FAKE_LOST_AT"):
        mp.delenv(key, raising=False)
    mp.setenv("SIM_SCENARIOS_COMMIT", "feedbeef")
    mp.setenv("SIM_SCENARIOS_DIRTY", "no")
    mp.setenv("SIM_SCENARIOS_CORE_TREE", "tree123")
    code = run_suite(rec, build)
    mp.undo()
    return code, load_report(rec)


def test_the_suite_passes_on_a_recording_and_records_what_it_ran(good_report):
    code, report = good_report
    assert code == 0 and report["failures"] == []
    results = by_name(report)
    assert len(results) == 38
    assert {r["status"] for r in results.values()} <= {"pass", "recorded"}
    assert results["control_nothing"]["status"] == "pass"
    assert report["code_commit"] == "feedbeef" and report["core_tree"] == "tree123" and len(report["replay_sha256"]) == 64
    assert report["threads"]["rewritten"] == [
        {"file": "config_odometry_localization_cpu.json", "key": "init_yaw_search_num_threads", "old": 0},
        {"file": "config_odometry_localization_cpu.json", "key": "num_threads", "old": 2},
        {"file": "config_preprocess.json", "key": "num_threads", "old": 2}]
    assert report["places"]["segment_to_first_frame_offset_s"] == "0.001"
    assert report["source"]["frames"] == FRAMES


def test_the_counts_in_the_results_are_the_counted_ones(good_report):
    _, report = good_report
    results = by_name(report)
    # 200 Hz on a 5 ms grid: 0.02 s removes 4 samples, 0.45 s removes 90
    assert results["imu_hold_0p02"]["drop"]["imu"]["removed"] == 4
    assert results["imu_slalom_0p45"]["drop"]["imu"]["removed"] == 90
    assert results["frames_slalom_30"]["removed_frames"] == 30 and results["frames_turn_1"]["removed_frames"] == 1
    assert results["keep_2"]["rows"] == (FRAMES + 1) // 2 and results["keep_3"]["rows"] == (FRAMES + 2) // 3
    assert results["control_nothing"]["rows"] == FRAMES == report["baseline"]["frames"]
    assert results["imu_hold_0p3"]["rows"] == FRAMES
    assert results["imu_hold_0p3"]["resets"] == 1 and results["imu_hold_0p02"]["resets"] == 0
    assert results["imu_t20_2p0"]["replay_exit"] == 3 and results["abort_t20_0p3"]["replay_exit"] == 3
    assert results["imu_t20_2p0"]["outcome"] == "aborted" and results["imu_t20_2p0"]["rows"] < FRAMES
    for name in ("random_p10", "random_p30"):
        assert results[name]["seed"] >= 1 and results[name]["removed_frames"] > 0


def test_the_seed_rule_and_the_rejected_seeds_are_in_the_results(good_report):
    _, report = good_report
    for r in by_name(report).values():
        if r["kind"] == "random":
            assert r["seeds_rejected"] == [[s, "the case removes the first or the last frame"] for s in range(1, r["seed"])]
    assert "smallest integer seed >= 1" in report["criteria"]["seed_rule"]


def test_the_baseline_numbers_are_recorded(good_report):
    _, report = good_report
    base = report["baseline"]
    assert base["frames"] == FRAMES and base["late_max_m"] < 0.05 and base["fed_sum"] > 0
    assert set(base["wall_s"]) == {"base_a", "base_b"}


def test_a_moved_turn_in_the_recording_moves_the_places(tmp_path, suite_env):
    rec, build = write_recording(tmp_path, motion_start=0.5)
    only(suite_env, "control_nothing", "imu_slalom_0p3", "frames_turn_1")
    assert run_suite(rec, build) == 0
    report = load_report(rec)
    assert report["places"]["segment_to_first_frame_offset_s"] == "-0.499"
    results = by_name(report)
    assert results["imu_slalom_0p3"]["start_s"] == "9.349"  # 8.999 + 0.5 - 0.15
    assert results["frames_turn_1"]["start_s"] == "16.999"
    assert results["frames_turn_1"]["drop"]["drop_frames"][0]["first_index"] == 170


def test_a_baseline_that_is_not_deterministic_ends_the_suite_in_error_with_no_case(tmp_path, suite_env, capsys):
    rec, build = write_recording(tmp_path)
    suite_env.setenv("FAKE_NONDET", "base_b")
    only(suite_env, "control_nothing", "imu_hold_0p3")
    assert run_suite(rec, build) == 1
    captured = capsys.readouterr()
    assert "baseline not deterministic" in captured.err and "inlier_ratio" in captured.err
    assert "PASS" not in captured.out and "FAIL:" not in captured.err and "imu_hold_0p3" not in captured.out
    assert not (rec / "scenarios" / "drops" / "results.json").exists()


def test_a_single_baseline_is_refused(tmp_path, suite_env, capsys):
    rec, build = write_recording(tmp_path)
    only(suite_env, "control_nothing")
    original = drops.replay

    def skip_b(ctx, data, name, on_imu_gap, init_pose):
        if name == "base_b":
            return 0, 0.0  # reports success without running it
        return original(ctx, data, name, on_imu_gap, init_pose)

    suite_env.setattr(drops, "replay", skip_b)
    assert run_suite(rec, build) == 1
    assert "baseline not deterministic" in capsys.readouterr().err


def test_a_control_that_differs_from_base_a_fails_the_suite(tmp_path, suite_env, capsys):
    rec, build = write_recording(tmp_path)
    suite_env.setenv("FAKE_NONDET", "control_nothing")
    only(suite_env, "control_nothing")
    assert run_suite(rec, build) == 1
    err = capsys.readouterr().err
    assert "control_nothing: fail" in err
    report = load_report(rec)
    assert report["results"][0]["status"] == "fail" and report["results"][0]["control_diffs"]


def test_a_config_without_a_thread_key_is_an_error(tmp_path, suite_env, capsys):
    rec, build = write_recording(tmp_path)
    (rec / "config" / "config_preprocess.json").write_text("{}")
    (rec / "config" / "config_odometry_localization_cpu.json").write_text("{}")
    assert run_suite(rec, build) == 2
    assert "no key ending in num_threads" in capsys.readouterr().err


def test_a_truncated_or_row_less_run_is_an_error_and_never_a_pass(tmp_path, suite_env, capsys):
    rec, build = write_recording(tmp_path)
    suite_env.setenv("FAKE_DROP_ROW", "imu_t20_2p0,imu_hold_0p3")
    only(suite_env, "control_nothing", "imu_t20_2p0", "imu_hold_0p3")
    assert run_suite(rec, build) == 1
    results = by_name(load_report(rec))
    assert results["imu_t20_2p0"]["status"] == "error" and results["imu_t20_2p0"]["pins"] == {"exit_3": "error"}  # prefix check
    assert results["imu_hold_0p3"]["status"] == "error" and results["imu_hold_0p3"]["pins"]["resets_1"] == "error"  # stamps check
    assert "frames.csv stamps differ" in capsys.readouterr().err


def test_exit_0_where_3_is_expected_fails_the_pin_and_is_not_an_error(tmp_path, suite_env):
    rec, build = write_recording(tmp_path)
    suite_env.setenv("FAKE_NO_GAP_RULE", "imu_t20_0p6,abort_t20_0p3")
    only(suite_env, "control_nothing", "imu_t20_0p6", "abort_t20_0p3")
    assert run_suite(rec, build) == 1
    results = by_name(load_report(rec))
    for name in ("imu_t20_0p6", "abort_t20_0p3"):
        assert results[name]["status"] == "fail" and results[name]["problems"] == [] and results[name]["replay_exit"] == 0


def test_a_wrong_reset_count_and_an_error_that_does_not_settle_fail_their_pins(tmp_path, suite_env):
    rec, build = write_recording(tmp_path)
    suite_env.setenv("FAKE_EXTRA_RESET", "imu_hold_0p3")
    suite_env.setenv("FAKE_BAD_ERROR", "imu_t20_0p3")
    only(suite_env, "control_nothing", "imu_hold_0p3", "imu_t20_0p3")
    assert run_suite(rec, build) == 1
    results = by_name(load_report(rec))
    assert results["imu_hold_0p3"]["pins"] == {"resets_1": "fail", "settled_within_3s": "pass"}
    assert results["imu_t20_0p3"]["pins"] == {"resets_1": "pass", "settled_within_3s": "fail"}
    assert results["imu_t20_0p3"]["settled_after_end_s"] is None


def test_a_lost_run_is_recorded_as_lost_and_satisfies_no_pin(tmp_path, suite_env):
    rec, build = write_recording(tmp_path)
    suite_env.setenv("FAKE_LOST", "frames_slalom_1,imu_turn_0p3")
    only(suite_env, "control_nothing", "frames_slalom_1", "imu_turn_0p3")
    assert run_suite(rec, build) == 1
    results = by_name(load_report(rec))
    assert results["frames_slalom_1"]["outcome"] == "lost" and results["frames_slalom_1"]["status"] == "error"
    assert results["imu_turn_0p3"]["outcome"] == "lost" and results["imu_turn_0p3"]["status"] == "error"
    assert any("ended LOST" in p for p in results["imu_turn_0p3"]["problems"])
    assert results["imu_turn_0p3"]["pins"] == {"resets_1": "fail", "settled_within_3s": "fail"}
    # the numbers of the part that was estimated are evaluated (--allow-incomplete): without it evaluate.py has nothing to compare
    assert results["imu_turn_0p3"]["ate_trans_max_m"] is not None and results["imu_turn_0p3"]["eval_exit"] is not None


def test_a_run_that_is_lost_after_a_reset_satisfies_no_pin_with_or_without_a_summary(tmp_path, suite_env):
    rec, build = write_recording(tmp_path)
    suite_env.setenv("FAKE_LOST", "imu_turn_0p3,imu_hold_0p3")
    suite_env.setenv("FAKE_LOST_AT", "250")  # after the reset at 16.3 s (and at 1.0 s)
    suite_env.setenv("FAKE_LOST_SUMMARY", "imu_hold_0p3")  # this one has a summary with imu_gap_resets 1
    only(suite_env, "control_nothing", "imu_turn_0p3", "imu_hold_0p3")
    assert run_suite(rec, build) == 1
    results = by_name(load_report(rec))
    assert results["imu_hold_0p3"]["resets"] == 1 and results["imu_turn_0p3"]["resets"] is None
    for name in ("imu_hold_0p3", "imu_turn_0p3"):
        assert results[name]["outcome"] == "lost" and results[name]["replay_exit"] == 1 and results[name]["status"] == "error"
        assert set(results[name]["pins"].values()) == {"fail"}


def test_a_lost_run_of_a_recorded_only_case_is_an_error_and_the_suite_exits_1(tmp_path, suite_env):
    # no pin to fail: the case would be `recorded` and the suite would exit 0 if a LOST run were only a result
    rec, build = write_recording(tmp_path)
    suite_env.setenv("FAKE_LOST", "frames_slalom_5,keep_3,random_p10")
    only(suite_env, "control_nothing", "frames_slalom_5", "keep_3", "random_p10", "frames_slalom_1")
    assert run_suite(rec, build) == 1
    results = by_name(load_report(rec))
    for name in ("frames_slalom_5", "keep_3", "random_p10"):
        assert results[name]["pins"] == {} and results[name]["outcome"] == "lost" and results[name]["status"] == "error", name
        assert any("ended LOST" in p for p in results[name]["problems"]), name
    assert results["frames_slalom_1"]["status"] == "pass"


def test_a_lost_record_is_an_error_whatever_its_pins():
    for pins in ([], ["exit_0", "resets_0"], ["exit_3"]):
        case = {"pins": pins}
        record = record_of(outcome="lost", replay_exit=1, problems=["the run ended LOST"])
        assert drops.case_status(case, record, drops.pin_results(case, record)) == "error"


def test_a_lost_record_fails_every_pin_whatever_the_exit_code_and_the_numbers():
    for rc in (0, 1, 3, None):
        for pins in (["exit_0", "resets_0"], ["resets_1", "settled_within_3s"], ["exit_3"], ["evaluate_pass"]):
            record = record_of(outcome="lost", replay_exit=rc, resets=1 if "resets_1" in pins else 0, settled_after_end_s=0.1)
            assert set(drops.pin_results({"pins": pins}, record).values()) == {"fail"}, (rc, pins)


def test_a_timeout_is_an_error(tmp_path, suite_env):
    rec, build = write_recording(tmp_path)
    only(suite_env, "control_nothing", "imu_hold_0p3")
    original = drops.replay

    def slow(ctx, data, name, on_imu_gap, init_pose):
        return (None, 1.0) if name == "imu_hold_0p3" else original(ctx, data, name, on_imu_gap, init_pose)

    suite_env.setattr(drops, "replay", slow)
    assert run_suite(rec, build) == 1
    r = by_name(load_report(rec))["imu_hold_0p3"]
    assert r["status"] == "error" and r["problems"] == ["timeout"] and r["pins"] == {"resets_1": "error", "settled_within_3s": "error"}


# --- mutations of the tool: the counts are taken here, not from the tool ------------------------------------------------

def mutated_tool(tmp_path, old, new):
    text = open(TOOL).read()
    assert text.count(old) == 1, old
    path = tmp_path / "replay_drop_mutant.py"
    path.write_text(text.replace(old, new))
    return str(path)


def test_a_tool_that_keeps_the_rows_it_should_drop_is_an_error(tmp_path, suite_env, capsys):
    rec, build = write_recording(tmp_path)
    only(suite_env, "control_nothing", "imu_hold_0p3", "frames_slalom_5")
    suite_env.setattr(drops, "DROP_TOOL", mutated_tool(tmp_path, "        if not hit:\n            kept_rows.append(row)", "        kept_rows.append(row)"))
    assert run_suite(rec, build) == 1
    r = by_name(load_report(rec))["imu_hold_0p3"]
    assert r["status"] == "error" and any("IMU samples" in p or "imu.csv" in p for p in r["problems"])
    assert r["pins"]["resets_1"] == "error"


def test_a_tool_that_closes_the_imu_window_at_both_ends_is_caught_by_the_count_here(tmp_path, suite_env):
    rec, build = write_recording(tmp_path)
    only(suite_env, "control_nothing", "imu_hold_0p3")
    suite_env.setattr(drops, "DROP_TOOL", mutated_tool(tmp_path, "if lo <= rel < hi:", "if lo <= rel <= hi:"))
    assert run_suite(rec, build) == 1
    r = by_name(load_report(rec))["imu_hold_0p3"]
    assert r["status"] == "error" and any("counted here 60" in p for p in r["problems"]), r["problems"]


def test_a_tool_that_keeps_a_frame_it_should_drop_is_an_error(tmp_path, suite_env):
    rec, build = write_recording(tmp_path)
    only(suite_env, "control_nothing", "frames_slalom_5")
    suite_env.setattr(drops, "DROP_TOOL", mutated_tool(
        tmp_path, "        for i in range(first, first + count):", "        for i in range(first, first + count - 1):"))
    assert run_suite(rec, build) == 1
    r = by_name(load_report(rec))["frames_slalom_5"]
    assert r["status"] == "error" and any("other frames" in p for p in r["problems"])


def test_a_tool_that_refuses_a_case_makes_it_an_error(tmp_path, suite_env):
    rec, build = write_recording(tmp_path)
    only(suite_env, "control_nothing", "random_p10")
    suite_env.setattr(drops, "DROP_TOOL", mutated_tool(tmp_path, '        if probability > 0 and not counts["drop_random"]:',
                                                       '        if probability > 0 and counts["drop_random"] >= 0:'))
    assert run_suite(rec, build) == 1
    r = by_name(load_report(rec))["random_p10"]
    assert r["status"] == "error" and r["problems"] and "replay_drop.py exit 2" in r["problems"][0]


def test_a_case_that_removes_the_first_frame_is_refused_before_any_replay(tmp_path, suite_env, capsys):
    rec, build = write_recording(tmp_path)
    original = drops.make_cases

    def early(places, last, profile=None):
        cases = original(places, last, profile)
        for c in cases:
            if c["name"] == "frames_slalom_1":
                c["tool_args"] = ["--drop-frames", "0.0:1"]
                c["start_s"] = "0.0"
        return [c for c in cases if c["name"] in ("control_nothing", "frames_slalom_1")]

    suite_env.setattr(drops, "make_cases", early)
    assert run_suite(rec, build) == 2
    assert "removes the first or the last frame" in capsys.readouterr().err
    assert not (rec / "runs").exists()


def test_the_suite_needs_a_recording_and_a_built_replay(tmp_path, suite_env, capsys):
    rec, build = write_recording(tmp_path)
    (rec / ".sim_eval_out").unlink()
    assert run_suite(rec, build) == 2 and ".sim_eval_out is missing" in capsys.readouterr().err
    rec2, build2 = write_recording(tmp_path / "two")
    (build2 / "tools" / "glim_localization_replay").chmod(0o644)
    assert run_suite(rec2, build2) == 2 and "is not built" in capsys.readouterr().err


def test_a_tool_that_removes_no_imu_is_an_error_and_not_a_pass(tmp_path, suite_env):
    rec, build = write_recording(tmp_path)
    only(suite_env, "control_nothing", "imu_hold_0p3")
    suite_env.setattr(drops, "DROP_TOOL", mutated_tool(tmp_path, "if lo <= rel < hi:", "if False:"))
    assert run_suite(rec, build) == 1
    r = by_name(load_report(rec))["imu_hold_0p3"]
    assert r["status"] == "error" and r["pins"]["resets_1"] == "error" and "no IMU sample" in r["problems"][0], r["problems"]


# --- gates that a mutation of drops.py found untested (docs/progress/2026-11-30-sim-drops.md) -----------------------

HEADER = ["stamp_ns", "result", "state", "num_imu_fed", "inlier_ratio"]


def write_frames(run, stamps, header=HEADER, states=None, fed=2):
    run.mkdir(parents=True, exist_ok=True)
    states = states or ["TRACKING"] * len(stamps)
    lines = [",".join(header)] + [f"{s},estimated,{st},{fed},0.9" for s, st in zip(stamps, states)]
    (run / "frames.csv").write_text("\n".join(lines) + "\n")


def judge_setup(tmp_path, n=10):
    stamps = [k * 100_000_000 for k in range(n)]
    src = source_of([s / 1e9 for s in stamps], [1])
    base = {"header": HEADER, "rows": {int(r["stamp_ns"]): r for r in rows_for(stamps)}, "fed_sum": 2 * n}
    return stamps, src, base


def judge_run(case, rc, run, src, base, removed=(), imu_removed=0):
    return drops.judge(case, rc, str(run), src, base, set(removed), imu_removed, str(run / "gt.txt"), {"timeout": 10})


def test_judge_names_the_problem_of_each_unusable_run(tmp_path):
    stamps, src, base = judge_setup(tmp_path)
    frames_case = {"kind": "frames", "name": "f"}
    run = tmp_path / "a"
    write_frames(run, stamps)
    assert judge_run(frames_case, 2, run, src, base)["problems"] == ["exit code 2"]  # no other exit code is a result
    assert "exit 3 in a case without an IMU drop" in judge_run(frames_case, 3, run, src, base)["problems"]
    assert judge_run(frames_case, None, run, src, base)["problems"] == ["timeout"]
    # exit 0 with the right rows and no summary.json
    assert judge_run(frames_case, 0, run, src, base)["problems"] == ["summary.json is missing"]
    # with the summary but no trajectory, evaluate has nothing to judge
    (run / "summary.json").write_text(json.dumps({"imu_gap_resets": 0}))
    record = judge_run(frames_case, 0, run, src, base)
    assert record["problems"] == ["evaluate.py gave no result"] and record["outcome"] == "error"
    # another header than the baseline's
    other = tmp_path / "b"
    write_frames(other, stamps, header=HEADER + ["extra"])
    (other / "summary.json").write_text("{}")
    assert any("header differs" in p for p in judge_run(frames_case, 0, other, src, base)["problems"])


def test_judge_checks_the_leading_stamps_of_a_lost_run(tmp_path):
    stamps, src, base = judge_setup(tmp_path)
    case = {"kind": "frames", "name": "f"}
    states = ["TRACKING"] * 4 + ["LOST"]
    good = tmp_path / "good"
    write_frames(good, stamps[:5], states=states)
    record = judge_run(case, 1, good, src, base)
    assert record["outcome"] == "lost" and len(record["problems"]) == 1 and "ended LOST" in record["problems"][0]
    shifted = tmp_path / "shifted"
    write_frames(shifted, stamps[1:6], states=states)
    record = judge_run(case, 1, shifted, src, base)
    assert record["outcome"] == "lost" and any("prefix" in p for p in record["problems"])


def test_judge_checks_the_frames_of_an_exit_1_run_that_is_not_lost(tmp_path):
    # exit 1 is a completed run only with the full frames.csv; a partial file whose last row is not LOST is an error
    stamps, src, base = judge_setup(tmp_path)
    case = {"kind": "frames", "name": "f"}
    partial = tmp_path / "partial"
    write_frames(partial, stamps[:6])
    (partial / "summary.json").write_text("{}")
    record = judge_run(case, 1, partial, src, base)
    assert record["outcome"] != "lost" and any("frames.csv stamps differ" in p for p in record["problems"])
    assert drops.case_status(case | {"pins": []}, record, {}) == "error"


def test_a_pin_of_exit_0_is_not_satisfied_by_exit_1_that_is_not_lost():
    pins = {"pins": ["exit_0", "resets_0"]}
    assert drops.pin_results(pins, record_of(replay_exit=1, outcome="low_tracking", resets=0)) == {"exit_0": "fail", "resets_0": "pass"}
    assert drops.case_status(pins, record_of(replay_exit=1, outcome="low_tracking", resets=0),
                             {"exit_0": "fail", "resets_0": "pass"}) == "fail"


def test_the_abort_window_has_both_ends_at_the_tenth_of_a_second_grid_of_the_amendment():
    stamps = [k * 50_000_000 for k in range(0, 100)]  # 0.05 s
    src = source_of([s / 1e9 for s in stamps], [1])
    header = ["stamp_ns", "result"]
    base = {int(r["stamp_ns"]): r for r in rows_for(stamps)}

    def check(start, dur, n):
        case = {"kind": "imu", "start_s": start, "dur_s": dur}
        return drops.check_aborted(case, header, rows_for(stamps[:n]), src, header, base)

    assert check("1.0", "0.6", 35) == []  # last stamp 1.7 s = START + DUR + 0.1
    assert any("outside" in p for p in check("1.0", "0.6", 36))  # 1.75 s: 0.05 s later than allowed
    assert check("3.0", "0.6", 41) == []  # 2.0 s = START - 1.0
    assert any("outside" in p for p in check("3.0", "0.6", 39))  # 1.9 s: stopped before the gap could be near


def drop_case_dataset(tmp_path, kind="frames", args=("--drop-frames", "1.0:3"), frames=40, **case):
    write_dataset(tmp_path / "src", frames=frames)
    src = drops.load_source(str(tmp_path / "src"))
    dest = tmp_path / "dest"
    code, drop = drops.derive(str(tmp_path / "src"), str(dest), list(args), str(tmp_path / "log"), 60)
    assert code == 0 and drop
    return {"name": "c", "kind": kind, **case}, drop, dest, src


def test_check_derived_accepts_a_correct_frame_drop_and_an_imu_drop(tmp_path):
    case, drop, dest, src = drop_case_dataset(tmp_path, start_s="1.0", count=3)
    assert drops.check_derived(case, drop, str(dest), src)[0] == []
    case, drop, dest, src = drop_case_dataset(tmp_path / "i", "imu", ("--drop-imu", "1.0:0.3"), start_s="1.0", dur_s="0.3")
    problems, removed, frames = drops.check_derived(case, drop, str(dest), src)
    assert problems == [] and removed == 60 and frames == set()


def test_check_derived_finds_a_point_file_that_stayed_a_sample_text_that_changed_and_an_imu_count_that_is_off(tmp_path):
    case, drop, dest, src = drop_case_dataset(tmp_path, start_s="1.0", count=3)
    stamp = drop["removed_frame_stamps_ns"][0]
    (dest / "points" / f"{stamp:019d}.bin").write_bytes(b"x")  # recorded as removed, still there
    assert any("point files" in p for p in drops.check_derived(case, drop, str(dest), src)[0])
    case, drop, dest, src = drop_case_dataset(tmp_path / "n", start_s="1.0", count=3)
    lines = (dest / "imu.csv").read_text().splitlines()
    (dest / "imu.csv").write_text("\n".join(lines[:-1]) + "\n")  # one sample fewer
    assert any("imu.csv" in p and "has" in p for p in drops.check_derived(case, drop, str(dest), src)[0])
    case, drop, dest, src = drop_case_dataset(tmp_path / "t", start_s="1.0", count=3)
    lines = (dest / "imu.csv").read_text().splitlines()
    lines[5] = lines[5].replace("0.1,0.2", "0.1,0.3")  # the same count, another value
    (dest / "imu.csv").write_text("\n".join(lines) + "\n")
    assert any("as lines" in p for p in drops.check_derived(case, drop, str(dest), src)[0])


def test_check_derived_compares_the_imu_lines_in_order_and_with_their_duplicates(tmp_path):
    # a set comparison accepts all three: the same lines in another order, one line twice in place of another, a swapped pair
    case, drop, dest, src = drop_case_dataset(tmp_path, "imu", ("--drop-imu", "1.0:0.3"), start_s="1.0", dur_s="0.3")
    original = (dest / "imu.csv").read_text().splitlines()
    head, body = original[0], original[1:]
    assert len(set(body)) == len(body) and len(body) > 10

    def problems_of(lines, name):
        other = tmp_path / name
        shutil.copytree(dest, other)
        (other / "imu.csv").write_text("\n".join(lines) + "\n")
        return drops.check_derived(case, drop, str(other), src)[0]

    assert problems_of([head] + body, "same") == []
    swapped = list(body)
    swapped[3], swapped[4] = swapped[4], swapped[3]
    assert any("as lines" in p for p in problems_of([head] + swapped, "swapped"))
    reversed_ = body[::-1]
    assert any("as lines" in p for p in problems_of([head] + reversed_, "reversed"))
    duplicated = list(body)
    duplicated[7] = duplicated[6]  # same row count, same set minus one line
    assert any("as lines" in p for p in problems_of([head] + duplicated, "duplicated"))


def test_check_derived_finds_imu_removed_by_a_frame_option_and_an_option_that_removed_nothing(tmp_path):
    case, drop, dest, src = drop_case_dataset(tmp_path, start_s="1.0", count=3)
    claimed = {**drop, "imu": {**drop["imu"], "removed": 5}}
    assert any("none were requested" in p for p in drops.check_derived(case, claimed, str(dest), src)[0])
    random_case = {"name": "r", "kind": "random", "p": "0.1"}
    empty = {**drop, "removed_frame_stamps_ns": []}
    assert any("removed no frame" in p for p in drops.check_derived(random_case, empty, str(dest), src)[0])


def test_a_baseline_that_is_not_quiet_ends_the_suite_in_error(tmp_path, suite_env, capsys):
    rec, build = write_recording(tmp_path)
    suite_env.setenv("FAKE_QUIET_ERROR", "base_a,base_b")  # 7 cm: passes evaluate.py (10 cm), not the 5 cm of the baseline
    only(suite_env, "control_nothing")
    assert run_suite(rec, build) == 1
    err = capsys.readouterr().err
    assert "baseline: base_a is not below 0.05 m" in err and "evaluate exit 0" in err


def test_a_nan_error_in_the_baseline_is_not_quiet(tmp_path, suite_env, capsys):
    rec, build = write_recording(tmp_path)
    only(suite_env, "control_nothing")
    original = drops.pair_errors
    suite_env.setattr(drops, "pair_errors", lambda traj, gt: (lambda t, e: (t, e * float("nan")))(*original(traj, gt)))
    assert run_suite(rec, build) == 1
    assert "baseline: base_a is not below 0.05 m" in capsys.readouterr().err


def test_a_baseline_with_other_stamps_or_a_bad_exit_ends_the_suite_in_error(tmp_path, suite_env, capsys):
    rec, build = write_recording(tmp_path)
    suite_env.setenv("FAKE_DROP_ROW", "base_a,base_b")  # equal to each other, but not the dataset's stamps
    only(suite_env, "control_nothing")
    assert run_suite(rec, build) == 1
    assert "the stamps of frames.csv are not the stamps of the dataset" in capsys.readouterr().err
    suite_env.delenv("FAKE_DROP_ROW")
    suite_env.setenv("FAKE_EXIT_1", "base_a,base_b")  # exit 1 without LOST: equal to each other, still not a baseline
    rec2, build2 = write_recording(tmp_path / "two")
    assert run_suite(rec2, build2) == 1
    assert "base_a: replay exit 1" in capsys.readouterr().err


def test_a_control_that_did_not_run_is_an_error_not_a_difference(tmp_path, suite_env):
    rec, build = write_recording(tmp_path)
    only(suite_env, "control_nothing")
    original = drops.replay
    suite_env.setattr(drops, "replay", lambda ctx, data, name, gap, pose: (None, 1.0) if name == "control_nothing"
                      else original(ctx, data, name, gap, pose))
    assert run_suite(rec, build) == 1
    r = by_name(load_report(rec))["control_nothing"]
    assert r["status"] == "error" and r["problems"] == ["timeout"] and "control_diffs" not in r


def test_an_exception_in_a_case_is_an_error_and_not_a_pass(tmp_path, suite_env):
    rec, build = write_recording(tmp_path)
    only(suite_env, "control_nothing", "imu_hold_0p3")
    original = drops.judge

    def broken(case, *args):
        if case["name"] == "imu_hold_0p3":
            raise KeyError("boom")
        return original(case, *args)

    suite_env.setattr(drops, "judge", broken)
    assert run_suite(rec, build) == 1
    r = by_name(load_report(rec))["imu_hold_0p3"]
    assert r["status"] == "error" and r["outcome"] == "error" and r["pins"] == {"resets_1": "error", "settled_within_3s": "error"}
    assert "KeyError" in r["problems"][0]


def test_the_settle_time_in_the_results_counts_from_the_window_end(good_report):
    _, report = good_report
    r = by_name(report)["imu_hold_0p45"]  # window 1.0 .. 1.45 s; the fake skips the frames of the gap, the first estimate is at 1.7 s
    assert r["settled_after_end_s"] == pytest.approx(0.25, abs=1e-6)  # (from the window start it would be 0.7)


def test_an_exit_2_leaves_neither_old_results_nor_old_files(tmp_path, suite_env, capsys):
    rec, build = write_recording(tmp_path)
    only(suite_env, "control_nothing")
    assert run_suite(rec, build) == 0
    out = rec / "scenarios" / "drops"
    (out / "runs" / "stale.txt").write_text("old")
    assert (out / "results.json").exists()
    (rec / "map" / "map.pcd").unlink()
    (rec / "map").rmdir()  # a refusal after the marker check
    assert run_suite(rec, build) == 2
    assert not (out / "results.json").exists() and not (out / "runs" / "stale.txt").exists()
    assert "map is missing" in capsys.readouterr().err


def test_a_replay_gets_the_exact_first_pose_and_the_recordings_map(tmp_path, suite_env):
    # the fake replay exits 2 for another pose or another map directory, so a suite that passes handed over both
    rec, build = write_recording(tmp_path)
    only(suite_env, "control_nothing")
    assert run_suite(rec, build) == 0


# --- the yard profile (docs/sim_eval.md, "Drops in the yard") ---------------------------------------------------------

YARD_SEGMENTS = sdf_segments(drops.YARD)
YARD_PLACES = {"hold": Decimal("1.0"), "ramp": Decimal("3.495"), "straight": Decimal("12.0"), "turn": Decimal("21.995"),
               "slalom": Decimal("43.995")}  # at the offset 0.005 s
ROOM_LIST = [  # literal, written from main (0ab8022) before the profile table existed: (name, tool_args, on_imu_gap, pins)
    ('control_nothing', [], 'reset', []),
    ('imu_hold_0p02', ['--drop-imu', '1.0:0.02'], 'reset', ['exit_0', 'resets_0']),
    ('imu_hold_0p1', ['--drop-imu', '1.0:0.1'], 'reset', ['resets_1', 'settled_within_3s']),
    ('imu_hold_0p3', ['--drop-imu', '1.0:0.3'], 'reset', ['resets_1', 'settled_within_3s']),
    ('imu_hold_0p45', ['--drop-imu', '1.0:0.45'], 'reset', ['resets_1', 'settled_within_3s']),
    ('imu_hold_0p6', ['--drop-imu', '1.0:0.6'], 'reset', ['exit_3']),
    ('imu_hold_2p0', ['--drop-imu', '1.0:2.0'], 'reset', ['exit_3']),
    ('imu_slalom_0p02', ['--drop-imu', '8.989:0.02'], 'reset', ['exit_0', 'resets_0']),
    ('imu_slalom_0p1', ['--drop-imu', '8.949:0.1'], 'reset', ['resets_1', 'settled_within_3s']),
    ('imu_slalom_0p3', ['--drop-imu', '8.849:0.3'], 'reset', ['resets_1', 'settled_within_3s']),
    ('imu_slalom_0p45', ['--drop-imu', '8.774:0.45'], 'reset', ['resets_1', 'settled_within_3s']),
    ('imu_slalom_0p6', ['--drop-imu', '8.699:0.6'], 'reset', ['exit_3']),
    ('imu_slalom_2p0', ['--drop-imu', '7.999:2.0'], 'reset', ['exit_3']),
    ('imu_turn_0p02', ['--drop-imu', '16.489:0.02'], 'reset', ['exit_0', 'resets_0']),
    ('imu_turn_0p1', ['--drop-imu', '16.449:0.1'], 'reset', ['resets_1', 'settled_within_3s']),
    ('imu_turn_0p3', ['--drop-imu', '16.349:0.3'], 'reset', ['resets_1', 'settled_within_3s']),
    ('imu_turn_0p45', ['--drop-imu', '16.274:0.45'], 'reset', ['resets_1', 'settled_within_3s']),
    ('imu_turn_0p6', ['--drop-imu', '16.199:0.6'], 'reset', ['exit_3']),
    ('imu_turn_2p0', ['--drop-imu', '15.499:2.0'], 'reset', ['exit_3']),
    ('imu_t20_0p02', ['--drop-imu', '20.0:0.02'], 'reset', ['exit_0', 'resets_0']),
    ('imu_t20_0p1', ['--drop-imu', '20.0:0.1'], 'reset', ['resets_1', 'settled_within_3s']),
    ('imu_t20_0p3', ['--drop-imu', '20.0:0.3'], 'reset', ['resets_1', 'settled_within_3s']),
    ('imu_t20_0p45', ['--drop-imu', '20.0:0.45'], 'reset', ['resets_1', 'settled_within_3s']),
    ('imu_t20_0p6', ['--drop-imu', '20.0:0.6'], 'reset', ['exit_3']),
    ('imu_t20_2p0', ['--drop-imu', '20.0:2.0'], 'reset', ['exit_3']),
    ('abort_t20_0p3', ['--drop-imu', '20.0:0.3'], 'abort', ['exit_3']),
    ('frames_slalom_1', ['--drop-frames', '8.999:1'], 'reset', ['evaluate_pass', 'resets_0']),
    ('frames_slalom_5', ['--drop-frames', '8.999:5'], 'reset', []),
    ('frames_slalom_10', ['--drop-frames', '8.999:10'], 'reset', []),
    ('frames_slalom_30', ['--drop-frames', '8.999:30'], 'reset', []),
    ('frames_turn_1', ['--drop-frames', '16.499:1'], 'reset', ['evaluate_pass', 'resets_0']),
    ('frames_turn_5', ['--drop-frames', '16.499:5'], 'reset', []),
    ('frames_turn_10', ['--drop-frames', '16.499:10'], 'reset', []),
    ('frames_turn_30', ['--drop-frames', '16.499:30'], 'reset', []),
    ('keep_2', ['--keep-every', '2'], 'reset', ['evaluate_pass', 'resets_0']),
    ('keep_3', ['--keep-every', '3'], 'reset', []),
    ('random_p10', None, 'reset', []),
    ('random_p30', None, 'reset', []),
]


def yard_gt(tmp_path, name="gt.txt", **kw):
    write_gt(tmp_path / name, gt_rows(until=60.0, segments=YARD_SEGMENTS, origin=4.0, **kw))
    return str(tmp_path / name)


def test_the_room_cases_are_the_literal_list_of_main():
    places = {"hold": Decimal("1.0"), "slalom": Decimal("8.999"), "turn": Decimal("16.499"), "t20": Decimal("20.0")}
    for profile in (None, drops.PROFILES[drops.ROOM]):
        assert [(c["name"], c["tool_args"], c["on_imu_gap"], c["pins"]) for c in drops.make_cases(places, "60.0", profile)] == ROOM_LIST


@pytest.mark.parametrize("world", [drops.ROOM, drops.YARD])
def test_the_profile_table_follows_the_segment_list_of_its_world_file(world):
    profile, segs = drops.PROFILES[world], sdf_segments(world)
    start = [sum(s[0] for s in segs[:i]) for i in range(len(segs))]
    ramp, bump, sine = (next(i for i, s in enumerate(segs) if test(s)) for test in
                        (lambda s: s[2] > s[1], lambda s: s[3] and s[3][0] == "bump", lambda s: s[3] and s[3][0] == "sine"))
    centre = lambda i: Decimal(str(start[i] + segs[i][0] / 2))
    assert start[ramp] == drops.RAMP_START_S and profile["ramp"] == (segs[ramp][2], segs[ramp][0])
    assert profile["turn_bump_half_s"] == segs[bump][0] / 2
    assert profile["segment_time_s"]["turn"] == centre(bump) and profile["segment_time_s"]["slalom"] == centre(sine)
    assert profile["segment_time_s"].get("ramp", centre(ramp)) == centre(ramp)
    longest = float(max(Decimal(d) for d in drops.RESET_DURATIONS))
    for name, at in ((n, float(v)) for n, v in profile["fixed_place_s"].items()):  # the window of a reset case lies inside one segment, straight unless the hold
        i = max(i for i in range(len(segs)) if start[i] <= at)
        assert at + longest <= start[i] + segs[i][0] and segs[i][1] == segs[i][2] and (name == "hold" or segs[i][3] is None)
    assert set(profile["places"]) == set(profile["fixed_place_s"]) | set(profile["segment_time_s"])
    assert set(profile["centred"]) | set(profile["frames"]) <= set(profile["places"]) and profile["abort"][0] in profile["fixed_place_s"]


def test_the_yard_cases_have_these_arguments_at_the_offset_of_5_ms():
    cases = {c["name"]: c for c in drops.make_cases(YARD_PLACES, "60.0", drops.PROFILES[drops.YARD])}
    assert len(cases) == 44 and cases["control_nothing"]["tool_args"] == []
    starts = {"hold": ["1.0"] * 6, "straight": ["12.0"] * 6, "ramp": ["3.485", "3.445", "3.345", "3.27", "3.195", "2.495"],
              "turn": ["21.985", "21.945", "21.845", "21.77", "21.695", "20.995"],
              "slalom": ["43.985", "43.945", "43.845", "43.77", "43.695", "42.995"]}
    for place, at in starts.items():
        for dur, start in zip(drops.IMU_DURATIONS, at):
            assert cases[f"imu_{place}_{drops.tag(dur)}"]["tool_args"] == ["--drop-imu", f"{start}:{dur}"]
    assert cases["abort_straight_0p3"]["tool_args"] == ["--drop-imu", "12.0:0.3"] and cases["abort_straight_0p3"]["on_imu_gap"] == "abort"
    assert [n for n in cases if n.startswith("frames")] == [f"frames_{p}_{n}" for p in ("turn", "slalom") for n in (1, 5, 10, 30)]
    assert cases["frames_turn_5"]["tool_args"] == ["--drop-frames", "21.995:5"]
    assert cases["frames_slalom_30"]["tool_args"] == ["--drop-frames", "43.995:30"]
    for place in drops.PROFILES[drops.YARD]["places"]:  # the pins of the room, at every place (the ramp's settle pin stays on)
        assert cases[f"imu_{place}_0p02"]["pins"] == ["exit_0", "resets_0"] and cases[f"imu_{place}_2p0"]["pins"] == ["exit_3"]
        assert cases[f"imu_{place}_0p45"]["pins"] == ["resets_1", "settled_within_3s"]


def test_the_yard_places_are_measured_from_the_ground_truth(tmp_path):
    offset, places, guard = drops.measure_places(yard_gt(tmp_path), 0)
    assert abs(offset) <= Decimal("0.01")
    assert places == {"hold": Decimal("1.0"), "straight": Decimal("12.0"), "ramp": Decimal("3.5") - offset,
                      "turn": Decimal("22.0") - offset, "slalom": Decimal("44.0") - offset}
    assert abs(guard["yaw_rate_peak_s"] - 22.0) <= 0.1


def test_the_world_is_chosen_by_the_first_position_and_any_other_start_is_refused(tmp_path):
    write_gt(tmp_path / "room.txt", gt_rows(0.0))
    assert drops.choose_profile(str(tmp_path / "room.txt"))[0] == drops.ROOM
    assert drops.choose_profile(yard_gt(tmp_path))[0] == drops.YARD
    for origin in (5.0, 3.5):
        write_gt(tmp_path / "other.txt", gt_rows(0.0, origin=origin))
        for call in (drops.choose_profile, lambda path: drops.measure_places(path, 0)):
            with pytest.raises(drops.SuiteError, match="no known world"):
                call(str(tmp_path / "other.txt"))


def test_a_yard_recording_with_the_room_profile_is_refused_before_any_place_is_derived(tmp_path):
    with pytest.raises(drops.SuiteError, match="does not follow the scripted profile"):
        drops.measure_places(yard_gt(tmp_path), 0, drops.PROFILES[drops.ROOM])


def test_the_yard_suite_records_the_profile_and_the_ramp_error_and_the_room_report_has_neither(tmp_path, suite_env, good_report):
    rec, build = write_recording(tmp_path, frames=601, segments=YARD_SEGMENTS, origin=4.0)
    only(suite_env, "control_nothing", "imu_ramp_0p3", "imu_turn_0p3", "imu_straight_0p02")
    assert run_suite(rec, build) == 0
    report = load_report(rec)
    results = by_name(report)
    assert report["places"]["profile"] == drops.YARD and list(report["places"]["since_first_frame_s"]) == [
        "hold", "straight", "ramp", "turn", "slalom"]
    assert results["imu_ramp_0p3"]["start_s"] == "3.349" and results["imu_turn_0p3"]["start_s"] == "21.849"
    assert results["imu_ramp_0p3"]["error_after_end_m"] == pytest.approx(0.001, abs=1e-6)
    assert all("error_after_end_m" not in r for n, r in results.items() if n != "imu_ramp_0p3")
    room = good_report[1]
    assert "profile" not in room["places"] and not any("error_after_end_m" in r for r in room["results"])


def test_the_ramp_error_is_that_of_the_first_estimate_at_or_after_the_window_end(tmp_path, suite_env):
    # an error that grows with the stamp, and a replay that estimates inside the window (no gap rule): the first estimate
    # at or after the end (3.349 + 0.3 s) is at 3.7 s; neither the first estimate after the start nor the last one gives its error
    rec, build = write_recording(tmp_path, frames=601, segments=YARD_SEGMENTS, origin=4.0)
    only(suite_env, "control_nothing", "imu_ramp_0p3")
    suite_env.setenv("FAKE_STAMP_ERROR", "imu_ramp_0p3")
    suite_env.setenv("FAKE_NO_GAP_RULE", "imu_ramp_0p3")
    run_suite(rec, build)
    assert by_name(load_report(rec))["imu_ramp_0p3"]["error_after_end_m"] == pytest.approx(0.001 + 3.7e9 / 1e13, abs=1e-8)
