"""Tests of sim/scripts/basin.py with no data: the grid, the classes, the silent rule, the borders and the periods as pure functions."""
import os
import struct
import sys

import numpy as np
import pytest

REPO = os.path.join(os.path.dirname(__file__), "..", "..")
sys.path.insert(0, os.path.join(REPO, "sim", "scripts"))
import basin  # noqa: E402


def rows(errors, states=None, period=0.1):
    """frame_errors rows at 10 Hz from 0 s: (t, state, error or None)."""
    states = states or ["TRACKING"] * len(errors)
    return [(i * period, s, e) for i, (s, e) in enumerate(zip(states, errors))]


def test_the_grid_has_106_cases_with_unique_names():
    cases = basin.make_cases()
    names = [c["name"] for c in cases]
    assert len(cases) == 106 and len(set(names)) == 106
    groups = {g: sum(c["group"] == g for c in cases) for g in ("exact", "axis", "plane", "repeat", "search")}
    assert groups == {"exact": 1, "axis": 32, "plane": 64, "repeat": 1, "search": 8}
    by = {c["name"]: c for c in cases}
    assert by["y_m0p75"]["dy"] == -0.75 and by["y_m0p75"]["series"] == "y-" and by["y_m0p75"]["offset"] == 0.75
    assert by["xy_1p5_m2"]["dx"] == 1.5 and by["xy_1p5_m2"]["dy"] == -2.0
    assert by["y_1_again"]["dy"] == 1.0 and not by["y_1_again"]["yaw_search"]
    search = by["search_y_m2_mt2.25"]
    assert search["yaw_search"] and search["max_translation"] == 2.25 and search["dy"] == -2.0 and search["source"] == "y_m2"
    assert by["search_y_1_mt0"]["max_translation"] == 0.0
    assert all(c["end_s"] is None for c in cases)


def test_frame_errors_pair_within_10_ms_and_leave_frames_without_pose_empty():
    frames = [{"stamp_ns": "0", "result": "skipped_no_imu", "state": "INITIALIZING"},
              {"stamp_ns": "100000000", "result": "estimated", "state": "TRACKING"},
              {"stamp_ns": "200000000", "result": "estimated", "state": "TRACKING"}]
    gt_t = np.array([0.0, 0.1, 0.2])
    gt_p = np.zeros((3, 3))
    est_t = np.array([0.1, 0.2])
    est_p = np.array([[3.0, 4.0, 0.0], [0.0, 1.0, 0.0]])
    out = basin.frame_errors(frames, est_t, est_p, gt_t, gt_p)
    assert out == [(0.0, "INITIALIZING", None), (0.1, "TRACKING", 5.0), (0.2, "TRACKING", 1.0)]
    out = basin.frame_errors(frames, est_t, est_p, gt_t + 0.011, gt_p)  # 11 ms apart: no pair
    assert [e for _, _, e in out] == [None, None, None]


def test_classify_basin_late_and_wrong():
    assert basin.classify(rows([0.5] * 50 + [0.05] * 100)) == ("basin", 5.0)
    assert basin.classify(rows([0.5] * 51 + [0.05] * 100))[0] == "late"
    assert basin.classify(rows([0.05] * 100 + [0.1])) == ("wrong", None)
    assert basin.classify(rows([0.05] * 99 + [None]))[0] == "basin"  # the last frame without pose does not count
    assert basin.classify(rows([None] * 10)) == ("wrong", None)
    assert basin.classify([]) == ("wrong", None)


def test_silence_counts_frames_from_5_s_above_1_m_or_without_pose():
    errors = [0.0] * 50 + [2.5] * 100
    assert basin.silence(rows(errors)) == ("silent", 100, 1.0)
    states = ["TRACKING"] * 50 + ["TRACKING"] * 95 + ["DEGRADED"] * 5
    assert basin.silence(rows(errors, states))[0] == "silent"  # 95 % exactly
    states = ["TRACKING"] * 50 + ["TRACKING"] * 94 + ["DEGRADED"] * 6
    assert basin.silence(rows(errors, states)) == ("reported", 100, 0.94)
    early = [2.5] * 49 + [0.5] * 101  # wrong only before 5 s
    assert basin.silence(rows(early)) == ("not_judged", 0, None)
    assert basin.silence(rows([0.0] * 50 + [1.0] * 100))[0] == "not_judged"  # 1 m is not above 1 m
    assert basin.silence(rows([0.0] * 50 + [None] * 10, ["LOST"] * 60)) == ("reported", 10, 0.0)
    assert basin.silence(rows([0.0] * 50 + [None] * 9))[1] == 9 and basin.silence(rows([0.0] * 50 + [None] * 9))[0] == "not_judged"


def axis(half, offset, cls):
    return {"group": "axis", "series": half, "offset": offset, "class": cls}


def test_borders_stop_at_the_first_case_out_of_the_basin():
    records = [axis("y+", 1.0, "wrong"), axis("y+", 0.25, "basin"), axis("y+", 0.5, "basin"), axis("y+", 1.25, "basin"),
               axis("x+", 0.25, "late"), axis("x-", 0.25, "basin"), {"group": "plane", "series": None, "offset": None, "class": "wrong"}]
    out = basin.borders(records)
    assert out["y+"] == {"last_basin": 0.5, "first_other": 1.0}
    assert out["x+"] == {"last_basin": None, "first_other": 0.25}
    assert out["x-"] == {"last_basin": 0.25, "first_other": None}
    assert out["y-"] == {"last_basin": None, "first_other": None}


def test_periods_need_a_local_maximum_at_least_twice_the_median_from_0p5_m():
    values = [0.1] * len(basin.SHIFTS)
    i25 = int(round(2.5 / 0.05))
    values[0] = 1.0  # the zero shift is not a period
    values[i25] = 0.2  # twice the median exactly
    values[5] = 0.9  # 0.25 m: below PERIOD_FROM
    found, median = basin.periods(values)
    assert found == [2.5] and median == pytest.approx(0.1)
    values[i25] = 0.19
    assert basin.periods(values)[0] == []
    values[i25 - 1] = values[i25] = values[i25 + 1] = 0.3  # a plateau: its middle
    assert basin.periods(values)[0] == [2.5]
    values[i25 + 1] = 0.1  # two equal values: the lower shift
    values[i25] = values[i25 - 1]
    assert basin.periods(values)[0] == [2.45]


def test_matches_period_on_the_largest_component():
    found = {"x": [2.5], "y": [2.5, 3.0]}
    assert basin.matches_period([0.02, 2.51, 0.0], found) == ("y", 2.5)
    assert basin.matches_period([-2.59, 0.3, 0.0], found) == ("x", 2.5)
    assert basin.matches_period([2.61, 0.0, 0.0], found) is None
    assert basin.matches_period([0.0, 2.93, 0.0], found) == ("y", 3.0)


def test_option_change_on_class_or_final_error():
    plain = {"class": "wrong", "final_error_xyz": [0.0, 2.5, 0.0]}
    assert not basin.option_change({"class": "wrong", "final_error_xyz": [0.0, 2.45, 0.05]}, plain)
    assert basin.option_change({"class": "wrong", "final_error_xyz": [0.0, 2.38, 0.0]}, plain)
    assert basin.option_change({"class": "basin", "final_error_xyz": [0.0, 0.0, 0.0]}, plain)
    assert basin.option_change({"class": "wrong", "final_error_xyz": None}, plain)  # rejected: no estimate


def test_judge_fails_on_broken_runs_a_bad_exact_or_a_nondeterministic_y_1():
    good = [{"name": "exact", "outcome": "pass", "class": "basin", "max_error_from_5s": 0.01},
            {"name": "y_1", "outcome": "inaccurate", "class": "wrong"},
            {"name": "s", "outcome": "rejected_out_of_range", "class": "wrong"},
            {"name": "y_1_again", "outcome": "inaccurate", "class": "wrong", "diffs": []}]
    assert basin.judge(good) == []
    assert basin.judge([dict(good[0], max_error_from_5s=0.05)] + good[1:])
    assert basin.judge(good[:3] + [dict(good[3], diffs=["frames.csv: column state differs in 1 rows"])])
    assert basin.judge(good + [{"name": "t", "outcome": "timeout", "class": "wrong"}])
    assert basin.judge(good + [{"name": "t", "outcome": "exit3", "class": "wrong"}])


def test_pcd_reader_and_overlap_find_a_2p5_m_repeat(tmp_path):
    # two walls 2.5 m apart along y, points every 0.02 m along x and z; and floor points that must be ignored
    xs, zs = np.arange(0, 4, 0.02), np.arange(0.4, 2.0, 0.1)
    walls = np.array([[x, y, z] for y in (0.0, 2.5) for x in xs for z in zs])
    floor = np.array([[x, y, 0.0] for x in xs for y in np.arange(0, 4, 0.02)])
    points = np.vstack([walls, floor])
    path = tmp_path / "map.pcd"
    header = (f"# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 8 8 8\nTYPE F F F\nCOUNT 1 1 1\nWIDTH {len(points)}\nHEIGHT 1\n"
              f"VIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(points)}\nDATA binary\n")
    path.write_bytes(header.encode() + struct.pack(f"<{points.size}d", *points.ravel()))
    read = basin.read_pcd_xyz(str(path))
    assert read.shape == points.shape and np.allclose(read, points)
    curve = basin.overlap_curve(read, 1)
    i25 = int(round(2.5 / 0.05))
    assert curve[0] == 1.0 and curve[i25] == pytest.approx(0.5) and curve[i25 + 4] == 0.0 and curve[i25 - 4] == 0.0
    assert basin.periods(curve)[0] == [2.5]
