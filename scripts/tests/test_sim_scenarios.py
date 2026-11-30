"""Tests of sim/scripts/scenarios.py with no data: pure functions, and the whole suite against a fake replay tool."""
import json
import os
import re
import stat
import sys
import textwrap

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

REPO = os.path.join(os.path.dirname(__file__), "..", "..")
sys.path.insert(0, os.path.join(REPO, "sim", "scripts"))
import scenarios  # noqa: E402


def rec(name, outcome="pass", group="axis", series=None, offset=None, ate=0.01, **extra):
    axis = scenarios.SERIES_AXIS.get(series)
    return {"name": name, "group": group, "series": series, "axis": axis, "offset": offset, "outcome": outcome,
            "ate_trans_max_m": ate, "error": None, **extra}


def axis_records(outcomes_by_series):
    """{series: [(offset, outcome), ...]} -> records, plus a passing exact pose and a negative control."""
    records = [rec("exact", group="exact", ate=0.005)]
    for series, rows in outcomes_by_series.items():
        for offset, outcome in rows:
            records.append(rec(f"{series}_{offset:g}", outcome, series=series, offset=offset))
    records.append(rec("negative_control", "inaccurate", group="control", ate=0.5))
    return records


FULL_GOOD = {
    "x": [(0.5, "pass"), (2.0, "pass"), (6.0, "lost")],
    "y": [(0.5, "pass"), (2.0, "pass"), (6.0, "inaccurate")],
    "yaw+": [(5.0, "pass"), (20.0, "pass"), (30.0, "lost")],
    "yaw-": [(-5.0, "pass"), (-20.0, "pass"), (-30.0, "lost")],
    "z": [(0.2, "pass"), (1.0, "inaccurate")],
    "roll": [(2.0, "pass"), (5.0, "lost")],
}


# --- offset_pose -----------------------------------------------------------------------------------------

def test_offset_pose_moves_in_the_world_frame():
    pose = scenarios.offset_pose([3.0, 3.0, 1.0], [0, 0, 0, 1], dx=1.0, dy=-2.0, dz=0.5)
    assert pose[:3] == pytest.approx([4.0, 1.0, 1.5])
    assert pose[3:] == pytest.approx([0, 0, 0, 1])


def test_offset_pose_yaw_is_about_the_world_z_axis():
    # A base orientation that is not level: a world-z yaw and a body-axis yaw differ
    base = Rotation.from_euler("xyz", [10, 20, 30], degrees=True)
    pose = scenarios.offset_pose([0, 0, 0], base.as_quat(), yaw_deg=40.0)
    expected = Rotation.from_euler("z", 40.0, degrees=True) * base
    assert Rotation.from_quat(pose[3:]).as_matrix() == pytest.approx(expected.as_matrix(), abs=1e-12)
    body = base * Rotation.from_euler("z", 40.0, degrees=True)
    assert not np.allclose(Rotation.from_quat(pose[3:]).as_matrix(), body.as_matrix(), atol=1e-3)


def test_offset_pose_roll_and_yaw_angles_come_out_as_given():
    pose = scenarios.offset_pose([0, 0, 0], [0, 0, 0, 1], yaw_deg=-15.0, roll_deg=5.0)
    rotation = Rotation.from_quat(pose[3:])
    assert rotation.magnitude() > 0
    yaw, _, roll = rotation.as_euler("zyx", degrees=True)
    assert yaw == pytest.approx(-15.0, abs=0.5)
    assert roll == pytest.approx(5.0, abs=0.5)


# --- the grid ---------------------------------------------------------------------------------------------

def test_the_grid_is_as_designed():
    cases = scenarios.offset_cases()
    names = [c["name"] for c in cases]
    assert len(names) == len(set(names))
    by_series = {}
    for c in cases:
        if c["group"] == "axis":
            by_series.setdefault(c["series"], []).append(c["offset"])
    assert by_series["x"] == [0.25, 0.5, 1.0, 1.5, 2.0, 3.0, 4.0, 6.0]
    assert by_series["y"] == by_series["x"]
    assert by_series["yaw+"] == [5.0, 10.0, 15.0, 20.0, 30.0, 45.0, 60.0, 90.0, 180.0]
    assert by_series["yaw-"] == [-5.0, -10.0, -15.0, -20.0, -30.0]
    assert by_series["z"] == [0.2, 0.5, 1.0]
    assert by_series["roll"] == [2.0, 5.0]
    groups = [c["group"] for c in cases]
    assert groups.count("exact") == 1 and groups.count("cross") == 16 and groups.count("search") == 15
    assert len(cases) == 67
    search = [c for c in cases if c["group"] == "search"]
    assert all(c["yaw_search"] for c in search)
    assert sorted({c["max_translation"] for c in search}) == [0.0, 2.5]
    assert all(c["end_s"] == 25.0 for c in cases)


def test_each_case_changes_only_its_own_axis():
    for c in scenarios.offset_cases():
        if c["group"] != "axis":
            continue
        moved = {"x": c["dx"], "y": c["dy"], "z": c["dz"], "yaw": c["yaw_deg"], "roll": c["roll_deg"]}
        assert moved[c["axis"]] == c["offset"], c["name"]
        assert all(v == 0.0 for k, v in moved.items() if k != c["axis"]), c["name"]


# --- config ------------------------------------------------------------------------------------------------

def test_set_config_values_replaces_each_key_once():
    text = '{\n  "a": false,\n  "b": 180.0,\n  "c": 0.0\n}\n'
    new = scenarios.set_config_values(text, {"a": True, "b": 90.0, "c": 2.5})
    assert json.loads(new) == {"a": True, "b": 90.0, "c": 2.5}
    assert new.count("\n") == text.count("\n")


def test_set_config_values_refuses_a_missing_or_repeated_key():
    with pytest.raises(RuntimeError, match="0 times"):
        scenarios.set_config_values('{"a": 1}', {"b": 2})
    with pytest.raises(RuntimeError, match="2 times"):
        scenarios.set_config_values('{"a": 1, "x": {"a": 2}}', {"a": 3})


def test_the_recorded_config_has_every_key_the_search_sets():
    path = os.path.join(REPO, "glim_localization", "config", "config_odometry_localization_cpu.json")
    text = open(path).read()
    new = scenarios.set_config_values(text, {
        "init_yaw_search": True, "init_yaw_search_range_deg": 180.0, "init_yaw_search_step_deg": 15.0,
        "init_yaw_search_max_translation": 2.5})
    # The config is JSON with comments (not parseable by json): check the lines
    for line in ('"init_yaw_search": true,', '"init_yaw_search_range_deg": 180.0,', '"init_yaw_search_step_deg": 15.0,',
                 '"init_yaw_search_max_translation": 2.5,'):
        assert line in new
    assert new.count("\n") == text.count("\n")


def test_tree_sha256_covers_names_and_contents(tmp_path):
    (tmp_path / "a").mkdir()
    (tmp_path / "a" / "f").write_text("1")
    first = scenarios.tree_sha256(str(tmp_path))
    assert first == scenarios.tree_sha256(str(tmp_path))
    (tmp_path / "a" / "f").write_text("2")
    second = scenarios.tree_sha256(str(tmp_path))
    (tmp_path / "a" / "f").rename(tmp_path / "a" / "g")
    assert len({first, second, scenarios.tree_sha256(str(tmp_path))}) == 3


# --- analysis ------------------------------------------------------------------------------------------------

def test_a_good_sweep_passes_and_reports_the_limits():
    summary, failures = scenarios.analyze(axis_records(FULL_GOOD))
    assert failures == []
    assert summary["series"]["x"] == {"limit": 2.0, "first_fail": 6.0, "non_monotone": []}
    assert summary["series"]["yaw-"]["limit"] == 20.0
    assert summary["series"]["z"]["limit"] == 0.2
    assert summary["wrong_convergence"] == ["y_6", "z_1"]
    assert summary["non_monotone"] == []


def test_the_largest_offset_passing_is_a_grid_that_does_not_reach_the_boundary():
    grid = dict(FULL_GOOD, x=[(0.5, "pass"), (2.0, "pass"), (6.0, "pass")])
    _, failures = scenarios.analyze(axis_records(grid))
    assert any("axis x: grid does not reach the boundary" in f and "largest" in f for f in failures)


def test_the_smallest_offset_failing_is_a_grid_that_does_not_reach_the_boundary():
    grid = dict(FULL_GOOD, roll=[(2.0, "inaccurate"), (5.0, "lost")])
    _, failures = scenarios.analyze(axis_records(grid))
    assert any("axis roll: grid does not reach the boundary" in f and "smallest" in f for f in failures)


def test_yaw_is_checked_over_both_signs():
    # Neither side fails at the largest magnitude (30): the axis does not reach the boundary
    grid = dict(FULL_GOOD, **{"yaw+": [(5.0, "pass"), (30.0, "pass")], "yaw-": [(-5.0, "pass"), (-30.0, "pass")]})
    _, failures = scenarios.analyze(axis_records(grid))
    assert any("axis yaw: grid does not reach the boundary" in f for f in failures)


def test_a_pass_beyond_a_failure_is_non_monotone():
    grid = dict(FULL_GOOD, x=[(0.5, "pass"), (1.0, "inaccurate"), (2.0, "pass"), (6.0, "lost")])
    summary, failures = scenarios.analyze(axis_records(grid))
    assert failures == []
    assert summary["series"]["x"] == {"limit": 0.5, "first_fail": 1.0, "non_monotone": ["x_2"]}
    assert summary["non_monotone"] == ["x_2"]


def test_wrong_convergences_are_listed_by_name_in_every_group():
    records = axis_records(FULL_GOOD)
    records.append(rec("cross_x1_yaw10", "inaccurate", group="cross"))
    records.append(rec("search_x4_yaw30", "inaccurate", group="search"))
    summary, _ = scenarios.analyze(records)
    assert summary["wrong_convergence"] == ["y_6", "z_1", "cross_x1_yaw10", "search_x4_yaw30"]


def test_the_exact_pose_must_pass_below_five_centimeters():
    for ate, outcome in ((0.06, "pass"), (0.01, "inaccurate")):
        records = axis_records(FULL_GOOD)
        records[0] = rec("exact", outcome, group="exact", ate=ate)
        _, failures = scenarios.analyze(records)
        assert any(f.startswith("exact pose") for f in failures), (ate, outcome)


def test_the_negative_control_must_be_inaccurate():
    for outcome in ("pass", "lost"):
        records = axis_records(FULL_GOOD)
        records[-1] = rec("negative_control", outcome, group="control")
        _, failures = scenarios.analyze(records)
        assert any(f.startswith("negative control") for f in failures)
    _, failures = scenarios.analyze(axis_records(FULL_GOOD)[:-1])
    assert any("missing" in f for f in failures)


def test_an_error_or_timeout_is_a_failure_and_not_an_outcome():
    grid = dict(FULL_GOOD, x=[(0.5, "pass"), (2.0, "timeout"), (6.0, "lost")])
    summary, failures = scenarios.analyze(axis_records(grid))
    assert "x_2: timeout" in failures
    assert summary["series"]["x"]["limit"] == 0.5


def test_boundary_cases_are_the_last_pass_and_the_first_failure_of_x_y_and_yaw():
    records = axis_records(FULL_GOOD)
    by_name = {c["name"]: c for c in scenarios.offset_cases()}
    by_name.update({r["name"]: {"name": r["name"], "end_s": 25.0} for r in records})
    picked = scenarios.boundary_cases(records, by_name)
    assert [(c["source"], c["end_s"]) for c in picked] == [
        ("x_2", None), ("x_6", None), ("y_2", None), ("y_6", None), ("yaw+_20", None), ("yaw+_30", None)]
    assert [c["name"] for c in picked][0] == "x_2_full"


def test_boundary_cases_refuse_a_series_without_a_boundary():
    records = axis_records(dict(FULL_GOOD, y=[(0.5, "pass"), (6.0, "pass")]))
    with pytest.raises(ValueError, match="series y"):
        scenarios.boundary_cases(records, {})


# --- the whole suite against a fake replay tool ---------------------------------------------------------------

FAKE_REPLAY = textwrap.dedent('''\
    #!{python}
    """A stand-in for glim_localization_replay: converges to the ground truth within limits of the offset."""
    import json, os, sys
    import numpy as np
    from scipy.spatial.transform import Rotation

    argv = sys.argv[1:]
    opt = {{}}
    for i, a in enumerate(argv):
        if a.startswith("--"):
            opt[a] = argv[i + 1:]
    data, out = opt["--data"][0], opt["--out"][0]
    pose = [float(v) for v in opt["--init-pose"][:7]]
    end = float(opt["--end"][0]) if "--end" in opt else None
    search = '"init_yaw_search": true' in open(os.path.join(opt["--config"][0], "config_odometry_localization_cpu.json")).read()
    gt = [l.split() for l in open(os.path.join(data, "traj_gt.txt")) if l.strip() and not l.startswith("#")]
    g0 = np.array([float(v) for v in gt[0][1:8]])
    d = np.array(pose[:3]) - g0[:3]
    rel = (Rotation.from_quat(pose[3:]) * Rotation.from_quat(g0[3:]).inv()).as_rotvec(degrees=True)
    shift = 0.0
    if not search:
        if abs(rel[2]) > 20.0:
            print("the odometry is LOST")
            sys.exit(1)
        if max(abs(d[0]), abs(d[1])) > 2.0 or abs(d[2]) > 0.5 or abs(rel[0]) > 3.0:
            shift = 0.5  # a wrong convergence: exit 0 and a constant error
    os.makedirs(out)
    json.dump(argv, open(os.path.join(out, "argv.json"), "w"))
    rows = [r for r in gt if end is None or float(r[0]) <= end]
    with open(os.path.join(out, "traj_localization.txt"), "w") as f:
        for r in rows:
            f.write(" ".join([r[0], f"{{float(r[1]) + shift + 0.001:.9f}}", *r[2:]]) + "\\n")
    with open(os.path.join(out, "frames.csv"), "w") as f:
        f.write("stamp_ns,result,state,inlier_ratio,t_load_ms,t_preprocess_ms,t_odometry_ms\\n")
        for r in rows:
            f.write(f"{{round(float(r[0]) * 1e9)}},estimated,TRACKING,0.97,1,1,1\\n")
    json.dump({{"num_frames": len(rows), "tracking_ratio": 1.0, "min_tracking_ratio": 0.9}}, open(os.path.join(out, "summary.json"), "w"))
''')


def write_recording(tmp_path):
    rec_dir = tmp_path / "rec"
    (rec_dir / "dataset").mkdir(parents=True)
    (rec_dir / "map").mkdir()
    (rec_dir / "config").mkdir()
    (rec_dir / ".sim_eval_out").write_text("marker\n")
    (rec_dir / "dataset" / "meta.json").write_text("{}")
    (rec_dir / "map" / "map_index.json").write_text("{}")
    cfg = os.path.join(REPO, "glim_localization", "config", "config_odometry_localization_cpu.json")
    (rec_dir / "config" / "config_odometry_localization_cpu.json").write_text(open(cfg).read())
    with open(rec_dir / "dataset" / "traj_gt.txt", "w") as f:
        for t in np.arange(0.0, 10.0, 0.1):
            f.write(f"{t:.9f} {3.0 + 2.0 * t:.9f} 3.0 1.0 0 0 0 1\n")
    build = tmp_path / "build"
    (build / "tools").mkdir(parents=True)
    tool = build / "tools" / "glim_localization_replay"
    tool.write_text(FAKE_REPLAY.format(python=sys.executable))
    tool.chmod(tool.stat().st_mode | stat.S_IXUSR)
    return rec_dir, build


@pytest.fixture
def small_grid(monkeypatch):
    monkeypatch.setattr(scenarios, "TRANSLATIONS", (0.5, 3.0))
    monkeypatch.setattr(scenarios, "YAWS", (10.0, 30.0))
    monkeypatch.setattr(scenarios, "YAWS_ONE_SIGN", ())
    monkeypatch.setattr(scenarios, "CROSS_TRANSLATIONS", (1.0,))
    monkeypatch.setattr(scenarios, "CROSS_YAWS", (10.0,))
    monkeypatch.setattr(scenarios, "ZS", (0.2, 1.0))
    monkeypatch.setattr(scenarios, "ROLLS", (2.0, 5.0))
    monkeypatch.setattr(scenarios, "SEARCH_YAWS", (90.0,))
    monkeypatch.setattr(scenarios, "SEARCH_TRANSLATIONS", (0.0, 4.0))


def run_suite(rec_dir, build, suite):
    return scenarios.main([str(rec_dir), suite, "--build-dir", str(build), "--jobs", "2", "--timeout", "120"])


def test_the_offsets_suite_end_to_end(tmp_path, small_grid, capsys):
    rec_dir, build = write_recording(tmp_path)
    assert run_suite(rec_dir, build, "offsets") == 0
    report = json.load(open(rec_dir / "scenarios" / "offsets" / "results.json"))
    assert (rec_dir / "scenarios" / "offsets" / "results.md").is_file()
    assert report["failures"] == []
    assert re.fullmatch("[0-9a-f]{64}", report["dataset_sha256"])
    by_name = {r["name"]: r for r in report["results"]}
    # The offset reaches the replay: the fake tool decides by the pose it is given
    assert by_name["x_0p5"]["outcome"] == "pass" and by_name["x_3"]["outcome"] == "inaccurate"
    assert by_name["yaw_30"]["outcome"] == "lost" and by_name["yaw_m10"]["outcome"] == "pass"
    assert by_name["z_1"]["outcome"] == "inaccurate" and by_name["roll_5"]["outcome"] == "inaccurate"
    assert by_name["search_x4_yaw90"]["outcome"] == "pass"  # the search config is used
    assert by_name["exact"]["ate_trans_max_m"] < 0.05
    assert by_name["x_3"]["init_pose"][0] == pytest.approx(6.0)
    control = by_name["negative_control"]
    assert control["outcome"] == "inaccurate" and control["ate_trans_max_m"] == pytest.approx(0.5, abs=0.01)
    assert report["summary"]["series"]["x"] == {"limit": 0.5, "first_fail": 3.0, "non_monotone": []}
    assert "x_3" in report["summary"]["wrong_convergence"]
    assert (rec_dir / "scenarios" / "offsets" / "runs" / "x_3" / "frames.csv").is_file()
    # The case ran with --end 25 (the fake data has 10 s: all rows), the config of the search has the key on
    cfg = (rec_dir / "scenarios" / "offsets" / "config_search_mt0" / "config_odometry_localization_cpu.json").read_text()
    assert '"init_yaw_search": true,' in cfg
    assert "FAIL" not in capsys.readouterr().err
    argv = json.load(open(rec_dir / "scenarios" / "offsets" / "runs" / "x_0p5" / "argv.json"))
    assert argv[argv.index("--end") + 1] == "25"
    assert argv[argv.index("--config") + 1] == str(rec_dir / "config")
    assert argv[argv.index("--map") + 1] == str(rec_dir / "map")
    search_argv = json.load(open(rec_dir / "scenarios" / "offsets" / "runs" / "search_x4_yaw90_mt2.5" / "argv.json"))
    assert search_argv[search_argv.index("--config") + 1].endswith("config_search_mt2.5")

    # boundary_full: the same recording, no --end, the outcomes compared with the 25 s ones
    assert run_suite(rec_dir, build, "boundary_full") == 0
    full = json.load(open(rec_dir / "scenarios" / "boundary_full" / "results.json"))
    assert [c["source"] for c in full["full_length"]] == ["x_0p5", "x_3", "y_0p5", "y_3", "yaw_10", "yaw_30"]
    assert full["changed"] == []
    assert all(r["end_s"] is None for r in full["results"])
    argv = json.load(open(rec_dir / "scenarios" / "boundary_full" / "runs" / "x_3_full" / "argv.json"))
    assert "--end" not in argv


def test_the_offsets_suite_fails_when_the_grid_does_not_reach_the_boundary(tmp_path, small_grid, monkeypatch, capsys):
    rec_dir, build = write_recording(tmp_path)
    monkeypatch.setattr(scenarios, "TRANSLATIONS", (0.5, 1.0))  # the fake tool converges up to 2 m
    assert run_suite(rec_dir, build, "offsets") == 1
    assert "axis x: grid does not reach the boundary" in capsys.readouterr().err
    assert (rec_dir / "scenarios" / "offsets" / "results.json").is_file()


def test_the_suite_refuses_a_directory_that_is_not_a_recording(tmp_path, small_grid, capsys):
    rec_dir, build = write_recording(tmp_path)
    (rec_dir / ".sim_eval_out").unlink()
    assert run_suite(rec_dir, build, "offsets") == 2
    assert ".sim_eval_out is missing" in capsys.readouterr().err


def test_boundary_full_needs_the_offsets_results(tmp_path, small_grid, capsys):
    rec_dir, build = write_recording(tmp_path)
    assert run_suite(rec_dir, build, "boundary_full") == 2
    assert "run the offsets suite first" in capsys.readouterr().err
