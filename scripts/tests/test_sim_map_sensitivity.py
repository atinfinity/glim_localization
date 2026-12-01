"""Tests of sim/scripts/map_sensitivity.py with no simulator: the case table, the derived config, the verdict and
tile-reading rules on fake inputs, the recording check, and the whole run against a fake compiler, replay and evaluation."""
import csv
import json
import os
import sys

import pytest

REPO = os.path.join(os.path.dirname(__file__), "..", "..")
sys.path.insert(0, os.path.join(REPO, "sim", "scripts"))
import map_sensitivity as ms  # noqa: E402

CONFIG_A = '{\n  "odometry_estimation": {\n    "num_threads": 2,\n    "map_max_submaps": 5,\n    "map_search_radius": 60.0\n  }\n}\n'
CONFIG_B = '{\n  "preprocess": {\n    "num_threads": 2\n  },\n  "other": {"map_max_submaps": 5}\n}\n'


def make_config(path, a=CONFIG_A, b=CONFIG_B):
    os.makedirs(path)
    with open(os.path.join(path, "config_a.json"), "w") as handle:
        handle.write(a)
    with open(os.path.join(path, "config_b.json"), "w") as handle:
        handle.write(b)
    with open(os.path.join(path, "readme.txt"), "w") as handle:
        handle.write("map_max_submaps 5")


def test_cases_and_jobs():
    by_name = {c["name"]: c for c in ms.CASES}
    assert list(by_name) == ["base", "density_25", "density_100", "density_1600", "voxel_0p1", "voxel_0p2", "voxel_0p4",
                             "grid20_k5", "grid20_k9", "grid50_k9"]
    assert (by_name["base"]["density"], by_name["base"]["voxel"], by_name["base"]["grid"], by_name["base"]["k"]) == (400, 0.05, 50, 5)
    assert by_name["density_25"]["density"] == 25 and by_name["voxel_0p4"]["voxel"] == 0.4
    assert (by_name["grid20_k9"]["grid"], by_name["grid20_k9"]["k"]) == (20, 9)
    assert (by_name["grid50_k9"]["grid"], by_name["grid50_k9"]["k"]) == (50, 9)
    # the tile cases use the base map: 7 distinct sdf2map jobs for 10 cases
    jobs = ms.sdf2map_jobs()
    assert len(jobs) == 7 and jobs[0] == ("d400_v0.05.pcd", 400, 0.05)
    assert ms.pcd_name(by_name["grid20_k5"]["density"], by_name["grid20_k5"]["voxel"]) == jobs[0][0]


def test_compiler_args_follow_the_case():
    assert ms.compiler_args(ms.case_by_name("grid20_k5")) == ["--grid-size", "20", "--voxel-size", "0.1", "--num-threads", "1"]
    assert ms.compiler_args(ms.case_by_name("base"))[:2] == ["--grid-size", "50"]


def test_derive_config_changes_only_the_stated_keys(tmp_path):
    make_config(str(tmp_path / "src"))
    info = ms.derive_config(str(tmp_path / "src"), str(tmp_path / "dst"), 9)
    a = (tmp_path / "dst" / "config_a.json").read_text()
    b = (tmp_path / "dst" / "config_b.json").read_text()
    assert a == CONFIG_A.replace('"num_threads": 2', '"num_threads": 1').replace('"map_max_submaps": 5', '"map_max_submaps": 9')
    assert b == CONFIG_B.replace('"num_threads": 2', '"num_threads": 1').replace('"map_max_submaps": 5', '"map_max_submaps": 9')
    assert (tmp_path / "dst" / "readme.txt").read_text() == "map_max_submaps 5"
    assert info["max_submaps"] == [{"file": "config_a.json", "old": 5, "new": 9}, {"file": "config_b.json", "old": 5, "new": 9}]
    assert {t["file"] for t in info["threads"]} == {"config_a.json", "config_b.json"}


def test_derive_config_of_the_base_is_the_recording_config(tmp_path):
    one = CONFIG_A.replace('"num_threads": 2', '"num_threads": 1')
    make_config(str(tmp_path / "src"), one, CONFIG_B.replace('"num_threads": 2', '"num_threads": 1'))
    ms.derive_config(str(tmp_path / "src"), str(tmp_path / "dst"), 5)
    assert (tmp_path / "dst" / "config_a.json").read_text() == one


def test_derive_config_without_the_key_is_an_error(tmp_path):
    make_config(str(tmp_path / "src"), '{"a": {"num_threads": 1}}', '{"b": {"num_threads": 1}}')
    with pytest.raises(RuntimeError):
        ms.derive_config(str(tmp_path / "src"), str(tmp_path / "dst"), 9)


def rows(spec):
    """spec: [(t_s, state, inlier, tiles)] -> frames.csv rows; a first skipped frame like the real files."""
    out = [{"stamp_ns": "0", "result": "skipped_no_imu", "state": "INITIALIZING", "inlier_ratio": "0", "num_tiles": "0"}]
    for t, state, inlier, tiles in spec:
        out.append({"stamp_ns": str(int(t * 1e9)), "result": "estimated", "state": state, "inlier_ratio": str(inlier), "num_tiles": str(tiles)})
    return out


def test_frames_metrics_look_only_at_rows_from_the_settle_time():
    # the first estimate is at 0.1 s; a DEGRADED row at 2.0 s (before 3.1 s) is not counted, the one at 3.2 s is
    spec = [(0.1, "INITIALIZING", 0.0, 1), (2.0, "DEGRADED", 0.1, 2), (3.1, "TRACKING", 0.9, 3), (3.2, "DEGRADED", 0.5, 5)]
    m = ms.frames_metrics(rows(spec))
    assert m["bad_rows_after_settle"] == 1
    assert m["states_after_settle"] == {"TRACKING": 1, "DEGRADED": 1}
    assert m["inlier_min"] == 0.5 and m["inlier_mean"] == pytest.approx(0.7)
    assert m["max_tiles_used"] == 5
    # exactly 3 s after the first estimate counts (integer nanoseconds, no float rounding)
    edge = ms.frames_metrics(rows([(0.1, "TRACKING", 0.9, 1), (3.1, "DEGRADED", 0.5, 1)]))
    assert edge["bad_rows_after_settle"] == 1
    early = ms.frames_metrics(rows([(0.1, "INITIALIZING", 0.0, 1), (2.0, "LOST", 0.0, 1), (3.5, "TRACKING", 0.9, 1)]))
    assert early["bad_rows_after_settle"] == 0


@pytest.mark.parametrize("args", [
    (1, 1.0, 0.01, 0.1, False), (0, 0.5, 0.01, 0.1, False), (0, 1.0, None, 0.1, False), (0, 1.0, 0.05, 0.1, False),
    (0, 1.0, 0.01, 1.0, False), (0, 1.0, 0.01, None, False), (0, 1.0, 0.01, 0.1, True), (None, 1.0, 0.01, 0.1, False),
    (0, None, 0.01, 0.1, False)])
def test_judge_never_passes_a_miss(args):
    verdict, reasons = ms.judge(*args)
    assert verdict == "miss" and reasons


def test_judge_pass():
    assert ms.judge(0, 1.0, 0.0499, 0.99, False) == ("pass", [])
    assert ms.judge(0, 0.9, 0.01, 0.1, False) == ("pass", [])


def case(verdict="pass", bad=0, reasons=()):
    return {"verdict": verdict, "bad_rows_after_settle": bad, "reasons": list(reasons)}


def test_tile_reading():
    assert ms.tile_reading({"base": case(), "grid20_k5": case("miss", reasons=["translation error max 0.2"])}, [])["reading"] == "confirmed"
    assert ms.tile_reading({"base": case(), "grid20_k5": case(bad=2)}, [])["reading"] == "confirmed"
    assert ms.tile_reading({"base": case(), "grid20_k5": case()}, [])["reading"] == "not_confirmed"
    assert ms.tile_reading({"base": case(), "grid20_k5": case()}, ["traj_localization.txt: bytes differ"])["reading"] == "no_reading"
    assert ms.tile_reading({"base": case(), "grid20_k5": case()}, None)["reading"] == "no_reading"
    assert ms.tile_reading({"base": case("miss"), "grid20_k5": case("miss")}, [])["reading"] == "no_reading"
    assert ms.tile_reading({"grid20_k5": case()}, [])["reading"] == "no_reading"
    assert ms.tile_reading({"base": case()}, [])["reading"] == "no_reading"


def write_recording(path, start="4.000000000 4.000000000 1.000000000"):
    os.makedirs(os.path.join(path, "dataset"))
    os.makedirs(os.path.join(path, "config"))
    (path / "record.json").write_text("{}")
    (path / "dataset" / "meta.json").write_text("{}")
    (path / "dataset" / "traj_gt.txt").write_text(f"# t x y z qx qy qz qw\n0.0 {start} 0 0 0 1\n")


def test_check_recording_refuses_the_room(tmp_path):
    write_recording(tmp_path / "yard")
    ms.check_recording(str(tmp_path / "yard"))
    write_recording(tmp_path / "room", "3.000000000 3.000000000 1.000000000")
    with pytest.raises(ValueError, match="not the yard"):
        ms.check_recording(str(tmp_path / "room"))
    with pytest.raises(ValueError, match="missing"):
        ms.check_recording(str(tmp_path / "nothing"))


FRAMES_HEADER = ["stamp_ns", "result", "state", "inlier_ratio", "num_tiles", "t_load_ms", "t_preprocess_ms", "t_odometry_ms"]


class FakeTools:
    """Stands in for ms.run: writes what map_compiler, the replay and evaluate.py would, and records every command."""

    def __init__(self, ate=0.01, state="TRACKING", traj="pose 1\n", exit_codes=None):
        self.ate, self.state, self.traj = ate, state, traj
        self.commands = []
        self.exit_codes = exit_codes or {}

    def __call__(self, cmd, log, timeout):
        self.commands.append(list(cmd))
        tool = os.path.basename(cmd[0])
        if tool == "map_compiler":
            os.makedirs(cmd[2])
            (open(os.path.join(cmd[2], "map_index.json"), "w")).write(json.dumps({"submaps": [
                {"bbox_min": [0, 0, 0], "bbox_max": [10, 10, 3], "num_points": 7}]}))
        elif tool == "glim_localization_replay":
            out = cmd[cmd.index("--out") + 1]
            os.makedirs(out)
            with open(os.path.join(out, "traj_localization.txt"), "w") as handle:
                handle.write(self.traj)
            with open(os.path.join(out, "summary.json"), "w") as handle:
                json.dump({"tracking_ratio": 1.0, "estimated_by_state": {self.state: 5}, "wall_seconds": 1.0}, handle)
            with open(os.path.join(out, "frames.csv"), "w", newline="") as handle:
                writer = csv.writer(handle)
                writer.writerow(FRAMES_HEADER)
                writer.writerow(["0", "estimated", "TRACKING", "0.9", "3", "1.0", "1.0", "1.0"])
                writer.writerow(["4000000000", "estimated", self.state, "0.8", "3", "1.0", "1.0", "1.0"])
            with open(log, "w") as handle:
                handle.write("[warning] up to 6 map tiles are within map_search_radius (60 m)\n")
        elif tool == "python3" or cmd[0] == sys.executable:
            out = cmd[cmd.index("--out") + 1]
            os.makedirs(out)
            json.dump({"incomplete": False, "failures": [], "errors": {"ate_trans_m": {"rmse": self.ate / 2, "max": self.ate},
                                                                          "ate_rot_deg": {"max": 0.1}}}, open(os.path.join(out, "eval.json"), "w"))
        return self.exit_codes.get(tool, 0)


def write_stored_run(rec, traj="pose 1\n"):
    run = os.path.join(rec, "run")
    os.makedirs(run)
    with open(os.path.join(run, "traj_localization.txt"), "w") as handle:
        handle.write(traj)
    json.dump({"tracking_ratio": 1.0, "estimated_by_state": {"TRACKING": 5}, "wall_seconds": 9.0}, open(os.path.join(run, "summary.json"), "w"))
    with open(os.path.join(run, "frames.csv"), "w", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(FRAMES_HEADER)
        writer.writerow(["0", "estimated", "TRACKING", "0.9", "3", "9.0", "9.0", "9.0"])
        writer.writerow(["4000000000", "estimated", "TRACKING", "0.8", "3", "9.0", "9.0", "9.0"])


def write_pcds(rec):
    (rec / "config").joinpath("config_a.json").write_text(CONFIG_A.replace('"num_threads": 2', '"num_threads": 1'))
    os.makedirs(rec / "map_sensitivity" / "pcd", exist_ok=True)
    for name, _, _ in ms.sdf2map_jobs():
        (rec / "map_sensitivity" / "pcd" / name).write_bytes(b"# .PCD v0.7\nPOINTS 42\nDATA binary\n")


@pytest.fixture
def recording(tmp_path, monkeypatch):
    rec = tmp_path / "yard"
    write_recording(rec)
    write_pcds(rec)
    return rec


def run_main(rec, tools, monkeypatch, *cases):
    monkeypatch.setattr(ms, "run", tools)
    return ms.main(["run", str(rec), *cases])


def test_run_passes_the_grid_size_and_k_to_every_case(recording, monkeypatch):
    write_stored_run(str(recording))
    tools = FakeTools()
    assert run_main(recording, tools, monkeypatch, "grid20_k9", "base") == 0
    compiles = [c for c in tools.commands if os.path.basename(c[0]) == "map_compiler"]
    assert [c[c.index("--grid-size") + 1] for c in compiles] == ["50", "20"]  # base first
    results = json.loads((recording / "map_sensitivity" / "results.json").read_text())
    assert results["cases"]["grid20_k9"]["config"]["max_submaps"][0]["new"] == 9
    config = (recording / "map_sensitivity" / "cases" / "grid20_k9" / "config" / "config_a.json").read_text()
    assert '"map_max_submaps": 9' in config
    assert results["cases"]["base"]["tile_warning_logged"] and results["cases"]["base"]["tile_warning_count"] == 6
    assert results["base_vs_stored"] == []


def test_a_base_that_differs_from_the_stored_run_stops_the_run(recording, monkeypatch):
    write_stored_run(str(recording), traj="other\n")
    tools = FakeTools()
    assert run_main(recording, tools, monkeypatch, "grid20_k5", "base") == 3
    assert [os.path.basename(c[0]) for c in tools.commands].count("map_compiler") == 1  # only base ran
    results = json.loads((recording / "map_sensitivity" / "results.json").read_text())
    assert results["base_vs_stored"] and "grid20_k5" not in results["cases"]


def test_a_miss_is_written_as_a_miss_and_not_run_again(recording, monkeypatch):
    write_stored_run(str(recording))
    assert run_main(recording, FakeTools(), monkeypatch, "base") == 0
    tools = FakeTools(ate=0.2, state="DEGRADED")
    assert run_main(recording, tools, monkeypatch, "grid20_k5") == 0
    results = json.loads((recording / "map_sensitivity" / "results.json").read_text())
    assert results["cases"]["grid20_k5"]["verdict"] == "miss" and results["tile_reading"]["reading"] == "confirmed"
    assert "| grid20_k5 |" in (recording / "map_sensitivity" / "results.md").read_text()
    assert "miss" in (recording / "map_sensitivity" / "results.md").read_text()
    again = FakeTools()
    run_main(recording, again, monkeypatch, "grid20_k5")
    assert again.commands == []


def test_the_room_recording_is_refused(tmp_path, monkeypatch):
    write_recording(tmp_path / "room", "3.000000000 3.000000000 1.000000000")
    tools = FakeTools()
    assert run_main(tmp_path / "room", tools, monkeypatch) == 2
    assert tools.commands == []


def test_an_unknown_case_is_refused(recording, monkeypatch):
    assert run_main(recording, FakeTools(), monkeypatch, "grid99") == 2


def test_force_may_stand_before_the_cases(recording, monkeypatch):
    write_stored_run(str(recording))
    assert run_main(recording, FakeTools(), monkeypatch, "base") == 0
    tools = FakeTools()
    monkeypatch.setattr(ms, "run", tools)
    # the order of scripts/sim_map_sensitivity.sh: the recording, then --force, then the cases
    assert ms.main(["run", str(recording), "--force", "grid20_k5", "base"]) == 0
    assert [os.path.basename(c[0]) for c in tools.commands].count("map_compiler") == 2
    assert ms.main(["run", str(recording), "grid20_k9", "--force"]) == 0


def test_every_later_call_needs_a_good_base(recording, monkeypatch):
    write_stored_run(str(recording), traj="other\n")
    assert run_main(recording, FakeTools(), monkeypatch, "base") == 3  # base differs from the stored run
    for cases in (("grid20_k5",), ("grid20_k5", "density_25"), ()):
        tools = FakeTools()
        assert run_main(recording, tools, monkeypatch, *cases) == 3
        assert tools.commands == []
    # no base recorded at all
    other = recording.parent / "yard2"
    write_recording(other)
    write_pcds(other)
    write_stored_run(str(other))
    tools = FakeTools()
    assert run_main(other, tools, monkeypatch, "grid20_k5") == 3 and tools.commands == []
    # a base that misses
    miss = recording.parent / "yard3"
    write_recording(miss)
    write_pcds(miss)
    write_stored_run(str(miss))
    assert run_main(miss, FakeTools(ate=0.3), monkeypatch, "base") == 3
    tools = FakeTools()
    assert run_main(miss, tools, monkeypatch, "grid20_k5") == 3 and tools.commands == []


def test_results_of_another_core_or_image_are_not_reused(recording, monkeypatch):
    write_stored_run(str(recording))
    monkeypatch.setenv("MAP_SENSITIVITY_CORE_TREE", "aaa")
    assert run_main(recording, FakeTools(), monkeypatch, "base") == 0
    monkeypatch.setenv("MAP_SENSITIVITY_CORE_TREE", "bbb")
    tools = FakeTools()
    assert run_main(recording, tools, monkeypatch, "grid20_k5") == 2 and tools.commands == []
    # --force with another core drops the stored rows: a non-base case then needs base again
    assert ms.main(["run", str(recording), "--force", "grid20_k5"]) == 3
    assert run_main(recording, FakeTools(), monkeypatch, "grid20_k5") == 2  # the old rows were not relabelled
    assert ms.main(["run", str(recording), "--force", "base", "grid20_k5"]) == 0
    results = json.loads((recording / "map_sensitivity" / "results.json").read_text())
    assert set(results["cases"]) == {"base", "grid20_k5"} and results["provenance"]["core_tree"] == "bbb"


def test_results_without_provenance_are_treated_as_another_core(recording, monkeypatch):
    write_stored_run(str(recording))
    assert run_main(recording, FakeTools(), monkeypatch, "base") == 0
    path = recording / "map_sensitivity" / "results.json"
    data = json.loads(path.read_text())
    del data["provenance"]
    path.write_text(json.dumps(data))
    tools = FakeTools()
    assert run_main(recording, tools, monkeypatch, "grid20_k5") == 2 and tools.commands == []


def test_a_recorded_bad_base_stops_a_plain_base_call(recording, monkeypatch, capsys):
    write_stored_run(str(recording), traj="other\n")
    assert run_main(recording, FakeTools(), monkeypatch, "base") == 3
    tools = FakeTools()
    assert run_main(recording, tools, monkeypatch, "base") == 3 and tools.commands == []
    assert "--force" in capsys.readouterr().err


def test_the_argv_of_every_tool(recording, monkeypatch):
    write_stored_run(str(recording))
    tools = FakeTools()
    assert run_main(recording, tools, monkeypatch, "base", "voxel_0p2", "grid20_k9") == 0
    by_case = {}
    work = str(recording / "map_sensitivity")
    for cmd in tools.commands:
        tool = os.path.basename(cmd[0])
        if tool == "map_compiler":
            case = os.path.basename(os.path.dirname(cmd[2]))
            by_case[case] = {"compile": cmd}
            current = case
        elif tool == "glim_localization_replay":
            by_case[current]["replay"] = cmd
        else:
            by_case[current]["evaluate"] = cmd
    assert set(by_case) == {"base", "voxel_0p2", "grid20_k9"}
    for name, tools_argv in by_case.items():
        dest = os.path.join(work, "cases", name)
        compile_cmd, replay, evaluate = tools_argv["compile"], tools_argv["replay"], tools_argv["evaluate"]
        case_def = ms.case_by_name(name)
        assert compile_cmd[1] == os.path.join(work, "pcd", ms.pcd_name(case_def["density"], case_def["voxel"]))
        assert compile_cmd[2] == os.path.join(dest, "map") and compile_cmd[3:] == ms.compiler_args(case_def)
        opt = lambda cmd, flag: cmd[cmd.index(flag) + 1]  # noqa: E731
        assert opt(replay, "--config") == os.path.join(dest, "config")  # the derived config, not the recording's
        assert opt(replay, "--map") == os.path.join(dest, "map")
        assert opt(replay, "--data") == str(recording / "dataset")
        assert opt(replay, "--out") == os.path.join(dest, "run")
        assert replay[replay.index("--init-pose") + 1:] == ["4.000000000", "4.000000000", "1.000000000", "0", "0", "0", "1"]
        assert opt(evaluate, "--est") == os.path.join(dest, "run", "traj_localization.txt")
        assert opt(evaluate, "--frames") == os.path.join(dest, "run", "frames.csv")
        assert opt(evaluate, "--gt") == str(recording / "dataset" / "traj_gt.txt")
        assert (opt(evaluate, "--settle"), opt(evaluate, "--max-trans"), opt(evaluate, "--max-rot-deg")) == ("3", "0.05", "1")
        assert "--allow-incomplete" not in evaluate


def test_jobs_checks_before_any_container(recording, tmp_path, capsys):
    assert ms.main(["jobs", str(recording)]) == 0
    assert len(capsys.readouterr().out.splitlines()) == 7
    assert ms.main(["jobs", str(recording), "grid20_k5", "grid50_k9"]) == 0
    assert capsys.readouterr().out.splitlines() == ["d400_v0.05.pcd 400 0.05"]
    assert ms.main(["jobs", str(recording), "voxel_0p2", "nope"]) == 2
    write_recording(tmp_path / "room", "3.000000000 3.000000000 1.000000000")
    assert ms.main(["jobs", str(tmp_path / "room")]) == 2
