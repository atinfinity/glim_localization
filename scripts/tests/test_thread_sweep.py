"""scripts/thread_sweep.py (issue 273, item 1): arm configs, the run order, the run records and the verdict lines.
A fake replay and a fake evaluate.py stand in for the real tools."""
import json
import os
import stat
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import thread_sweep  # noqa: E402

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))

# The fake replay: frames.csv with t_odometry_ms = 10 / odometry threads and t_preprocess_ms = 8 / preprocess threads
# (times FAKE_SCALE), replay_args.json with the odometry threads it read.
FAKE_REPLAY = r'''#!/usr/bin/env python3
import json, os, re, sys
a = sys.argv[1:]
if os.environ.get("FAKE_EARLY_EXIT"):  # fails before replay_args.json, like a map that does not load
    sys.exit(int(os.environ["FAKE_EARLY_EXIT"]))
config, out = a[a.index("--config") + 1], a[a.index("--out") + 1]
backend = "gpu" if os.path.basename(config) == "gpu" else "cpu"
root = os.path.dirname(config) if backend == "gpu" else config
def threads(name):
    return int(re.search(r'"num_threads"\s*:\s*(\d+)', open(os.path.join(root, name)).read()).group(1))
odo, pre = threads(f"config_odometry_localization_{backend}.json"), threads("config_preprocess.json")
scale = float(os.environ.get("FAKE_SCALE", "1"))
os.makedirs(out, exist_ok=True)
with open(os.path.join(out, "frames.csv"), "w") as f:
    f.write("stamp_ns,result,t_preprocess_ms,t_odometry_ms\n0,skipped_no_imu,1,0\n")
    for i in range(1, 22):
        f.write(f"{i},estimated,{8.0 / pre * scale + i * 0.01},{10.0 / odo * scale + i * 0.01}\n")
json.dump({"effective": {"backend": backend, "num_threads": odo}}, open(os.path.join(out, "replay_args.json"), "w"))
open(os.path.join(out, "traj_localization.txt"), "w").write("")
sys.exit(int(os.environ.get("FAKE_REPLAY_EXIT", "0")))
'''
FAKE_EVAL = "#!/usr/bin/env python3\nimport sys\nsys.exit(0)\n"


def script(path, text):
    path.write_text(text)
    path.chmod(path.stat().st_mode | stat.S_IEXEC)
    return str(path)


@pytest.fixture
def cell(tmp_path, monkeypatch):
    config = tmp_path / "config"
    import shutil
    shutil.copytree(os.path.join(REPO, "glim_localization", "config"), config)
    replay = script(tmp_path / "replay", FAKE_REPLAY)
    evaluate = script(tmp_path / "evaluate", FAKE_EVAL)
    load = tmp_path / "loadavg"
    load.write_text("0.10 0.1 0.1 1/1 1\n")
    monkeypatch.setenv("THREAD_SWEEP_LOADAVG", str(load))

    def go(backend="cpu", mode="quiet", rounds="5", *extra):
        argv = ["run", "--name", "syn", "--data", "d", "--map", "m", "--config", str(config), "--gt", "g",
                "--out", str(tmp_path / "root"), "--init-pose", *"0 0 0 0 0 0 1".split(), "--backend", backend,
                "--load", mode, "--rounds", rounds, "--replay", replay, "--evaluate", evaluate, "--loops", "2",
                "--loop-lead", "0", *extra]
        return thread_sweep.main(argv), tmp_path / "root" / f"syn_{backend}_{mode}"

    return go


def test_thread_config_sets_only_the_named_key(tmp_path):
    base = tmp_path / "base"
    base.mkdir()
    (base / "a.json").write_text('// c\n{"x": {"init_yaw_search_num_threads": 0, "num_threads": 2}}\n')
    (base / "b.json").write_text('{"num_threads": 2}')
    (base / "gpu").mkdir()
    (base / "gpu" / "config.json").write_text("{}")
    old = thread_sweep.thread_config(str(base), str(tmp_path / "out"), {"a.json": 8})
    assert old == {"a.json": 2}
    text = (tmp_path / "out" / "a.json").read_text()
    assert '"num_threads": 8' in text and '"init_yaw_search_num_threads": 0' in text and text.startswith("// c")
    assert (tmp_path / "out" / "b.json").read_text() == '{"num_threads": 2}'
    assert (tmp_path / "out" / "gpu" / "config.json").exists()  # the tree is kept: gpu/ points to ../
    with pytest.raises(RuntimeError, match="exists"):
        thread_sweep.thread_config(str(base), str(tmp_path / "out"), {})
    (base / "c.json").write_text('{"num_threads": 1, "y": {"num_threads": 2}}')
    with pytest.raises(RuntimeError, match="2 keys"):
        thread_sweep.thread_config(str(base), str(tmp_path / "out2"), {"c.json": 4})


def test_the_shipped_config_has_each_key_once():
    config = os.path.join(REPO, "glim_localization", "config")
    for backend in ("cpu", "gpu"):
        for arm in thread_sweep.ARMS[backend]:
            for name in thread_sweep.arm_keys(arm, backend):
                assert len(thread_sweep.NUM_THREADS.findall(open(os.path.join(config, name)).read())) == 1


def test_the_start_arm_rotates_by_one_per_round(cell, capsys):
    code, _ = cell("cpu", "quiet", "3", "--print")
    assert code == 0
    lines = [line.split()[1:3] for line in capsys.readouterr().out.splitlines()]
    arms = list(thread_sweep.ARMS["cpu"])
    assert lines == [[f"r{r}", arms[(r - 1 + i) % 6]] for r in (1, 2, 3) for i in range(6)]


def test_a_quiet_cell_records_every_run_and_gains_where_threads_help(cell, tmp_path):
    code, cell_dir = cell("cpu", "quiet", "5")
    assert code == 0
    runs = [json.load(open(cell_dir / d / "run.json")) for d in sorted(os.listdir(cell_dir)) if d.startswith("r")
            and (cell_dir / d).is_dir()]
    assert len(runs) == 30 and all(r["replay_exit"] == 0 and r["eval_exit"] == 0 for r in runs)
    o8 = next(r for r in runs if r["arm"] == "O8")
    assert o8["effective"] == {"backend": "cpu", "num_threads": 8} and o8["expected_num_threads"] == 8
    p8 = next(r for r in runs if r["arm"] == "P8")
    assert p8["expected_num_threads"] == 2 and p8["stats"]["frames"] == 20  # the first estimated frame is left out
    cellinfo, records = thread_sweep.read_cell(str(cell_dir))
    verdict = thread_sweep.judge_cell(cellinfo, records)
    assert verdict["resolved"] and verdict["void"] == []
    assert {a: verdict["arms"][a]["verdict"] for a in ("O4", "O8", "P4", "P8")} == {a: "gain" for a in ("O4", "O8", "P4", "P8")}
    assert verdict["arms"]["O8"]["faster_rounds"] == 5
    assert thread_sweep.main(["report", str(tmp_path / "root"), "--out", str(tmp_path / "rep")]) == 0
    assert "| O8 | t_odometry_ms |" in (tmp_path / "rep.md").read_text()


def test_a_result_is_never_overwritten(cell):
    assert cell("gpu", "quiet", "1")[0] == 0
    assert cell("gpu", "quiet", "1")[0] == 2


def test_the_gpu_cell_has_no_preprocess_arms_and_uses_the_gpu_config(cell):
    code, cell_dir = cell("gpu", "quiet", "1")
    assert code == 0
    assert sorted(d for d in os.listdir(cell_dir) if d.startswith("r") and (cell_dir / d).is_dir()) == \
        ["r1_O4", "r1_O8", "r1_S", "r1_S2"]
    assert json.load(open(cell_dir / "r1_O4" / "run.json"))["effective"]["backend"] == "gpu"


def test_a_loaded_run_keeps_its_loops_alive_and_kills_them(cell):
    code, cell_dir = cell("cpu", "loaded", "1")
    assert code == 0
    run = json.load(open(cell_dir / "r1_S" / "run.json"))
    assert run["loops_started"] == 2 and run["loops_alive"] == 2
    cellinfo, records = thread_sweep.read_cell(str(cell_dir))
    assert thread_sweep.judge_cell(cellinfo, records)["void"] == []


def test_a_high_load_does_not_start_the_run_and_is_tried_once_more(cell, tmp_path):
    (tmp_path / "loadavg").write_text("3.0 1 1 1/1 1\n")
    code, cell_dir = cell("gpu", "quiet", "1", "--load-wait", "0")
    assert code == 1
    assert sorted(json.load(open(cell_dir / "not_run_load.json"))) == ["r1_O4", "r1_O8", "r1_S", "r1_S2"]
    assert not (cell_dir / "r1_S").exists()


def test_a_failing_replay_is_a_regression_of_its_arm(cell, monkeypatch):
    monkeypatch.setenv("FAKE_REPLAY_EXIT", "1")
    code, cell_dir = cell("gpu", "quiet", "2")
    assert code == 0  # the run is reported, not dropped
    cellinfo, records = thread_sweep.read_cell(str(cell_dir))
    verdict = thread_sweep.judge_cell(cellinfo, records)
    assert verdict["arms"]["O4"]["verdict"] == "regression" and verdict["arms"]["O4"]["failed"]


def fake_run(arm, rnd, odo, odo_p95=None, pre=1.0, pre_p95=None):
    return {"arm": arm, "round": rnd, "backend": "cpu", "load": "quiet", "keys": {}, "replay_exit": 0, "eval_exit": 0,
            "expected_num_threads": 2, "effective": {"backend": "cpu", "num_threads": 2},
            "stats": {"frames": 10, "t_odometry_ms": {"median": odo, "p95": odo if odo_p95 is None else odo_p95},
                      "t_preprocess_ms": {"median": pre, "p95": pre if pre_p95 is None else pre_p95}}}


def test_a_replay_that_fails_before_its_record_is_a_regression_not_void(cell, monkeypatch):
    monkeypatch.setenv("FAKE_EARLY_EXIT", "2")
    code, cell_dir = cell("gpu", "quiet", "1")
    assert code == 0
    cellinfo, records = thread_sweep.read_cell(str(cell_dir))
    verdict = thread_sweep.judge_cell(cellinfo, records)
    assert verdict["void"] == [] and verdict["arms"]["O8"]["verdict"] == "regression"


def test_an_arm_short_of_valid_runs_is_incomplete_not_neutral():
    cell = {"arms": ["S", "S2", "O4"], "loops": 0, "rounds": 5}
    runs = [fake_run("S", k, 10.0) for k in range(1, 6)] + [fake_run("S2", k, 10.0) for k in range(1, 6)] + \
        [fake_run("O4", k, 10.0) for k in range(1, 4)]
    assert thread_sweep.judge_cell(cell, runs)["arms"]["O4"]["verdict"] == "incomplete"
    runs[-1]["effective"]["num_threads"] = 4  # a void run on top
    assert thread_sweep.judge_cell(cell, runs)["arms"]["O4"]["verdict"] == "incomplete"


def test_a_failed_baseline_leaves_the_cell_not_resolved():
    cell = {"arms": ["S", "S2", "O4"], "loops": 0, "rounds": 5}
    runs = [fake_run("S", k, 10.0) for k in range(1, 6)] + [fake_run("S2", k, 10.0) for k in range(1, 6)] + \
        [fake_run("O4", k, 5.0) for k in range(1, 6)]
    runs[0]["replay_exit"] = 1
    verdict = thread_sweep.judge_cell(cell, runs)
    assert not verdict["resolved"] and verdict["arms"]["O4"]["verdict"] == "not resolved"


def test_a_preprocess_arm_is_resolved_on_its_own_column():
    cell = {"arms": ["S", "S2", "P4"], "loops": 0, "rounds": 5}
    runs = [fake_run("S", k, 10.0, pre=4.0) for k in range(1, 6)] + [fake_run("S2", k, 10.0, pre=4.3) for k in range(1, 6)] + \
        [fake_run("P4", k, 10.0, pre=4.3) for k in range(1, 6)]
    verdict = thread_sweep.judge_cell(cell, runs)
    assert verdict["resolved"] and verdict["arms"]["P4"]["verdict"] == "not resolved"


def test_a_p95_regression_needs_the_p95_noise_inside_the_band():
    cell = {"arms": ["S", "S2", "O8"], "loops": 0, "rounds": 5}
    runs = [fake_run("S", k, 10.0, 12.0) for k in range(1, 6)] + [fake_run("S2", k, 10.0, 13.0) for k in range(1, 6)] + \
        [fake_run("O8", k, 10.0, 13.0) for k in range(1, 6)]
    row = thread_sweep.judge_cell(cell, runs)["arms"]["O8"]
    assert row["verdict"] == "neutral" and row["p95_resolved"] is False


def test_a_config_that_does_not_name_the_edited_files_stops_the_cell_before_writing(cell, tmp_path, capsys):
    entry = tmp_path / "config" / "config.json"
    entry.write_text(entry.read_text().replace('"config_preprocess.json"', '"config_preprocess_other.json"'))
    code, cell_dir = cell("cpu", "quiet", "1")
    assert code == 2 and "config_preprocess is not" in capsys.readouterr().err and not cell_dir.exists()
    (tmp_path / "config" / "gpu" / "config.json").unlink()
    code, cell_dir = cell("gpu", "quiet", "1")
    assert code == 2 and not cell_dir.exists()


def test_the_loops_are_killed_when_the_replay_cannot_start(cell, tmp_path):
    import subprocess
    with pytest.raises(OSError):
        thread_sweep.main(["run", "--name", "x", "--data", "d", "--map", "m", "--config",
                           os.path.join(REPO, "glim_localization", "config"), "--gt", "g", "--out", str(tmp_path / "r2"),
                           "--init-pose", *"0 0 0 0 0 0 1".split(), "--backend", "gpu", "--load", "loaded", "--rounds", "1",
                           "--replay", str(tmp_path / "missing"), "--loops", "2", "--loop-lead", "0"])
    left = subprocess.run(["pgrep", "-f", "while :; do :; done"], capture_output=True, text=True).stdout.split()
    assert left == []


def test_noise_outside_the_band_leaves_the_cell_not_resolved():
    run = fake_run
    cell = {"arms": ["S", "S2", "O4"], "loops": 0, "rounds": 5}
    runs = [run("S", k, 10.0) for k in range(1, 6)] + [run("S2", k, 10.5) for k in range(1, 6)] + \
        [run("O4", k, 5.0) for k in range(1, 6)]
    verdict = thread_sweep.judge_cell(cell, runs)
    assert not verdict["resolved"] and verdict["arms"]["O4"]["verdict"] == "not resolved"
    runs = [r for r in runs if r["arm"] != "S2"] + [run("S2", k, 10.2) for k in range(1, 6)]
    assert thread_sweep.judge_cell(cell, runs)["arms"]["O4"]["verdict"] == "gain"


def test_a_mismatched_thread_count_voids_the_run():
    run = {**fake_run("O4", 1, 5.0), "load": "loaded", "loops_alive": 16, "expected_num_threads": 4,
           "effective": {"backend": "cpu", "num_threads": 2}}
    assert "num_threads" in thread_sweep.void_reason(run, {"loops": 16})
    run["effective"]["num_threads"] = 4
    assert thread_sweep.void_reason(run, {"loops": 16}) is None
    run["loops_alive"] = 15
    assert "15 of 16" in thread_sweep.void_reason(run, {"loops": 16})


def test_a_slower_arm_in_p95_is_a_regression():
    run = fake_run
    cell = {"arms": ["S", "S2", "O8"], "loops": 0, "rounds": 5}
    runs = [run("S", k, 10.0, 12.0) for k in range(1, 6)] + [run("S2", k, 10.0, 12.0) for k in range(1, 6)] + \
        [run("O8", k, 9.0, 13.0) for k in range(1, 6)]
    assert thread_sweep.judge_cell(cell, runs)["arms"]["O8"]["verdict"] == "regression"
