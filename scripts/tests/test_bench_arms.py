"""The scan loss arms of the benchmark (#159): ros_config.py --arm, the methods of bench_run.sh, SIM_BENCH_METHODS of
sim_benchmark.sh and the check of compare_methods.py."""
import json
import os
import shutil
import subprocess
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "sim", "scripts"))
import ros_config  # noqa: E402
from test_bench_maps import REPO, harness, rec, session  # noqa: E402,F401  (fixtures)

ARMS = {"glim_m2": "M2", "glim_r": "R", "glim_k": "K"}
WRITTEN = {  # the two settings as the node reads them: the plan of #159, not the table of ros_config.py
    "S": (5, {"profile": "sensor_data"}),
    "M2": (2, {"profile": "sensor_data"}),
    "R": (5, {"profile": "sensor_data", "reliability": "reliable", "depth": 5}),
    "K": (5, {"profile": "sensor_data", "history": "keep_last", "depth": 20}),
}


# ---- ros_config.py --arm ----
def configure(tmp_path, *args):
    if not (tmp_path / "config").exists():
        shutil.copytree(os.path.join(REPO, "glim_localization", "config"), tmp_path / "config",
                        ignore=lambda d, names: [n for n in names if not n.endswith(".json")])
        (tmp_path / "traj_gt.txt").write_text("0 1 2 3 0 0 0 1\n")
    dest = tmp_path / ("d" + "_".join(args))
    tool = [sys.executable, os.path.join(REPO, "sim", "scripts", "ros_config.py"), str(tmp_path), str(dest), *args]
    return subprocess.run(tool, capture_output=True, text=True, check=False), dest


def files(dest):
    return {p.name: p.read_text() for p in dest.iterdir() if p.name != "arm_ref.json"}


@pytest.mark.parametrize("arm", list(WRITTEN))
def test_an_arm_changes_its_two_settings_only_and_reads_them_back(tmp_path, arm):
    done, plain = configure(tmp_path)
    assert done.returncode == 0, done.stderr
    done, dest = configure(tmp_path, "--arm", arm)
    assert done.returncode == 0, done.stderr
    submaps, qos = WRITTEN[arm]
    assert json.loads((dest / "arm_ref.json").read_text()) == {"arm": arm, "map_max_submaps": submaps, "points_qos": qos}
    before, after = files(plain), files(dest)
    assert set(before) == set(after) and not (plain / "arm_ref.json").exists()
    changed = {n for n in before if before[n] != after[n]}
    assert changed <= {"config_ros.json", "config_odometry_localization_cpu.json"}
    for name in changed:  # one line each, and only that of the setting
        diff = [(a, b) for a, b in zip(before[name].splitlines(), after[name].splitlines()) if a != b]
        assert len(diff) == 1 and len(before[name].splitlines()) == len(after[name].splitlines())
        assert ('"map_max_submaps"' if "odometry" in name else '"points_qos"') in diff[0][1]
    assert f'"map_max_submaps": {submaps},' in after["config_odometry_localization_cpu.json"]
    assert after["config_odometry_localization_gpu.json"] == before["config_odometry_localization_gpu.json"]


def test_an_arm_is_for_the_cpu_odometry_and_a_known_name(tmp_path):
    for args in (("--arm", "M2", "--gpu"), ("--arm", "m2"), ("--arm", "N")):
        done, dest = configure(tmp_path, *args)
        assert done.returncode == 2 and not dest.exists()


def test_a_config_without_one_setting_is_refused(tmp_path):
    configure(tmp_path)
    path = tmp_path / "config" / "config_odometry_localization_cpu.json"
    path.write_text(path.read_text().replace('"map_max_submaps": 5,', ""))
    done, _ = configure(tmp_path, "--arm", "M2")
    assert done.returncode != 0


def test_the_table_has_the_methods_of_the_arms():
    assert ros_config.ARM_METHODS == ARMS and set(ARMS.values()) | {"S"} == set(ros_config.ARMS)


# ---- bench_run.sh: the methods ----
@pytest.mark.parametrize("variant", [None, "walls"])
@pytest.mark.parametrize("method", list(ARMS) + ["glim"])
def test_an_arm_runs_as_glim_with_its_arm(rec, harness, method, variant):
    gt = rec / "traj_gt.txt" if variant else None
    done, base = harness(method, variant, gt=gt)
    assert done.returncode == 0, done.stderr
    stubs = rec.parent / "stubs"
    args = (stubs / "ros_config.args").read_text().split()
    if method in ARMS:
        assert args[:2] == ["--arm", ARMS[method]] and args.count("--arm") == 1
    else:
        assert "--arm" not in args  # glim: the shipped config, as before
    assert base == rec / "bench" / ("maps/walls" if variant else "") / method / "run1"
    assert f"config_path:={base}/config map_path:=" in (base / "launch.txt").read_text()
    recorder = (stubs / "recorder.args").read_text().split()
    assert "--node-input" in recorder and ("--node-tiles" in recorder) == bool(variant)
    assert (base / "map_ref.json").exists() == bool(variant)


def test_an_unknown_method_is_the_usage(rec, harness):
    done, _ = harness("glim_m3")
    assert done.returncode != 0 and not (rec / "bench" / "glim_m3").exists()


# ---- sim_benchmark.sh: SIM_BENCH_METHODS ----
def runs(log):
    return [line.split("bench_run.sh /ws/out/t ")[1] for line in log if "bench_run.sh" in line]


def test_the_methods_replace_the_default_in_their_order(session):
    done, log, stubs = session("t", "2", "walls", SIM_BENCH_METHODS="glim_k,glim,glim_m2,glim_r")
    assert done.returncode == 0, done.stderr
    order = ["glim_k", "glim", "glim_m2", "glim_r"]
    assert runs(log) == [f"{m} {k} {v}" for k in (1, 2) for v in ("same", "walls") for m in order]
    assert all(" loc sim/scripts/bench_run.sh" in line for line in log if "bench_run.sh" in line)
    assert json.loads((stubs / "host.json").read_text())["methods"] == order


def test_the_gpu_method_comes_last_after_the_list(session):
    done, log, stubs = session("t", "1", SIM_BENCH_METHODS="glim,lidarloc,glim_r", SIM_BENCH_GPU="1")
    assert done.returncode == 0, done.stderr
    assert [r.split()[0] for r in runs(log)] == ["glim", "lidarloc", "glim_r", "glim_gpu"]
    assert any(line.endswith("baseline sim/scripts/bench_run.sh /ws/out/t lidarloc 1") for line in log)
    assert any(line.endswith(" loc sim/scripts/bench_run.sh /ws/out/t glim_r 1") for line in log)


@pytest.mark.parametrize("bad", ["glim_m2", "glim,glim", "glim,", ",glim", "glim,,glim_r", "glim,glim_gpu", "glim,ndt",
                                 "glim lidarloc", "GLIM", "glim,glim_m2,glim_m2"])
def test_a_bad_list_exits_2_before_anything(session, bad):
    done, log, _ = session("t", "1", SIM_BENCH_METHODS=bad)
    assert done.returncode == 2 and log == [] and "SIM_BENCH_METHODS" in done.stderr


def test_an_empty_list_is_the_default(session):
    done, log, _ = session("t", "1", SIM_BENCH_METHODS="")
    assert done.returncode == 0, done.stderr
    assert runs(log) == ["glim 1", "lidarloc 1", "lidarloc_noimu 1"]


# ---- compare_methods.py: the settings of each arm ----
def compare_methods():
    pytest.importorskip("numpy")
    pytest.importorskip("evo")
    import compare_methods as module
    import test_compare_methods as helpers

    return module, helpers


def arm_run(tmp_path, method, ref):
    module, helpers = compare_methods()
    if not (tmp_path / "gt.txt").exists():
        helpers.write_gt(tmp_path / "gt.txt", 70)
    run_dir = tmp_path / f"{method}_{len(os.listdir(tmp_path))}"
    helpers.make_run(run_dir)
    if ref is not None:
        (run_dir / "config").mkdir()
        (run_dir / "config" / "arm_ref.json").write_text(ref if isinstance(ref, str) else json.dumps(ref))
    gt = module.evaluate.read_tum(str(tmp_path / "gt.txt"), "gt")
    return module.run_metrics(str(run_dir), gt, 2.0, helpers.MS, method)


def ref_of(arm):
    submaps, qos = WRITTEN[arm]
    return {"arm": arm, "map_max_submaps": submaps, "points_qos": qos}


@pytest.mark.parametrize("method", list(ARMS))
def test_an_arm_run_passes_with_its_own_settings_only(tmp_path, method):
    arm = ARMS[method]
    run = arm_run(tmp_path, method, ref_of(arm))
    assert run["outcome"] == "pass" and "not_received" in run
    others = [ref_of(a) for a in WRITTEN if a != arm] + [dict(ref_of(arm), points_qos={"profile": "sensor_data"})
                                                         if arm != "M2" else dict(ref_of(arm), map_max_submaps=5)]
    for ref in [None, "{", dict(ref_of(arm), extra=1)] + others:
        run = arm_run(tmp_path, method, ref)
        assert run["outcome"] == "error" and "arm_ref.json" in run["error"], ref


@pytest.mark.parametrize("method", ["glim", "glim_gpu", "lidarloc", None])
def test_a_run_of_another_method_has_no_arm(tmp_path, method):
    if method != "glim_gpu":
        assert arm_run(tmp_path, method, None)["outcome"] == "pass"
    run = arm_run(tmp_path, method, ref_of("S"))
    assert run["outcome"] == "error" and "arm_ref.json" in run["error"]


def test_the_arms_get_rows_in_their_order_and_the_input_columns(tmp_path):
    module, helpers = compare_methods()
    helpers.write_gt(tmp_path / "gt.txt", 70)
    bench = tmp_path / "bench"
    for method in ("lidarloc", "glim_k", "glim", "glim_r", "glim_m2"):
        helpers.make_run(bench / method / "run1")
        if method in ARMS:
            (bench / method / "run1" / "config").mkdir()
            (bench / method / "run1" / "config" / "arm_ref.json").write_text(json.dumps(ref_of(ARMS[method])))
    assert module.main(["--bench", str(bench), "--gt", str(tmp_path / "gt.txt"), "--svg", str(bench / "b.svg")]) == 0
    report = json.loads((bench / "benchmark.json").read_text())
    assert list(report["methods"]) == ["glim", "glim_m2", "glim_r", "glim_k", "lidarloc"]
    rows = [line.split(" | ")[0] for line in (bench / "benchmark.md").read_text().splitlines()[2:7]]
    assert rows == ["| glim_localization", "| glim_localization, map_max_submaps 2", "| glim_localization, points_qos reliable",
                    "| glim_localization, points_qos keep_last 20", "| lidar_localization_ros2 NDT (IMU, default)"]
    for method in ARMS:
        assert "not_received" in report["methods"][method]["runs"]["run1"]
    svg = (bench / "b.svg").read_text()
    assert all(module.LABELS[m] in svg for m in ARMS)
