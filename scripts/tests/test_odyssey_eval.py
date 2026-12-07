"""Argument checks and the map reuse of odyssey_eval.sh, with stub tools."""
import json
import os
import re
import subprocess
import sys

import pytest

sys.path.insert(0, os.path.dirname(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import odyssey_to_replay  # noqa: E402
from test_odyssey_to_replay import T0, write_sequence  # noqa: E402

SCRIPTS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
MAPPING_CONFIG = os.path.join(SCRIPTS, "..", "glim_localization", "config", "mapping_cpu")

MAPPER = """#!/bin/bash
while [ $# -gt 0 ]; do case "$1" in --data) data="$2" ;; --out) out="$2" ;; esac; shift; done
echo "$0" >> "${STUB_LOG}"
cp "${data}/traj_gt.txt" "${out}/traj_glim.txt"
mkdir "${out}/dump"
echo dump > "${out}/dump/graph.txt"
echo '{"failed": false, "trajectory_coverage": 1.0}' > "${out}/mapper_summary.json"
"""
COMPILER = """#!/bin/bash
mkdir "$2" && echo map > "$2/map.txt"
"""
REPLAY = """#!/bin/bash
while [ $# -gt 0 ]; do case "$1" in --data) data="$2" ;; --out) out="$2" ;; esac; shift; done
mkdir "${out}"
echo "result,state" > "${out}/frames.csv"
exit "${STUB_EXIT:-0}"
"""


@pytest.fixture
def setup(tmp_path):
    for k, name in enumerate(("Run1", "Run2")):
        seq, _, _, _ = write_sequence(tmp_path / "raw", name, num_frames=30, stamp0=T0 + k * 86_400 * 10**9)
        assert odyssey_to_replay.main([str(seq), "--out", str(tmp_path / name)]) == 0
    tools = tmp_path / "build" / "tools"
    tools.mkdir(parents=True)
    for name, text in (("glim_localization_mapper", MAPPER), ("map_compiler", COMPILER), ("glim_localization_replay", REPLAY)):
        (tools / name).write_text(text)
        (tools / name).chmod(0o755)
    modules = tmp_path / "modules"
    modules.mkdir()
    for name in os.listdir(MAPPING_CONFIG):
        if name.endswith(".json"):
            for line in open(os.path.join(MAPPING_CONFIG, name)):
                for so in re.findall(r'"so_name"\s*:\s*"([^"]+)"', line):
                    (modules / so).write_text("stub")

    def run(out="out", run_name="r", **env):
        environ = {**os.environ, "GLIM_LOC_PYTHON": sys.executable, "ODYSSEY_BUILD_DIR": str(tmp_path / "build"), "LD_LIBRARY_PATH": str(modules), "STUB_LOG": str(tmp_path / "mapper_runs"), **env}
        command = ["bash", os.path.join(SCRIPTS, "odyssey_eval.sh"), str(tmp_path / "Run1"), str(tmp_path / "Run2"), str(tmp_path / out), run_name]
        result = subprocess.run(command, capture_output=True, text=True, env=environ)
        return result.returncode, result.stdout + result.stderr

    run.path = tmp_path
    run.mapper_runs = lambda: (tmp_path / "mapper_runs").read_text().count("\n")
    return run


@pytest.mark.parametrize(
    "name, value",
    [
        ("MAP_ONLY", "2"),
        ("MAP_ONLY", "yes"),
        ("REPLAYS", "0"),
        ("REPLAYS", "-1"),
        ("REPLAYS", "x"),
        ("REPLAYS", "1.5"),
        ("INIT_PERTURB", "1 2"),
        ("INIT_PERTURB", "0 0 x"),
        ("INIT_PERTURB", "0 0 nan"),
        ("INIT_PERTURB", "-1e-1 0 0"),  # argparse would take it for an option
        ("INIT_PERTURB", "0 -5. 0"),
        ("INIT_OFFSET", "-1"),
        ("INIT_OFFSET", "x"),
        ("INIT_OFFSET", "inf"),
        ("INIT_OFFSET", "3600"),  # after the last query frame
        ("SETTLE", "x"),
        ("FIT_FROM", "x"),
        ("FIT_TO", "1e9"),
        ("T_LIDAR_IMU", "0 0 0"),
        ("T_LIDAR_IMU", "0 0 0 0 0 0 x"),
    ],
)
def test_bad_values_fail_before_anything_is_written(setup, name, value):
    status, text = setup(**{name: value})
    assert status != 0 and name in text
    assert not (setup.path / "out").exists()


def test_extrinsic_must_match_the_datasets(setup):
    status, text = setup(T_LIDAR_IMU="0.1, 0, 0, 0, 0, 0, 1")
    assert status == 1 and "T_LIDAR_IMU is" in text and "was converted with" in text
    assert not (setup.path / "out").exists()
    meta_path = setup.path / "Run2" / "meta.json"
    meta = json.loads(meta_path.read_text())
    del meta["conversion"]["T_lidar_imu"]
    meta_path.write_text(json.dumps(meta))
    status, text = setup()
    assert status == 1 and "no usable conversion.T_lidar_imu" in text


def test_map_is_reused_only_for_the_same_inputs(setup):
    _, text = setup(run_name="a")
    assert "== replay 1/1" in text, text
    key = json.loads((setup.path / "out" / "map" / "cache_entry.json").read_text())["components"]
    assert key["value:T_LIDAR_IMU"] == "0.0 0.0 0.0 0.0 0.0 0.0 1.0"
    config = (setup.path / "out" / "map" / "config_mapping" / "config_sensors.json").read_text()
    assert '"T_lidar_imu": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]' in config
    _, text = setup(run_name="b", T_LIDAR_IMU="0.0 0.0 0.0 0.0 0.0 0.0 1.0")  # spaces instead of commas
    assert "reusing the map" in text and "== replay 1/1" in text
    assert setup.mapper_runs() == 1

    # Another extrinsic, with datasets converted for it
    metas = [setup.path / name / "meta.json" for name in ("Run1", "Run2")]
    originals = [path.read_text() for path in metas]
    for path in metas:
        meta = json.loads(path.read_text())
        meta["conversion"]["T_lidar_imu"][0] = 0.1
        path.write_text(json.dumps(meta))
    status, text = setup(run_name="c", T_LIDAR_IMU="0.1 0 0 0 0 0 1")
    assert status == 1 and "does not match the inputs" in text and "value T_LIDAR_IMU" in text
    for path, original in zip(metas, originals):
        path.write_text(original)
    # Another mapper
    with open(setup.path / "build" / "tools" / "glim_localization_mapper", "a") as handle:
        handle.write("# changed\n")
    status, text = setup(run_name="c")
    assert status == 1 and "binary glim_localization_mapper" in text
    assert setup.mapper_runs() == 1 and not (setup.path / "out" / "c").exists()


def test_map_only_builds_or_reuses_the_map_and_stops(setup):
    for _ in range(2):
        status, text = setup(run_name="m", MAP_ONLY="1")
        assert status == 0 and '"trajectory_coverage": 1.0' in text, text
        assert "== replay" not in text and not (setup.path / "out" / "m").exists()
    assert "reusing the map" in text and setup.mapper_runs() == 1
    _, text = setup(run_name="m", MAP_ONLY="0")  # the stub replay writes no estimate, so this run fails after the replay
    assert "== replay 1/1" in text and (setup.path / "out" / "m").is_dir(), text


def test_map_of_changed_data_or_without_a_record_is_refused(setup):
    setup(run_name="a")
    with open(setup.path / "Run1" / "imu.csv", "a") as handle:
        handle.write("\n")
    status, text = setup(run_name="b")
    assert status == 1 and "input data" in text
    # A map of an earlier version of the script, which has no record of its inputs
    (setup.path / "old" / "map").mkdir(parents=True)
    (setup.path / "old" / "map" / "source.txt").write_text(str(setup.path / "Run1"))
    status, text = setup(out="old")
    assert status == 1 and "does not match the inputs" in text


def test_fit_window_reaches_the_alignment(setup):
    stamps = [line.split()[0] for line in (setup.path / "Run1" / "traj_gt.txt").read_text().splitlines()]
    setup(run_name="w", FIT_FROM=stamps[5], FIT_TO=stamps[20])  # the stub replay writes no estimate, so the run itself fails
    window = json.loads((setup.path / "out" / "w" / "align" / "alignment.json").read_text())["map_fit"]
    assert window["num_poses"] == 16 and window["window"]["fit_from"] == float(stamps[5])
    setup(run_name="d")
    assert "window" not in json.loads((setup.path / "out" / "d" / "align" / "alignment.json").read_text())["map_fit"]


def test_localization_config_and_the_replay_exit_code(setup):
    config = setup.path / "config"
    config.mkdir()
    for name in os.listdir(os.path.join(SCRIPTS, "..", "glim_localization", "config")):
        if name.endswith(".json"):
            (config / name).write_text(open(os.path.join(SCRIPTS, "..", "glim_localization", "config", name)).read())
    (config / "marker.json").write_text("{}")
    status, text = setup(run_name="a", LOCALIZATION_CONFIG=str(config), STUB_EXIT="3")
    assert (setup.path / "out" / "a" / "config_localization" / "marker.json").is_file(), text
    # frame_signals.py reads the exit code and the log in the replay directory
    assert (setup.path / "out" / "a" / "replay_1" / "exit_code").read_text() == "3\n" and status == 1
    assert (setup.path / "out" / "a" / "replay_1" / "replay.log").is_file()
