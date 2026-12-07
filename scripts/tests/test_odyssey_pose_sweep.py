"""odyssey_pose_sweep.sh with a stub odyssey_eval.sh: argument checks, the planned runs and the along-track shift."""
import json
import math
import os
import shutil
import subprocess
import sys

import pytest

sys.path.insert(0, os.path.dirname(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import odyssey_to_replay  # noqa: E402
from test_odyssey_to_replay import T0, write_sequence  # noqa: E402

SCRIPTS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
# Records its run, the three variables the sweep sets and the two patched keys; exits 1 for yaw180 with the search
EVAL = """#!/bin/bash
mkdir -p "$3/$4/replay_1"
keys="$(grep -o '"init_yaw_search": [a-z]*\\|"record_map_conditioning": [a-z]*' "${LOCALIZATION_CONFIG}/config_odometry_localization_cpu.json" | tr '\\n' ' ')"
echo "$4|${REPLAYS}|${INIT_OFFSET}|${INIT_PERTURB}|${keys}" >> "$3/calls"
case "$4" in *yaw180_search) exit 1 ;; esac
"""
Q0 = T0 + 86_400 * 10**9  # first query frame [ns]


@pytest.fixture
def setup(tmp_path):
    for k, name in enumerate(("Run1", "Run2")):
        seq, _, _, _ = write_sequence(tmp_path / "raw", name, num_frames=30, stamp0=T0 + k * 86_400 * 10**9)
        assert odyssey_to_replay.main([str(seq), "--out", str(tmp_path / name)]) == 0
    (tmp_path / "out" / "map").mkdir(parents=True)  # the map run's GT as the GLIM trajectory: the map frame is that GT frame
    shutil.copy(tmp_path / "Run1" / "traj_gt.txt", tmp_path / "out" / "map" / "traj_glim.txt")
    (tmp_path / "eval.sh").write_text(EVAL)
    (tmp_path / "eval.sh").chmod(0o755)

    def run(name="sw", starts=f"out={Q0 // 10**9}.6 in={Q0 // 10**9}.8", **env):
        environ = {**os.environ, "GLIM_LOC_PYTHON": sys.executable, "SWEEP_EVAL": str(tmp_path / "eval.sh"), "SWEEP_STARTS": starts, **env}
        command = ["bash", os.path.join(SCRIPTS, "odyssey_pose_sweep.sh"), str(tmp_path / "Run1"), str(tmp_path / "Run2"), str(tmp_path / "out"), name]
        result = subprocess.run(command, capture_output=True, text=True, env=environ)
        return result.returncode, result.stdout + result.stderr

    run.path = tmp_path
    return run


def test_runs_and_the_along_track_shift(setup):
    status, text = setup()
    assert status == 0, text
    sweep = setup.path / "out" / "sw"
    rows = [line.split("\t") for line in (sweep / "runs.tsv").read_text().splitlines()]
    assert rows[0] == ["label", "dir", "start", "stamp", "s_m", "yaw_deg", "init_perturb", "init_yaw_search", "exit"]
    assert len(rows) == 33 and rows[1][0] == "exact_nosearch@out" and rows[-1][0] == "yaw180_search@in"
    by = {r[0]: r for r in rows[1:]}
    assert by["yaw180_search@in"][8] == "1" and by["yaw180_nosearch@in"][8] == "0"  # a failing run does not stop the sweep
    assert by["s16_nosearch@in"][1] == str(setup.path / "out" / "sw.in.s16_nosearch" / "replay_1")
    calls = {c.split("|")[0]: c.split("|") for c in (setup.path / "out" / "calls").read_text().splitlines()}
    q, first = Q0 // 10**9, min(int(n[:-4]) for n in os.listdir(setup.path / "Run2" / "points"))
    assert calls["sw.out.exact_search"][1:] == ["1", f"{(q * 10**9 + 600_000_000 - first) / 1e9:.9f}", "0.000000 0.000000 0", '"init_yaw_search": true "record_map_conditioning": true ']
    assert calls["sw.in.yaw90_nosearch"][3:] == ["0.000000 0.000000 90", '"init_yaw_search": false "record_map_conditioning": true ']
    # s along the query GT's heading at the start (the map frame is the GT frame here): the curve has turned by then
    gt = [[float(v) for v in line.split()] for line in (setup.path / "Run2" / "traj_gt.txt").read_text().splitlines()]
    for start, offset in (("out", 0.6), ("in", 0.8)):
        qx, qy, qz, qw = min(gt, key=lambda p: abs(p[0] - (q + offset)))[4:8]
        yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
        for case, s in (("near", 0.5), ("s4", 4.0), ("s8", 8.0), ("s16", 16.0)):
            dx, dy, dyaw = map(float, calls[f"sw.{start}.{case}_nosearch"][3].split())
            assert math.hypot(dx, dy) == pytest.approx(s, abs=1e-5) and dyaw == (2 if case == "near" else 0)
            assert math.degrees(abs(math.atan2(dy, dx) - yaw)) < 3.0, (start, case, dx, dy, yaw)
    assert by["s8_nosearch@in"][6] == calls["sw.in.s8_nosearch"][3]
    meta = json.loads((sweep / "sweep_meta.json").read_text())
    assert meta["starts"] == [f"out={q}.6", f"in={q}.8"] and len(meta["runs"]) == 32
    assert meta["inherited"] == {"REPLAY_ARGS": None, "SETTLE": None, "T_LIDAR_IMU": None, "FIT_FROM": None, "FIT_TO": None}
    assert (sweep / "align" / "traj_gt_map.txt").is_file() and (sweep / "exact_nosearch@out.log").is_file()
    status, text = setup()
    assert status == 1 and "exists; the sweep never overwrites" in text


def test_fit_window_goes_to_the_alignment_and_the_meta(setup):
    stamps = [line.split()[0] for line in (setup.path / "Run1" / "traj_gt.txt").read_text().splitlines()]
    status, text = setup(SWEEP_RUNS="exact_nosearch@in", FIT_FROM=stamps[5], FIT_TO=stamps[20])
    assert status == 0, text
    sweep = setup.path / "out" / "sw"
    meta = json.loads((sweep / "sweep_meta.json").read_text())
    assert meta["inherited"]["FIT_FROM"] == stamps[5] and meta["inherited"]["FIT_TO"] == stamps[20]
    window = json.loads((sweep / "align" / "alignment.json").read_text())["map_fit"]["window"]
    map_fit = json.loads((sweep / "align" / "alignment.json").read_text())["map_fit"]
    assert window["fit_from"] == float(stamps[5]) and window["fit_to"] == float(stamps[20]) and map_fit["num_poses"] == 16


@pytest.mark.parametrize("map_only", [{}, {"MAP_ONLY": ""}, {"MAP_ONLY": "0"}])
def test_selected_runs(setup, map_only):
    status, text = setup(SWEEP_RUNS="s4_nosearch@in exact_search@out", REPLAY_ARGS="--end 1.5", SETTLE="0", **map_only)
    assert status == 0, text
    meta = json.loads((setup.path / "out" / "sw" / "sweep_meta.json").read_text())
    assert meta["inherited"] == {"REPLAY_ARGS": "--end 1.5", "SETTLE": "0", "T_LIDAR_IMU": None, "FIT_FROM": None, "FIT_TO": None}
    rows = (setup.path / "out" / "sw" / "runs.tsv").read_text().splitlines()
    assert [r.split("\t")[0] for r in rows[1:]] == ["exact_search@out", "s4_nosearch@in"]


@pytest.mark.parametrize("env, message", [
    ({"SWEEP_STARTS": ""}, "SWEEP_STARTS is not set"),
    ({"SWEEP_STARTS": "out=1.5 out=2.5"}, "not distinct NAME=STAMP pairs"),
    ({"SWEEP_STARTS": "Out=1.5"}, "not distinct NAME=STAMP pairs"),
    ({"SWEEP_STARTS": "out=-1"}, "not distinct NAME=STAMP pairs"),
    ({"SWEEP_STARTS": "out=1.5"}, "start out: 1.5 s is outside the query frames"),
    ({"SWEEP_STARTS": f"out={Q0 // 10**9 + 4}"}, "is outside the query frames"),
    ({"SWEEP_RUNS": "s4_nosearch@nowhere"}, "unknown or repeated run"),
    ({"SWEEP_RUNS": "s4_nosearch@in s4_nosearch@in"}, "unknown or repeated run"),
    ({"MAP_ONLY": "1"}, "MAP_ONLY is set"),
    ({"MAP_ONLY": "yes"}, "MAP_ONLY is set"),
])
def test_bad_inputs_run_nothing(setup, env, message):
    status, text = setup(**env)
    assert status != 0 and message in text, text
    assert not (setup.path / "out" / "calls").exists()
    if "MAP_ONLY" in env:
        assert not (setup.path / "out" / "sw").exists()  # refused before anything is made


def test_arguments_and_the_map(setup):
    assert setup(name="a/b") == (2, "FAIL: bad sweep name 'a/b'\n")
    os.remove(setup.path / "out" / "map" / "traj_glim.txt")
    status, text = setup()
    assert status == 1 and "build the map with odyssey_eval.sh first" in text and not (setup.path / "out" / "sw").exists()
