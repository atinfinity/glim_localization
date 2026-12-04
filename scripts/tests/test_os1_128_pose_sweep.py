"""os1_128_pose_sweep.sh with a stub replay: argument checks, the 14 runs and the initial pose arithmetic."""
import json
import math
import os
import shutil
import subprocess
import sys

import pytest

sys.path.insert(0, os.path.dirname(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import smoke_map_cache as cache  # noqa: E402
from test_smoke_map_cache import fake_entry  # noqa: E402

SCRIPTS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
CONFIG = os.path.join(SCRIPTS, "..", "glim_localization", "config")
# Records its arguments and the two patched keys; exits 1 for the yaw180 case with the search
REPLAY = """#!/bin/bash
args="$*"
while [ $# -gt 0 ]; do case "$1" in --out) out="$2" ;; --config) config="$2" ;; esac; shift; done
echo "${args}" > "${out}/argv"
grep -o '"init_yaw_search": [a-z]*\\|"record_map_conditioning": [a-z]*' "${config}/config_odometry_localization_cpu.json" > "${out}/keys"
case "${out}" in *yaw180_search) exit 1 ;; esac
"""
YAW = math.radians(30)
BASE = [10.0, -2.0, 0.5, 0.0, 0.0, math.sin(YAW / 2), math.cos(YAW / 2)]


@pytest.fixture
def setup(tmp_path):
    (tmp_path / "data").mkdir()
    (tmp_path / "data" / "imu.csv").write_text("imu\n")
    smoke = tmp_path / "smoke"
    shutil.copytree(CONFIG, smoke / "config_localization", ignore=shutil.ignore_patterns("gpu", "mapping_cpu"))
    (smoke / "smoke_summary.json").write_text("{}")
    for label in ("full", "prefix"):
        key = cache.make_key(values=[f"label={label}"])
        cache.seal(fake_entry(str(tmp_path / "cache" / f"map_{label}")), key)
        (smoke / f"cache_key_{label}.json").write_text(json.dumps(key))
    argv = ["replay", "--data", str(tmp_path / "data"), "--start", "1700000085.000000000", "--init-pose", *map(repr, BASE)]
    (smoke / "replay_heldout").mkdir()
    (smoke / "replay_heldout" / "replay_args.json").write_text(
        json.dumps({"argv": argv, "data": str(tmp_path / "data"), "map": str(tmp_path / "cache" / "map_prefix" / "compiled")}))
    tool = tmp_path / "build" / "tools" / "glim_localization_replay"
    tool.parent.mkdir(parents=True)
    tool.write_text(REPLAY)
    tool.chmod(0o755)

    def run(*args, out="sweep"):
        args = args or (str(smoke), str(tmp_path / "cache"), str(tmp_path / out))
        environ = {**os.environ, "GLIM_LOC_PYTHON": sys.executable, "SWEEP_BUILD_DIR": str(tmp_path / "build")}
        result = subprocess.run(["bash", os.path.join(SCRIPTS, "os1_128_pose_sweep.sh"), *args], capture_output=True, text=True, env=environ)
        return result.returncode, result.stdout + result.stderr

    run.path = tmp_path
    return run


def test_runs_poses_and_exit_codes(setup):
    status, text = setup()
    assert status == 0, text
    out = setup.path / "sweep"
    rows = (out / "exit_codes.tsv").read_text().splitlines()
    assert len(rows) == 15 and rows[1] == "exact_nosearch\t0\t0\tfalse\t0" and rows[10] == "yaw180_search\t0\t180\ttrue\t1"
    assert (out / "yaw180_search" / "exit_code").read_text() == "1\n"
    assert (out / "near_search" / "keys").read_text() == '"init_yaw_search": true\n"record_map_conditioning": true\n'
    assert (out / "near_nosearch" / "keys").read_text() == '"init_yaw_search": false\n"record_map_conditioning": true\n'
    for name, d, yaw in (("exact", 0, 0), ("near", 0.5, 2), ("yaw90", 0, 90), ("yaw180", 0, 180), ("t8", 8, 0)):
        argv = (out / f"{name}_nosearch" / "argv").read_text().split()
        assert argv[argv.index("--start") + 1] == "1700000085.000000000"
        assert argv[argv.index("--map") + 1] == str(setup.path / "cache" / "map_prefix" / "compiled")
        pose = [float(v) for v in argv[argv.index("--init-pose") + 1:]]
        turned = YAW + math.radians(yaw)
        assert pose == pytest.approx([BASE[0] + d, BASE[1], BASE[2], 0, 0, math.sin(turned / 2), math.cos(turned / 2)], abs=1e-12)
    assert setup() == (1, f"FAIL: '{out}' exists; the sweep never overwrites, use a new out directory\n")


def test_bad_arguments_and_inputs(setup):
    assert setup("a", "b")[0] == 2 and setup("-x", "b", "c")[0] == 2
    (setup.path / "smoke" / "smoke_summary.json").unlink()
    status, text = setup()
    assert status == 1 and "not a passing smoke_os1_128.sh run" in text and not (setup.path / "sweep").exists()
    (setup.path / "smoke" / "smoke_summary.json").write_text("{}")
    (setup.path / "smoke" / "cache_key_prefix.json").write_text(json.dumps(cache.make_key(values=["label=other"])))
    status, text = setup()
    assert status == 1 and "map_prefix" in text and "is not the map of that smoke run" in text and not (setup.path / "sweep").exists()
