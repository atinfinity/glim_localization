"""os1_128_pose_sweep.sh with a stub replay: argument checks, the cache lock, the 14 runs and the initial pose arithmetic."""
import fcntl
import hashlib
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
from test_smoke_map_cache import elf_with_path, fake_entry  # noqa: E402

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
# flock(1) is in the container; elsewhere a stub takes the same flock(2) lock on the inherited descriptor
FLOCK = f"""#!{sys.executable}
import fcntl, sys
try:
    fcntl.flock(int(sys.argv[-1]), fcntl.LOCK_EX | fcntl.LOCK_NB)
except OSError:
    sys.exit(1)
"""


def qmul(a, b):  # Hamilton product, xyzw
    (ax, ay, az, aw), (bx, by, bz, bw) = a, b
    return [aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz]


def q_axis(axis, deg):
    q = [0.0, 0.0, 0.0, math.cos(math.radians(deg) / 2)]
    q[axis] = math.sin(math.radians(deg) / 2)
    return q


# The IMU pose of the real sample has roll and pitch, so a turn about the body z axis would differ from one about the map z axis
BASE = [10.0, -2.0, 0.5, *qmul(q_axis(2, 30), qmul(q_axis(1, -5), q_axis(0, 10)))]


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
    (tmp_path / "libs").mkdir()  # the GLIM modules of the config, found on LD_LIBRARY_PATH for the replay key
    (tmp_path / "libs" / "libodometry_localization_cpu.so").write_text("module\n")  # the GPU module is not built
    path = os.environ["PATH"]
    if shutil.which("flock") is None:
        (tmp_path / "bin").mkdir()
        (tmp_path / "bin" / "flock").write_text(FLOCK)
        (tmp_path / "bin" / "flock").chmod(0o755)
        path = f"{tmp_path / 'bin'}:{path}"

    def run(*args, out="sweep"):
        args = args or (str(smoke), str(tmp_path / "cache"), str(tmp_path / out))
        environ = {**os.environ, "GLIM_LOC_PYTHON": sys.executable, "SWEEP_BUILD_DIR": str(tmp_path / "build"), "PATH": path, "LD_LIBRARY_PATH": str(tmp_path / "libs")}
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
        assert pose == pytest.approx([BASE[0] + d, *BASE[1:3], *qmul(q_axis(2, yaw), BASE[3:])], abs=1e-12)
    meta = json.loads((out / "sweep_meta.json").read_text())
    git = subprocess.run(["git", "-C", SCRIPTS, "rev-parse", "HEAD"], capture_output=True, text=True)
    assert meta["commit"] == (git.stdout.strip() if git.returncode == 0 else "unknown")
    git = subprocess.run(["git", "-C", SCRIPTS, "status", "--porcelain"], capture_output=True, text=True)
    assert meta["dirty"] == (git.stdout != "" if git.returncode == 0 else "unknown")
    key = json.loads((out / "replay_key.json").read_text())
    assert meta["replay_key"] == key["key"] and any(c.endswith("glim_localization_replay") for c in key["components"])
    assert any(c.endswith("libodometry_localization_cpu.so") for c in key["components"])
    assert not any("gpu" in c for c in key["components"])
    assert meta["replay_sha256"] == hashlib.sha256((setup.path / "build" / "tools" / "glim_localization_replay").read_bytes()).hexdigest()
    assert setup() == (1, f"FAIL: '{out}' exists; the sweep never overwrites, use a new out directory\n")


def test_finds_the_module_next_to_the_build(setup):
    # As in the dev image: the module is in the build directory, on the replay's DT_RUNPATH only, not on LD_LIBRARY_PATH
    tool = setup.path / "build" / "tools" / "glim_localization_replay"
    tool.rename(f"{tool}.sh")
    elf_with_path(str(tool), "$ORIGIN/..", runpath=True)
    (setup.path / "libs" / "libodometry_localization_cpu.so").rename(setup.path / "build" / "libodometry_localization_cpu.so")
    status, text = setup()
    assert status == 0, text
    key = json.loads((setup.path / "sweep" / "replay_key.json").read_text())
    assert f"binary:{setup.path / 'build' / 'libodometry_localization_cpu.so'}" in key["components"]
    assert (setup.path / "sweep" / "exact_search" / "argv").is_file()
    (setup.path / "build" / "libodometry_localization_cpu.so").unlink()  # found nowhere: no replay runs
    status, text = setup(out="sweep2")
    assert status == 1 and "libodometry_localization_cpu.so" in text and "cannot hash the replay binary" in text, text
    assert not (setup.path / "sweep2" / "exact_nosearch").exists()


def test_bad_arguments_and_inputs(setup):
    assert setup("a", "b")[0] == 2 and setup("-x", "b", "c")[0] == 2
    (setup.path / "smoke" / "smoke_summary.json").unlink()
    status, text = setup()
    assert status == 1 and "not a passing smoke_os1_128.sh run" in text and not (setup.path / "sweep").exists()
    (setup.path / "smoke" / "smoke_summary.json").write_text("{}")
    key = (setup.path / "smoke" / "cache_key_prefix.json").read_text()
    (setup.path / "smoke" / "cache_key_prefix.json").write_text(json.dumps(cache.make_key(values=["label=other"])))
    status, text = setup()
    assert status == 1 and "map_prefix" in text and "is not the map of that smoke run" in text and not (setup.path / "sweep").exists()
    (setup.path / "smoke" / "cache_key_prefix.json").write_text(key)
    args = json.loads((setup.path / "smoke" / "replay_heldout" / "replay_args.json").read_text())
    (setup.path / "smoke" / "replay_heldout" / "replay_args.json").write_text(json.dumps({**args, "map": str(setup.path / "cache" / "map_full" / "compiled")}))
    status, text = setup()
    assert status == 1 and "the smoke run localized on" in text and not (setup.path / "sweep").exists()


def test_lock_file_checks(setup):
    status, text = setup(str(setup.path / "smoke"), str(setup.path / "typo"), str(setup.path / "sweep"))
    assert status == 1 and "is not a smoke map cache" in text and not (setup.path / "typo").exists()
    (setup.path / "cache" / ".lock").symlink_to(setup.path / "elsewhere")
    status, text = setup()
    assert status == 1 and ".lock' is a symlink" in text and not (setup.path / "elsewhere").exists()


def test_holds_the_cache_lock(setup):
    with open(setup.path / "cache" / ".lock", "a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        status, text = setup()
        assert status == 1 and "another run holds" in text and not (setup.path / "sweep").exists()
    # The lock is held for the whole sweep: the stub replay finds it taken
    tool = setup.path / "build" / "tools" / "glim_localization_replay"
    tool.write_text(REPLAY + f"""{sys.executable} -c 'import fcntl, sys
try: fcntl.flock(open(sys.argv[1], "a"), fcntl.LOCK_EX | fcntl.LOCK_NB)
except OSError: sys.exit(0)
sys.exit(7)' "{setup.path / "cache" / ".lock"}" 9>&-
""")
    status, text = setup()
    assert status == 0 and "exit 7" not in text, text
