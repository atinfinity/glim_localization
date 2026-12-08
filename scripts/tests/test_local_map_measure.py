"""local_map_measure.sh as the host driver, with a stub docker and a stub LOCAL_MAP_DOCKER_RUN: one container per run, the
session checks of bench_session.sh around each, host_check.json, and a repeat that never touches a valid run. The live load is
read (limits far above or below it); bench_loadavg's sysctl fallback with a stub sysctl."""
import json
import os
import shutil
import subprocess

import pytest

REPO = os.path.join(os.path.dirname(__file__), "..", "..")
ARMS = ("false", "today", "opt1", "opt2")
# The container: the run directory (last argument) must be empty, as `fresh` does; then the run writes a result
DRUN = """#!/bin/bash
echo "$*" >> "$STUB_DIR/drun.log"
[[ -z "${FOREIGN_AFTER:-}" ]] || echo intruder > "$STUB_DIR/ps"
dir="$ROOT_ABS/${!#}"
[[ ! -d "$dir" || -z "$(ls -A "$dir")" ]] || exit 2
mkdir -p "$dir" && echo "run $(wc -l < "$STUB_DIR/drun.log")" > "$dir/result.txt"
"""


def script(path, text):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text)
    path.chmod(0o755)


@pytest.fixture
def host(tmp_path):
    repo, stubs = tmp_path / "repo", tmp_path / "stubs"
    for name in ("local_map_measure.sh", "bench_session.sh"):
        script(repo / "scripts" / name, open(os.path.join(REPO, "scripts", name)).read())
    root = repo / "out" / "lm"
    (root / "maps" / "M").mkdir(parents=True)
    (root / "pilot.json").write_text('{"map_used": "M"}')
    script(stubs / "bin" / "docker", '#!/bin/bash\ncat "$STUB_DIR/ps" 2> /dev/null; exit 0\n')
    script(stubs / "drun", DRUN)
    env = {k: v for k, v in os.environ.items() if not k.startswith(("LOCAL_MAP_", "BENCH_"))}
    env.update(PATH=f"{stubs / 'bin'}:{env['PATH']}", STUB_DIR=str(stubs), ROOT_ABS=str(root), LOCAL_MAP_ROOT="out/lm",
               LOCAL_MAP_DOCKER_RUN=str(stubs / "drun"), LOCAL_MAP_HOST_LOAD_LIMIT="100000", LOCAL_MAP_LOAD_WAIT="0")

    def go(*args, **extra):
        p = subprocess.run(["bash", str(repo / "scripts" / "local_map_measure.sh"), *args], capture_output=True, text=True,
                           env=dict(env, **extra))
        log = stubs / "drun.log"
        calls = log.read_text().splitlines() if log.exists() else []
        log.unlink(missing_ok=True)
        return p, calls

    return go, root, stubs


def snapshot(root):
    return {str(p.relative_to(root)): p.read_bytes() for p in sorted(root.rglob("*")) if p.is_file()}


def check(d):
    return json.loads((d / "host_check.json").read_text())


def test_one_container_per_run_with_the_checks_around_it(host):
    go, root, _ = host
    p, calls = go("route")
    assert p.returncode == 0, p.stderr
    assert len(calls) == 12 and all(c.startswith("env LOCAL_MAP_HOST_CHECKED=1 LOCAL_MAP_ROOT=out/lm ") for c in calls)
    assert calls[0].endswith("scripts/local_map_measure.sh one harness false M route/false_1")
    assert p.stdout.count(": before one harness") == 12 and p.stdout.count(": after one harness") == 24
    for arm in ARMS:
        for i in (1, 2, 3):
            assert check(root / "route" / f"{arm}_{i}")["ok"] is True and check(root / "route" / f"{arm}_{i}")["run_exit"] == 0


def test_a_repeat_runs_only_the_moved_run_and_touches_no_valid_one(host):
    go, root, _ = host
    assert go("route")[0].returncode == 0
    (root / "route" / "opt1_2").rename(root / "route" / "opt1_2.invalid-1")
    before = snapshot(root)
    p, calls = go("route")
    assert p.returncode == 0, p.stderr
    assert len(calls) == 1 and calls[0].endswith("one harness opt1 M route/opt1_2")
    after = snapshot(root)
    assert {k: v for k, v in after.items() if not k.startswith("route/opt1_2/")} == before
    assert check(root / "route" / "opt1_2") == dict(check(root / "route" / "opt1_2"), ok=True, run_exit=0)


def test_a_directory_with_files_but_no_ok_check_stops_before_any_run(host):
    go, root, _ = host
    assert go("route")[0].returncode == 0
    (root / "route" / "today_1" / "host_check.json").write_text('{"ok": true, "run_exit": 2}')
    before = snapshot(root)
    p, calls = go("route")
    assert p.returncode == 2 and "move it away" in p.stderr and calls == []
    assert snapshot(root) == before


def test_a_foreign_container_after_a_run_marks_it_and_stops(host):
    go, root, _ = host
    p, calls = go("route", FOREIGN_AFTER="1")
    assert p.returncode == 6 and len(calls) == 1 and check(root / "route" / "false_1")["ok"] is False


def test_a_foreign_container_before_a_run_starts_nothing(host):
    go, root, stubs = host
    (stubs / "ps").write_text("other\n")
    p, calls = go("route")
    assert p.returncode == 6 and calls == [] and not (root / "route").exists()


def test_a_load_above_the_limit_starts_nothing(host):
    go, _, _ = host
    p, calls = go("route", LOCAL_MAP_HOST_LOAD_LIMIT="0")
    assert p.returncode == 8 and calls == []


def test_a_load_file_is_refused_on_the_host(host, tmp_path):
    go, _, _ = host
    (tmp_path / "load").write_text("0.1 0.1 0.1\n")
    for hook in ("BENCH_LOADAVG", "BENCH_PROC_LOADAVG"):
        p, calls = go("route", **{hook: str(tmp_path / "load")})
        assert p.returncode == 2 and f"{hook} is set" in p.stderr and "live load" in p.stderr and calls == []


def test_a_run_in_the_container_needs_the_host_driver(host):
    go, _, _ = host
    p, _ = go("one", "harness", "today", "M", "route/today_1")
    assert p.returncode == 2 and "LOCAL_MAP_HOST_CHECKED" in p.stderr
    p, _ = go("route", LOCAL_MAP_HOST_CHECKED="1")
    assert p.returncode == 2 and "runs on the host" in p.stderr


def bench(stubs, sysctl, opt_in=True, **env):
    script(stubs / "bin" / "sysctl", sysctl)
    cmd = f"source {os.path.join(REPO, 'scripts', 'bench_session.sh')}; bench_load_source; bench_loadavg"
    e = {k: v for k, v in os.environ.items() if not k.startswith("BENCH_")}
    e.update({"PATH": f"{stubs / 'bin'}:{e['PATH']}", "BENCH_PROC_LOADAVG": str(stubs / "no_proc_loadavg"), **env})
    if opt_in:
        e["BENCH_LOAD_SYSCTL"] = "1"
    return subprocess.run(["bash", "-c", cmd], capture_output=True, text=True, env=e)


def test_without_proc_loadavg_the_load_is_the_sysctl_reading(tmp_path):
    p = bench(tmp_path, '#!/bin/bash\n[[ "$*" == "-n vm.loadavg" ]] && echo "{ 2.73 2.30 2.06 }"\n')
    assert p.returncode == 0 and p.stdout.splitlines() == ["sysctl vm.loadavg", "2.73 2.30 2.06"]
    for bad in ("exit 1", "echo '{ x 2 3 }'", "echo"):
        assert bench(tmp_path, f"#!/bin/bash\n{bad}\n").returncode == 1  # no reading is never a quiet host


def test_without_the_opt_in_a_host_without_proc_loadavg_has_no_reading(tmp_path):
    # sim_benchmark.sh and sim_node_memory.sh do not opt in: on the Mac they still stop (unreadable), as before
    p = bench(tmp_path, "#!/bin/bash\necho '{ 0.10 0.20 0.30 }'\n", opt_in=False)
    assert p.returncode == 1 and p.stdout.splitlines() == [str(tmp_path / "no_proc_loadavg")]
    p = subprocess.run(["bash", "-c", f"source {os.path.join(REPO, 'scripts', 'bench_session.sh')}; bench_wait_load 100 0"],
                       env={k: v for k, v in dict(os.environ, PATH=f"{tmp_path / 'bin'}:{os.environ['PATH']}",
                                                  BENCH_PROC_LOADAVG=str(tmp_path / "no_proc_loadavg")).items()
                            if k not in ("BENCH_LOADAVG", "BENCH_LOAD_SYSCTL")})
    assert p.returncode == 2


def test_a_load_file_still_wins_and_proc_comes_before_sysctl(tmp_path):
    (tmp_path / "f").write_text("0.5 0.6 0.7 1/1 1\n")
    p = bench(tmp_path, "#!/bin/bash\necho '{ 9 9 9 }'\n", BENCH_LOADAVG=str(tmp_path / "f"))
    assert p.stdout.splitlines()[1] == "0.5 0.6 0.7"
    p = bench(tmp_path, "#!/bin/bash\necho '{ 9 9 9 }'\n", BENCH_PROC_LOADAVG=str(tmp_path / "f"))
    assert p.stdout.splitlines() == [str(tmp_path / "f"), "0.5 0.6 0.7"]


@pytest.mark.skipif(os.path.exists("/proc/loadavg"), reason="the Mac path: a host without /proc/loadavg")
def test_the_mac_host_limit_is_4(host):
    go, root, stubs = host
    script(stubs / "bin" / "sysctl", "#!/bin/bash\necho '{ 3.99 1 1 }'\n")
    p, calls = go("route", LOCAL_MAP_HOST_LOAD_LIMIT="")
    assert p.returncode == 0 and "host load from sysctl vm.loadavg, limit 4.0" in p.stdout and len(calls) == 12
    shutil.rmtree(root / "route")
    script(stubs / "bin" / "sysctl", "#!/bin/bash\necho '{ 4.0 1 1 }'\n")
    p, calls = go("route", LOCAL_MAP_HOST_LOAD_LIMIT="")
    assert p.returncode == 8 and calls == []


def test_every_yard_run_subscribes_the_clouds_reliable(host):
    go, _, _ = host
    p, _ = go("--print", "yard")
    assert p.returncode == 0, p.stderr
    configs = [line for line in p.stdout.splitlines() if "sim/scripts/ros_config.py" in line]
    assert len(configs) == 3 and all(line.rstrip().endswith(" --arm R") for line in configs)  # --print shows one repetition


@pytest.mark.parametrize("sub,arms", [("route", {"opt1": "3.0", "today": "0.5"}), ("yard", {"B": "3.0", "C": "0.5"})])
def test_option_1_and_b_use_the_3_m_overview_of_issue_310(host, sub, arms):
    go, _, _ = host
    p, _ = go("--print", sub)
    assert p.returncode == 0, p.stderr
    keys = [line for line in p.stdout.splitlines() if line.startswith("+ set_keys")]
    for arm, voxel in arms.items():
        want = {"opt1": "publish_local_map=true", "today": "publish_local_map=false",
                "B": "local_map_update_distance", "C": "publish_local_map=false"}[arm]
        hits = [line for line in keys if want in line and f"map_cloud_voxel={voxel}" in line]
        assert hits, (arm, keys)
    assert "map_cloud_voxel=2.0" not in p.stdout


@pytest.mark.skipif(os.geteuid() != 0, reason="the container user is root; the hand-back runs only as root")
def test_a_run_as_root_hands_the_output_back_to_the_owner_of_the_repository(host):
    go, root, _ = host
    repo = root.parent.parent
    os.chown(repo, 1234, 2345)
    (root / "maps" / "M" / "tile").write_text("x")
    p, _ = go("one", "nothing", LOCAL_MAP_HOST_CHECKED="1")  # dies after the hand-back is set; only on_exit chowns, so it ran
    assert p.returncode == 2 and "unknown run" in p.stderr
    owners = {(q.stat().st_uid, q.stat().st_gid) for q in [root, *root.rglob("*")]}
    assert owners == {(1234, 2345)}
