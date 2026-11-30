import json
import os
import stat
import subprocess
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "sim", "scripts"))
import bench_maps  # noqa: E402

PCDS = {"same": b"points of the recording", "added6": b"points with boxes", "walls": b"two walls"}

# A map_compiler stand-in: <source> <map dir> [options] --export-pcd <export>. The tile and the export are the
# source with the options; every call is appended to "$STUB_LOG".
STUB = """#!/bin/bash
echo "$*" >> "$STUB_LOG"
[[ -z "$STUB_FAIL" || "$1" != *"$STUB_FAIL"* ]] || { echo "boom: cannot read the PCD"; exit 3; }
mkdir -p "$2/sub"
cat "$1" > "$2/tile_0_0.bin"
echo "tile" > "$2/sub/meta"
for last; do :; done
{ cat "$1"; echo "$*" | grep -o -- '--num-threads [0-9]*'; } > "$last"
"""


def sha(data):
    return bench_maps.hashlib.sha256(data).hexdigest()


@pytest.fixture
def rec(tmp_path, monkeypatch):
    """A recording: map.pcd, the variants of sim_scenarios.sh and a stub compiler."""
    out = tmp_path / "out"
    root = out / "scenarios" / "mapchange_maps"
    variants = {}
    for name, data in PCDS.items():
        (root / name).mkdir(parents=True)
        (root / name / "map.pcd").write_bytes(data)
        variants[name] = {"removed": ["wall"] if name == "walls" else [], "added": ["a"] if name == "added6" else [],
                          "map_sha256": sha(data)}
    (root / "variants.json").write_text(json.dumps({"variants": variants}))
    (out / "map.pcd").write_bytes(PCDS["same"])
    stub = tmp_path / "map_compiler"
    stub.write_text(STUB)
    stub.chmod(stub.stat().st_mode | stat.S_IEXEC)
    monkeypatch.setenv("STUB_LOG", str(tmp_path / "calls.log"))
    monkeypatch.setenv("STUB_FAIL", "")
    return out


def stub(rec):
    return str(rec.parent / "map_compiler")


def calls(rec):
    path = rec.parent / "calls.log"
    return path.read_text().splitlines() if path.exists() else []


def main(*args):
    return bench_maps.main([str(a) for a in args])


def test_same_is_added_first_and_names_are_unique(rec):
    assert bench_maps.check(str(rec), "added6")[0] == ["same", "added6"]
    assert bench_maps.check(str(rec), "walls,same,walls")[0] == ["walls", "same"]


@pytest.mark.parametrize("text", ["", "added6,", "../x", "Same", "a b", "same/../x", "1abc"])
def test_a_bad_name_is_exit_2_before_any_path(rec, text, capsys):
    assert main("prepare", rec, text, "--compiler", stub(rec)) == 2
    assert not (rec / "bench").exists()
    assert calls(rec) == []


def test_unknown_variant_is_exit_2(rec, capsys):
    assert main("check", rec, "no_such") == 2
    assert "unknown variant" in capsys.readouterr().err


def test_a_pcd_that_does_not_match_its_sha_is_exit_2(rec, capsys):
    (rec / "scenarios" / "mapchange_maps" / "added6" / "map.pcd").write_bytes(b"edited")
    assert main("prepare", rec, "added6", "--compiler", stub(rec)) == 2
    assert "sha256" in capsys.readouterr().err
    assert calls(rec) == []


def test_a_same_pcd_that_differs_from_the_recording_is_exit_2(rec, capsys):
    (rec / "map.pcd").write_bytes(b"another recording")
    assert main("prepare", rec, "added6", "--compiler", stub(rec)) == 2
    assert "map.pcd" in capsys.readouterr().err


def test_missing_variants_json_is_exit_2(rec):
    os.remove(rec / "scenarios" / "mapchange_maps" / "variants.json")
    assert main("check", rec, "same") == 2


def test_prepare_compiles_each_variant_once_and_records_it(rec, capsys):
    assert main("prepare", rec, "walls,added6", "--compiler", stub(rec)) == 0
    assert capsys.readouterr().out.strip() == "variants=same,walls,added6"
    assert len(calls(rec)) == 3
    for line in calls(rec):
        assert "--grid-size 50 --voxel-size 0.1 --num-threads 1 --export-pcd" in line
    base = rec / "bench" / "maps" / "walls"
    record = json.loads((base / "map.json").read_text())
    assert sorted(record) == sorted(["variant", "removed", "added", "source_pcd_sha256", "export_sha256",
                                     "map_tree_sha256", "map_compiler_sha256", "map_compiler_args"])
    assert record["variant"] == "walls" and record["removed"] == ["wall"] and record["added"] == []
    assert record["source_pcd_sha256"] == sha(PCDS["walls"])
    assert record["export_sha256"] == bench_maps.sha256_file(str(base / "map_export.pcd"))
    assert record["map_tree_sha256"] == bench_maps.tree_sha256(str(base / "map"))
    assert record["map_compiler_sha256"] == bench_maps.sha256_file(stub(rec))
    assert record["map_compiler_args"] == bench_maps.COMPILER_ARGS
    assert (base / "map" / "sub" / "meta").exists()  # the tree, not only the top level


def test_a_second_prepare_gives_the_same_hashes(rec):
    assert main("prepare", rec, "added6", "--compiler", stub(rec)) == 0
    first = (rec / "bench" / "maps" / "added6" / "map.json").read_text()
    assert main("prepare", rec, "added6", "--compiler", stub(rec)) == 0
    assert (rec / "bench" / "maps" / "added6" / "map.json").read_text() == first


def test_the_tree_hash_sees_content_and_names(tmp_path):
    (tmp_path / "a").mkdir()
    (tmp_path / "a" / "x").write_bytes(b"1")
    one = bench_maps.tree_sha256(str(tmp_path / "a"))
    (tmp_path / "a" / "x").write_bytes(b"2")
    two = bench_maps.tree_sha256(str(tmp_path / "a"))
    os.rename(tmp_path / "a" / "x", tmp_path / "a" / "y")
    assert len({one, two, bench_maps.tree_sha256(str(tmp_path / "a"))}) == 3


def test_a_failed_compile_leaves_no_maps(rec, monkeypatch, capsys):
    assert main("prepare", rec, "added6", "--compiler", stub(rec)) == 0  # an earlier, complete prepare
    monkeypatch.setenv("STUB_FAIL", "walls")
    assert main("prepare", rec, "added6,walls", "--compiler", stub(rec)) == 1
    assert not (rec / "bench" / "maps").exists()
    err = capsys.readouterr().err
    assert "map_compiler failed for walls" in err and "boom: cannot read the PCD" in err


def test_a_rejected_prepare_removes_earlier_maps_too(rec):
    assert main("prepare", rec, "added6", "--compiler", stub(rec)) == 0
    assert main("prepare", rec, "no_such", "--compiler", stub(rec)) == 2
    assert not (rec / "bench" / "maps").exists()


def test_paths_without_a_variant_are_the_recordings(rec):
    out = str(rec)
    assert bench_maps.paths(out, "glim", 2) == {
        "map": f"{out}/map", "export": f"{out}/map_export.pcd", "run_dir": f"{out}/bench/glim/run2"}


def test_paths_with_a_variant_are_the_variants(rec):
    out = str(rec)
    assert bench_maps.paths(out, "lidarloc", "3", "walls") == {
        "map": f"{out}/bench/maps/walls/map", "export": f"{out}/bench/maps/walls/map_export.pcd",
        "run_dir": f"{out}/bench/maps/walls/lidarloc/run3"}


@pytest.mark.parametrize("args", [("glim", "1", "../x"), ("glim", "1", "a/b"), ("nope", "1"), ("glim", "0"),
                                  ("glim", "x"), ("glim", "1", "")])
def test_paths_rejects_bad_input(rec, args):
    with pytest.raises(bench_maps.SetupError):
        bench_maps.paths(str(rec), *args)


def test_paths_exit_code_for_a_bad_variant(rec, capsys):
    assert main("paths", rec, "glim", 1, "../x") == 2


def test_paths_prints_three_lines(rec, capsys):
    assert main("paths", rec, "glim", 1, "added6") == 0
    assert capsys.readouterr().out.splitlines() == [f"{rec}/bench/maps/added6/map",
                                                    f"{rec}/bench/maps/added6/map_export.pcd",
                                                    f"{rec}/bench/maps/added6/glim/run1"]


def test_ref_hashes_the_map_the_node_was_given(rec):
    assert main("prepare", rec, "walls", "--compiler", stub(rec)) == 0
    base = rec / "bench" / "maps" / "walls"
    record = json.loads((base / "map.json").read_text())
    run_dir = base / "glim" / "run1"
    run_dir.mkdir(parents=True)
    (run_dir / "launch.txt").write_text(f"ros2 launch pkg x.py config_path:={run_dir}/config map_path:={base}/map \n")
    assert main("ref", "walls", run_dir) == 0
    assert json.loads((run_dir / "map_ref.json").read_text()) == {
        "variant": "walls", "export_sha256": record["export_sha256"], "map_tree_sha256": record["map_tree_sha256"]}
    # the node was given the recording's map: the reference says so, whatever the variant name is
    (rec / "map").mkdir()
    (rec / "map" / "tile").write_bytes(b"recording")
    (rec / "map_export.pcd").write_bytes(b"recording export")
    (run_dir / "launch.txt").write_text(f"ros2 launch pkg x.py map_path:={rec}/map\n")
    assert main("ref", "walls", run_dir) == 0
    ref = json.loads((run_dir / "map_ref.json").read_text())
    assert ref["export_sha256"] != record["export_sha256"] and ref["map_tree_sha256"] != record["map_tree_sha256"]


def test_ref_of_a_baseline_reads_the_overrides(rec):
    assert main("prepare", rec, "walls", "--compiler", stub(rec)) == 0
    base = rec / "bench" / "maps" / "walls"
    record = json.loads((base / "map.json").read_text())
    run_dir = base / "lidarloc" / "run1"
    (run_dir / "params").mkdir(parents=True)
    (run_dir / "launch.txt").write_text("ros2 launch lidar x.py localization_param_dir:=/p\n")
    (run_dir / "params" / "overrides.json").write_text(json.dumps({"source_map": str(base / "map_export.pcd")}))
    assert main("ref", "walls", run_dir) == 0
    ref = json.loads((run_dir / "map_ref.json").read_text())
    assert (ref["export_sha256"], ref["map_tree_sha256"]) == (record["export_sha256"], record["map_tree_sha256"])


def test_load_appends_before_and_after_to_host_json(rec):
    (rec / "bench").mkdir()
    (rec / "bench" / "host.json").write_text(json.dumps({"cpu": "x"}))
    assert main("load", rec, "glim", 1, "same", "0.1 0.2 0.3", "1.5 0.9 0.4") == 0
    assert main("load", rec, "lidarloc", 1, "same", "1.5 0.9 0.4", "2.0 1.0 0.5") == 0
    host = json.loads((rec / "bench" / "host.json").read_text())
    assert host["cpu"] == "x" and len(host["loads"]) == 2
    assert host["loads"][0] == {"method": "glim", "run": 1, "variant": "same", "before": ["0.1", "0.2", "0.3"],
                                "after": ["1.5", "0.9", "0.4"]}


def test_the_cli_runs_as_a_script(rec):
    done = subprocess.run([sys.executable, bench_maps.__file__, "check", str(rec), "added6"],
                          capture_output=True, text=True, check=False)
    assert (done.returncode, done.stdout.strip()) == (0, "variants=same,added6")


def run_dir_with(tmp_path, clouds):
    run_dir = tmp_path / "run1"
    run_dir.mkdir()
    (run_dir / "clouds.csv").write_text("stamp_ns,recv_ns\n" + "".join(f"{i},{i}\n" for i in range(clouds)))
    (run_dir / "resources.json").write_text(json.dumps({"pid": 1}))
    return run_dir


def test_finish_keeps_the_run_when_every_cloud_arrived(tmp_path):
    run_dir = run_dir_with(tmp_path, 5)
    assert main("finish", run_dir, 5, 0) == 0
    assert json.loads((run_dir / "resources.json").read_text()) == {"pid": 1}


def test_finish_removes_the_run_when_a_cloud_is_missing(tmp_path):
    run_dir = run_dir_with(tmp_path, 4)
    assert main("finish", run_dir, 5, 1) == 1
    assert not (run_dir / "resources.json").exists()


def test_finish_records_a_node_that_exited(tmp_path):
    run_dir = run_dir_with(tmp_path, 5)
    assert main("finish", run_dir, 5, 1) == 0
    assert json.loads((run_dir / "resources.json").read_text()) == {"pid": 1, "node_exited": True}


def test_finish_removes_resources_on_any_error(tmp_path):
    run_dir = run_dir_with(tmp_path, 5)
    assert main("finish", run_dir, "not a number", 0) == 1
    assert not (run_dir / "resources.json").exists()
    (tmp_path / "b").mkdir()
    run_dir = run_dir_with(tmp_path / "b", 5)
    os.remove(run_dir / "clouds.csv")
    assert main("finish", run_dir, 5, 0) == 1
    assert not (run_dir / "resources.json").exists()


def test_finish_removes_the_run_when_there_are_extra_clouds(tmp_path):
    run_dir = run_dir_with(tmp_path, 6)
    assert main("finish", run_dir, 5, 0) == 1
    assert not (run_dir / "resources.json").exists()


def test_count_counts_only_the_topic(monkeypatch):
    import types

    messages = ["/cloud"] * 3 + ["/imu"] * 4

    class Reader:
        def open(self, *_):
            pass

        def set_filter(self, flt):
            self.queue = [m for m in self.queue if m in flt.topics]

        def has_next(self):
            return bool(self.queue)

        def read_next(self):
            self.queue.pop(0)

        def __init__(self):
            self.queue = list(messages)

    class Filter:
        def __init__(self, topics):
            self.topics = topics

    fake = types.SimpleNamespace(SequentialReader=Reader, StorageOptions=lambda **_: None,
                                 ConverterOptions=lambda *_: None, StorageFilter=Filter)
    monkeypatch.setitem(sys.modules, "rosbag2_py", fake)
    assert bench_maps.count_messages("bag", "/cloud") == 3


# ---- the shell scripts, with stubs for ros2, docker and the recorder (no simulator, no Docker) ----
REPO = os.path.join(os.path.dirname(__file__), "..", "..")
SHIM = """#!/bin/bash
# python3 of the tests: what needs ROS is replaced, the rest runs.
case "$1" in
  */bench_params.py)
    dest="$5"; src="$3/map_export.pcd"
    for ((i = 1; i < $#; i++)); do [[ "${!i}" == --map ]] && j=$((i + 1)) && src="${!j}"; done
    mkdir -p "$dest"; printf '{"source_map": "%s"}' "$src" > "$dest/overrides.json"; echo lidar ;;
  */ros_config.py) mkdir -p "$3" ;;
  */bench_maps.py) if [[ "$2" == count ]]; then echo "${FAKE_BAG_CLOUDS:-5}"; else exec "$REAL_PY" "$@"; fi ;;
  *) exec "$REAL_PY" "$@" ;;
esac
"""
ROS2 = """#!/bin/bash
case "$1" in
  launch) echo "active: waiting for"; /bin/sleep 60 & p=$!; echo $p > "$STUB_DIR/node.pid"
          trap 'kill $p; exit 0' TERM; wait $p; exit 0 ;;
  bag) [[ -z "$STUB_KILL_NODE" ]] || kill "$(cat "$STUB_DIR/node.pid")"; /bin/sleep 0.2
       [[ -z "$STUB_PLAY_FAIL" ]] || exit 1; exit 0 ;;
  pkg) echo "$STUB_DIR" ;;
  lifecycle) echo active ;;
esac
"""
PGREP = """#!/bin/bash
for _ in $(seq 100); do [[ -s "$STUB_DIR/node.pid" ]] && cat "$STUB_DIR/node.pid" && exit 0; /bin/sleep 0.05; done
exit 1
"""
RECORDER = r"""#!/usr/bin/env python3
import json, os, signal, sys, time
a = sys.argv
out, ready = a[a.index("--out") + 1], a[a.index("--ready-file") + 1]
def stop(*_):
    time.sleep(float(os.environ.get("FAKE_DELAY", "0")))  # a recorder that is slow to write its files
    n = int(os.environ.get("FAKE_CLOUDS", "5"))
    open(os.path.join(out, "clouds.csv"), "w").write("stamp_ns,recv_ns\n" + "".join(f"{i},{i}\n" for i in range(n)))
    open(os.path.join(out, "poses.csv"), "w").write("stamp_ns\n")
    json.dump({"pid": 1}, open(os.path.join(out, "resources.json"), "w"))
    print("bench_recorder: done")
    sys.exit(0)
signal.signal(signal.SIGTERM, stop)
open(ready, "w").close()
while True:
    time.sleep(0.05)
"""


def script(path, text, mode=0o755):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text)
    path.chmod(mode)
    return path


@pytest.fixture
def harness(tmp_path, rec):
    """bench_run.sh in a copy of the tree with stubs; rec is the out directory with maps prepared."""
    repo = tmp_path / "repo"
    for name in ("bench_run.sh", "bench_maps.py"):
        script(repo / "sim" / "scripts" / name, open(os.path.join(REPO, "sim", "scripts", name)).read())
    script(repo / "sim" / "scripts" / "bench_recorder.py", RECORDER)
    bin_dir = tmp_path / "bin"
    stubs = tmp_path / "stubs"
    stubs.mkdir()
    script(bin_dir / "python3", SHIM)
    script(bin_dir / "ros2", ROS2)
    script(bin_dir / "pgrep", PGREP)
    script(bin_dir / "sleep", "#!/bin/bash\nexec /bin/sleep 0.02\n")
    (stubs / "setup.bash").write_text("")
    for name in ("config",):
        (rec / name).mkdir()
    (rec / "map").mkdir()
    (rec / "map" / "tile").write_bytes(b"recording")
    (rec / "map_export.pcd").write_bytes(b"recording export")
    (rec / "traj_gt.txt").write_text("0 0 0 0 0 0 0 1\n")
    (rec / "bench" / "bag").mkdir(parents=True)
    assert main("prepare", rec, "walls", "--compiler", stub(rec)) == 0
    env = dict(os.environ, PATH=f"{bin_dir}:{os.environ['PATH']}", REAL_PY=sys.executable, STUB_DIR=str(stubs),
               GLIM_LOC_PYTHON=str(bin_dir / "python3"), BENCH_COLCON_SETUP=str(stubs / "setup.bash"),
               BENCH_BASELINE_SETUP=str(stubs / "setup.bash"))

    def run(method, variant=None, run_no=1, **extra):
        cmd = ["bash", str(repo / "sim" / "scripts" / "bench_run.sh"), str(rec), method, str(run_no)]
        done = subprocess.run(cmd + ([variant] if variant else []), env=dict(env, **extra), capture_output=True,
                              text=True, check=False, timeout=60)
        base = rec / "bench" / ("maps/" + variant if variant else "") / method / f"run{run_no}"
        return done, base

    run.repo = repo
    return run


@pytest.mark.parametrize("method", ["glim", "lidarloc"])
def test_run_on_a_variant_keeps_the_run_and_the_reference(rec, harness, method):
    done, base = harness(method, "walls")
    assert done.returncode == 0, done.stderr
    record = json.loads((rec / "bench/maps/walls/map.json").read_text())
    assert json.loads((base / "map_ref.json").read_text()) == {
        "variant": "walls", "export_sha256": record["export_sha256"], "map_tree_sha256": record["map_tree_sha256"]}
    assert "node_exited" not in json.loads((base / "resources.json").read_text())
    if method == "glim":
        assert f"map_path:={rec}/bench/maps/walls/map" in (base / "launch.txt").read_text()


def test_the_reference_would_catch_a_node_launched_on_the_recordings_map(rec, harness):
    path = harness.repo / "sim" / "scripts" / "bench_run.sh"
    text = path.read_text()
    assert 'map_path:="${map_dir}"' in text
    path.write_text(text.replace('map_path:="${map_dir}"', 'map_path:="${out}/map"'))
    done, base = harness("glim", "walls")
    record = json.loads((rec / "bench/maps/walls/map.json").read_text())
    ref = json.loads((base / "map_ref.json").read_text())
    assert ref["map_tree_sha256"] != record["map_tree_sha256"]


def test_a_plain_run_has_no_reference_and_the_same_paths(rec, harness):
    done, base = harness("lidarloc_noimu")
    assert done.returncode == 0, done.stderr
    assert base == rec / "bench" / "lidarloc_noimu" / "run1"
    assert (base / "resources.json").exists() and not (base / "map_ref.json").exists()


@pytest.mark.parametrize("variant", [None, "walls"])
def test_a_node_that_died_is_recorded(rec, harness, variant):
    done, base = harness("glim", variant, STUB_KILL_NODE="1")
    assert done.returncode == 0, done.stderr
    assert json.loads((base / "resources.json").read_text())["node_exited"] is True


@pytest.mark.parametrize("variant", [None, "walls"])
@pytest.mark.parametrize("extra", [{"STUB_PLAY_FAIL": "1"}, {"FAKE_BAG_CLOUDS": "6"}, {"FAKE_CLOUDS": "4"}])
def test_an_unfinished_run_leaves_no_resources(rec, harness, variant, extra):
    done, base = harness("glim", variant, FAKE_DELAY="0.5", **extra)
    assert done.returncode != 0
    import time

    time.sleep(1.0)  # a recorder that was not waited for would write its files after the script is gone
    assert not (base / "resources.json").exists()


def test_a_bad_variant_name_runs_nothing(rec, harness):
    done, _ = harness("glim", "../x")
    assert done.returncode == 2
    assert not (rec / "bench" / "glim").exists()


# sim_benchmark.sh with a docker stub: it logs the calls, runs the host side for real
DOCKER = """#!/bin/bash
echo "$*" >> "$STUB_DIR/docker.log"
[[ "$1" != image ]] || { echo sha256:abc; exit 0; }
[[ "$1" == compose ]] || exit 0
case "$*" in
  *" build "*) exit 0 ;;
  *host.json*) cat > "$STUB_DIR/host.json"; exit 0 ;;
  *bench_run.sh*) [[ -z "$STUB_FAIL_ON" || "$*" != *"$STUB_FAIL_ON"* ]] || exit "${STUB_FAIL_RC:-1}"; exit 0 ;;
  *compare_methods.py*)
    args=("$@"); for i in "${!args[@]}"; do [[ "${args[$i]}" == bash ]] && break; done
    GLIM_LOC_PYTHON="$STUB_DIR/pyrec" bash "${args[@]:$((i + 1))}"; exit $? ;;
esac
exit 0
"""
@pytest.fixture
def session(tmp_path, rec):
    import shutil

    repo = tmp_path / "srepo"
    script(repo / "scripts" / "sim_benchmark.sh", open(os.path.join(REPO, "scripts", "sim_benchmark.sh")).read())
    script(repo / "sim" / "scripts" / "bench_maps.py", open(os.path.join(REPO, "sim", "scripts", "bench_maps.py")).read())
    shutil.copytree(rec, repo / "out" / "t")
    for f in (".sim_eval_out", "traj_gt.txt", "map_export.pcd"):
        (repo / "out" / "t" / f).write_text("x")
    for d in ("config", "map", "bag"):
        (repo / "out" / "t" / d).mkdir()
    bin_dir = tmp_path / "sbin"
    stubs = tmp_path / "sstubs"
    stubs.mkdir()
    script(bin_dir / "docker", DOCKER)
    script(bin_dir / "nproc", "#!/bin/bash\necho 8\n")
    script(bin_dir / "lscpu", "#!/bin/bash\necho 'Model name: test cpu'\n")
    script(stubs / "pyrec", "#!/bin/bash\necho \"$@\" > \"$STUB_DIR/compare_args.txt\"\nexit ${STUB_COMPARE_EXIT:-0}\n")
    env = dict(os.environ, PATH=f"{bin_dir}:{os.environ['PATH']}", STUB_DIR=str(stubs))

    def go(*args, **extra):
        done = subprocess.run(["bash", str(repo / "scripts" / "sim_benchmark.sh"), *args], env=dict(env, **extra),
                              capture_output=True, text=True, check=False, timeout=120)
        log = (stubs / "docker.log").read_text().splitlines() if (stubs / "docker.log").exists() else []
        return done, log, stubs

    return go


def test_a_session_survives_a_failed_run_and_compares(session):
    import argparse

    done, log, stubs = session("t", "1", "walls", STUB_FAIL_ON="lidarloc 1 walls")
    runs = [line for line in log if "bench_run.sh" in line]
    assert len(runs) == 6  # (same, walls) x 3 methods: the failure did not end the session
    assert done.returncode == 1
    assert "FAILED: lidarloc on walls, run 1" in done.stderr
    assert not any("bench_maps.py load" in line and "lidarloc 1 walls" in line for line in log)
    host = json.loads((stubs / "host.json").read_text())
    assert host["methods"] == ["glim", "lidarloc", "lidarloc_noimu"] and host["variants"] == ["same", "walls"]
    first_run = next(i for i, line in enumerate(log) if "bench_run.sh" in line)
    assert any("host.json" in line for line in log[:first_run])  # written before the first run
    # the real parser of scripts/compare_methods.py: main() parses, then we stop it
    pytest.importorskip("evo")  # scripts/compare_methods.py imports evaluate.py
    sys.path.insert(0, os.path.join(REPO, "scripts"))
    import compare_methods

    class Parsed(Exception):
        pass

    real = argparse.ArgumentParser.parse_args

    def capture(self, args=None, namespace=None):
        found = real(self, args, namespace)  # exits 2 on an unknown argument
        raise Parsed(found)

    words = (stubs / "compare_args.txt").read_text().split()
    try:
        argparse.ArgumentParser.parse_args = capture
        with pytest.raises(Parsed) as caught:
            compare_methods.main(words[1:])  # the script path first
    finally:
        argparse.ArgumentParser.parse_args = real
    args = caught.value.args[0]
    assert args.maps and args.bench.endswith("/bench") and args.settle == 2.0


def test_the_session_exit_codes_and_the_plain_call(session):
    done, log, stubs = session("t", "1", "walls", STUB_COMPARE_EXIT="3")
    assert done.returncode == 3 and "INVALID SESSION" in done.stderr
    done, log, stubs = session("t", "1", "walls")
    assert done.returncode == 0, done.stderr


def test_without_maps_the_compare_has_no_maps_option_and_host_json_no_variants(session):
    done, log, stubs = session("t", "1", STUB_FAIL_ON="never")
    assert done.returncode == 0, done.stderr
    assert "--maps" not in (stubs / "compare_args.txt").read_text()
    assert "variants" not in json.loads((stubs / "host.json").read_text())
    assert not any("bench_maps.py" in line for line in log)


def test_unknown_maps_stop_before_anything_is_built(session):
    done, log, _ = session("t", "1", "no_such")
    assert done.returncode == 2
    assert log == []


@pytest.mark.parametrize("code", [130, 143, 125])
def test_an_interrupt_or_a_failing_docker_stops_the_session(session, code):
    done, log, _ = session("t", "1", "walls", STUB_FAIL_ON="lidarloc 1 same", STUB_FAIL_RC=str(code))
    assert done.returncode == code
    assert "STOPPED" in done.stderr
    assert len([line for line in log if "bench_run.sh" in line]) == 2  # glim, then the failing lidarloc
    assert not any("compare_methods.py" in line for line in log)
