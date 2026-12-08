import json
import math
import os
import re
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
SHA='import hashlib, sys; print(hashlib.sha256(open(sys.argv[1], "rb").read()).hexdigest())'
case "$1" in
  */bench_params.py)
    dest="$5"; src="$3/map_export.pcd"
    for ((i = 1; i < $#; i++)); do [[ "${!i}" == --map ]] && j=$((i + 1)) && src="${!j}"; done
    mkdir -p "$dest"; echo "${@:6}" > "$STUB_DIR/bench_params.args"; gt=
    [[ " $* " != *" --gt "* ]] || gt=", \\"gt\\": {\\"sha256\\": \\"$("$REAL_PY" -c "$SHA" "${!#}")\\"}"
    printf '{"source_map": "%s"%s}' "$src" "$gt" > "$dest/overrides.json"; echo lidar ;;
  */ros_config.py) mkdir -p "$3"; echo "${@:4}" > "$STUB_DIR/ros_config.args"
    [[ " $* " != *" --gt "* ]] || printf '{"sha256": "%s"}' "$("$REAL_PY" -c "$SHA" "${!#}")" > "$3/gt_ref.json" ;;
  */bench_maps.py) if [[ "$2" == count ]]; then echo "${FAKE_BAG_CLOUDS:-5}"; else exec "$REAL_PY" "$@"; fi ;;
  *) exec "$REAL_PY" "$@" ;;
esac
"""
ROS2 = """#!/bin/bash
case "$1" in
  launch) echo "active: waiting for"; echo "${STUB_BACKEND:-}"; 
          # as the real one: TERM ends the launch and orphans the node, which handles TERM itself; the launch ends with it
          (exec -a "${STUB_NODE_NAME:-/x/lib/glim_localization_ros2/glim_localization_node}" bash -c '
            # the real node writes the stage trace in stop(), on TERM
            stop() { [[ -z "$GLIM_LOCALIZATION_STAGE_TRACE" || -n "$STUB_NO_TRACE" ]] || echo stamp > "$GLIM_LOCALIZATION_STAGE_TRACE"; exit 0; }
            if [[ -n "$STUB_IGNORE_TERM" ]]; then trap "" TERM; else trap stop TERM; fi
            echo $$ > "$STUB_DIR/node.pid"; for _ in $(seq 1200); do /bin/sleep 0.05; done') &
          p=$!; trap 'exit 0' TERM; wait $p; exit 0 ;;
  bag) lines() { cat "$STUB_SAMPLES" | wc -l; }
       if [[ -n "$STUB_SAMPLES" ]]; then  # 12 more GPU samples
         end=$(($(lines) + 12)); while (($(lines) < end)); do /bin/sleep 0.05; done; fi
       [[ -z "$STUB_KILL_NODE" ]] || kill "$(cat "$STUB_DIR/node.pid")"; /bin/sleep 0.2
       [[ -z "$STUB_PLAY_FAIL" ]] || exit 1; exit 0 ;;
  pkg) echo "$STUB_DIR" ;;
  lifecycle) echo active ;;
esac
"""
PGREP = """#!/bin/bash
for _ in $(seq 100); do [[ -s "$STUB_DIR/node.pid" ]] && cat "$STUB_DIR/node.pid" && exit 0; /bin/sleep 0.05; done
exit 1
"""
# The host and the container: 500 MiB without the node, 900 MiB with it
NVIDIA_SMI = """#!/bin/bash
case "$1" in
  -L) echo "GPU 0: test" ;;
  --query-compute-apps=*)
    [[ -z "$STUB_SMI_FAIL" ]] || exit 9
    echo x >> "$STUB_DIR/idle.log"  # busy from the STUB_BUSY-th check on
    [[ -z "$STUB_BUSY" || "$(cat "$STUB_DIR/idle.log" | wc -l)" -lt "$STUB_BUSY" ]] || echo "/opt/x/someone, 10"
    [[ -z "$STUB_APPS" ]] || printf "$STUB_APPS" ;;
  *) if kill -0 "$(cat "$STUB_DIR/node.pid" 2> /dev/null)" 2> /dev/null; then echo "900, 40"; else echo "500, 3"; fi ;;
esac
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
    open(os.path.join(os.environ["STUB_DIR"], "recorder.args"), "w").write(" ".join(a))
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
    for name in ("bench_run.sh", "bench_maps.py", "bench_gpu.py", "bench_init.py"):
        script(repo / "sim" / "scripts" / name, open(os.path.join(REPO, "sim", "scripts", name)).read())
    script(repo / "sim" / "scripts" / "bench_recorder.py", RECORDER)
    bin_dir = tmp_path / "bin"
    stubs = tmp_path / "stubs"
    stubs.mkdir()
    script(bin_dir / "python3", SHIM)
    script(bin_dir / "ros2", ROS2)
    script(bin_dir / "pgrep", PGREP)
    script(bin_dir / "nvidia-smi", NVIDIA_SMI)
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

    def run(method, variant=None, run_no=1, gt=None, offset=None, **extra):
        cmd = ["bash", str(repo / "sim" / "scripts" / "bench_run.sh"), str(rec), method, str(run_no)]
        done = subprocess.run(cmd + ([variant] if variant else []) + (["--gt", str(gt)] if gt else [])
                              + (["--init-offset", offset] if offset else []), env=dict(env, **extra), capture_output=True,
                              text=True, check=False, timeout=60)
        run.node_left = False
        try:  # in the container the orphan ends with it
            os.kill(int((stubs / "node.pid").read_text()), 9)
            run.node_left = True
        except OSError:
            pass
        base = rec / "bench" / (f"offsets/{offset}" if offset else "maps/" + variant if variant else "") / method / f"run{run_no}"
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
[[ -z "$STUB_NO_IMAGE" || "$*" != "image inspect $STUB_NO_IMAGE" ]] || exit 1
[[ "$1" != ps ]] || { [[ -z "$STUB_PS_FAIL" ]] || exit 1; l="$STUB_PS"; [[ -z "$STUB_PS_AFTER" || ! -s "$STUB_DIR/sleep.log" ]] || l="$STUB_PS_AFTER"; tr , '\n' <<< "$l"; exit 0; }
[[ "$1" != image ]] || { echo sha256:abc; exit 0; }
[[ -z "$STUB_CUDA_BUILD_FAIL" || "$*" != *build_cuda.log* ]] || exit 7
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
    script(repo / "scripts" / "bench_session.sh", open(os.path.join(REPO, "scripts", "bench_session.sh")).read())
    for name in ("bench_maps.py", "bench_init.py"):
        script(repo / "sim" / "scripts" / name, open(os.path.join(REPO, "sim", "scripts", name)).read())
    shutil.copytree(rec, repo / "out" / "t")
    for f in (".sim_eval_out", "traj_gt.txt", "map_export.pcd"):
        (repo / "out" / "t" / f).write_text("x")
    for d in ("config", "map", "bag"):
        (repo / "out" / "t" / d).mkdir()
    bin_dir = tmp_path / "sbin"
    stubs = tmp_path / "sstubs"
    stubs.mkdir()
    script(bin_dir / "docker", DOCKER)
    script(bin_dir / "nvidia-smi", NVIDIA_SMI)
    # sleep: no waiting; STUB_LOAD_FALL=<n> makes the load low after n polls
    script(bin_dir / "sleep", "#!/bin/bash\necho \"$*\" >> \"$STUB_DIR/sleep.log\"\n"
           "n=$(wc -l < \"$STUB_DIR/sleep.log\")\n"
           "[[ -z \"$STUB_LOAD_FALL\" || \"$n\" -lt \"$STUB_LOAD_FALL\" ]] || echo '0.10 0.20 0.30 1/100 1' > \"$BENCH_LOADAVG\"\n")
    script(bin_dir / "nproc", "#!/bin/bash\necho 8\n")
    script(bin_dir / "lscpu", "#!/bin/bash\necho 'Model name: test cpu'\n")
    script(stubs / "pyrec", "#!/bin/bash\necho \"$@\" > \"$STUB_DIR/compare_args.txt\"\nexit ${STUB_COMPARE_EXIT:-0}\n")
    (stubs / "loadavg").write_text("0.10 0.20 0.30 1/100 1\n")
    env = dict(os.environ, PATH=f"{bin_dir}:{os.environ['PATH']}", STUB_DIR=str(stubs), ROS_DOMAIN_ID="42",
               GLIM_LOC_IMAGE="dev", GLIM_LOC_BASELINE_IMAGE="base", GLIM_LOC_CUDA_IMAGE="cuda",
               BENCH_LOADAVG=str(stubs / "loadavg"), BENCH_LOAD_POLL="1")
    for name in ("SIM_BENCH_GPU", "SIM_BENCH_GPU_ALLOW", "SIM_BENCH_LOAD_LIMIT", "SIM_BENCH_LOAD_WAIT",
                 "SIM_BENCH_EXPECTED_CONTAINERS", "SIM_BENCH_INIT_OFFSETS", "SIM_BENCH_METHODS",
                 "SIM_BENCH_STAGE_TRACE"):
        env.pop(name, None)

    def go(*args, **extra):
        for name in ("docker.log", "idle.log", "sleep.log"):
            (stubs / name).unlink(missing_ok=True)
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
    assert not any(is_record(line) and "lidarloc 1 walls" in line for line in log)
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
    assert not any("bench_maps.py check" in line or "bench_maps.py prepare" in line for line in log)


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


HIGH = "3.50 2.00 1.00 4/100 1\n"


def records(log, kind):
    return [line for line in log if is_record(line) and f" _ {kind} " in line]


def test_every_run_records_its_load_also_without_maps(session):
    done, log, _ = session("t", "1")
    assert done.returncode == 0, done.stderr
    loads = records(log, "load")
    assert [line.split(" _ load /ws/out/t ")[1].split()[:2] for line in loads] == [
        ["glim", "1"], ["lidarloc", "1"], ["lidarloc_noimu", "1"]]
    assert all("--status" not in line for line in loads)


def test_a_loaded_host_does_not_start_a_run_and_the_session_says_so(session, tmp_path):
    (tmp_path / "sstubs" / "loadavg").write_text(HIGH)
    done, log, stubs = session("t", "1", "walls", SIM_BENCH_LOAD_WAIT="3")
    assert done.returncode == 1
    assert not any("bench_run.sh" in line for line in log)
    assert (stubs / "sleep.log").read_text().split() == ["1"] * 36  # 3 polls of 1 s before each of 6 runs, at both attempts
    skipped = records(log, "load")
    assert len(skipped) == 12 and skipped[:6] == skipped[6:] and all("--status not run: load" in line for line in skipped)
    assert "NOT RUN" in done.stderr and "not run: load" in done.stderr
    assert any("compare_methods.py" in line for line in log)  # the compare still shows what is missing


def test_the_recorded_load_is_the_reading_that_started_the_run(session, tmp_path):
    stub = tmp_path / "sbin" / "docker"
    text = stub.read_text()
    assert text.count('[[ "$1" != ps ]] ||') == 1
    # the second docker ps, after the gate, sees the load rise
    stub.write_text(text.replace('[[ "$1" != ps ]] ||', '[[ "$1" != ps || "$(grep -c "^ps " "$STUB_DIR/docker.log")" -ne 2 ]] '
                                 '|| echo "1.05 0.9 0.8 1/1 1" > "$BENCH_LOADAVG"\n[[ "$1" != ps ]] ||'))
    (tmp_path / "sstubs" / "loadavg").write_text("0.97 0.9 0.8 1/1 1\n")
    _, log, _ = session("t", "1", SIM_BENCH_LOAD_WAIT="0")
    assert records(log, "load")[0].endswith(" glim 1  0.97 0.9 0.8 1.05 0.9 0.8")


@pytest.mark.parametrize("later", ["0.10 0.2 0.3 1/1 1", ""])
def test_a_not_run_record_holds_the_reading_that_gave_up(session, tmp_path, later):
    (tmp_path / "sstubs" / "loadavg").write_text(HIGH)
    # the file changes right after the comparison with the limit
    script(tmp_path / "sbin" / "awk", '#!/bin/bash\n/usr/bin/awk "$@"; rc=$?\n'
           '[[ "$*" != *" m="* ]] || echo "%s" > "$BENCH_LOADAVG"\nexit $rc\n' % later)
    done, log, _ = session("t", "1", SIM_BENCH_LOAD_WAIT="0")
    assert records(log, "load")[0].endswith(" glim 1  3.50 2.00 1.00  --status not run: load")
    assert "1 minute load 3.50 is not below" in done.stderr


def test_a_reading_that_fails_during_the_wait_stops_the_session(session, tmp_path):
    (tmp_path / "sstubs" / "loadavg").write_text(HIGH)
    script(tmp_path / "sbin" / "sleep", '#!/bin/bash\n: > "$BENCH_LOADAVG"\n')
    done, log, _ = session("t", "1", SIM_BENCH_LOAD_WAIT="60")
    assert done.returncode == 8 and not any("bench_run.sh" in line for line in log) and not records(log, "load")


@pytest.mark.parametrize("maps", [(), ("walls",)])
def test_a_run_that_was_not_started_runs_once_more_at_the_end_in_order(session, tmp_path, maps):
    (tmp_path / "sstubs" / "loadavg").write_text(HIGH)
    # the first two runs give up after 2 polls each, the load falls in the third wait
    done, log, _ = session("t", "1", *maps, SIM_BENCH_LOAD_WAIT="2", STUB_LOAD_FALL="5")
    assert done.returncode == 0, done.stderr
    ran = [line.split("bench_run.sh /ws/out/t ")[1] for line in log if "bench_run.sh" in line]
    expected = [f"{m} 1{v}" for v in ((" same", " walls") if maps else ("",)) for m in ("glim", "lidarloc", "lidarloc_noimu")]
    assert ran == expected[2:] + expected[:2]
    assert [("--status" in line) for line in records(log, "load")] == [True] * 2 + [False] * len(expected)
    assert "once more" in done.stderr and "NOT RUN" not in done.stderr


def test_a_foreign_container_at_the_second_attempt_stops_the_session(session, tmp_path):
    (tmp_path / "sstubs" / "loadavg").write_text(HIGH)
    stub = tmp_path / "sbin" / "docker"
    stub.write_text(stub.read_text().replace('tr , ', 'n=$(grep -c -- "--status" "$STUB_DIR/docker.log"); [[ "$n" -lt 3 ]] || echo late; tr , '))
    done, log, _ = session("t", "1", SIM_BENCH_LOAD_WAIT="0")
    assert done.returncode == 6 and not any("compare_methods.py" in line for line in log)


def test_a_not_started_run_whose_record_fails_is_not_silent(session, tmp_path):
    (tmp_path / "sstubs" / "loadavg").write_text(HIGH)
    stub = tmp_path / "sbin" / "docker"
    stub.write_text(stub.read_text().replace('case "$*" in\n', 'case "$*" in\n  *--status*) exit 1 ;;\n', 1))
    done, _, _ = session("t", "1", SIM_BENCH_LOAD_WAIT="2", STUB_LOAD_FALL="3")  # only run 1 is put off, then it runs
    assert done.returncode == 1 and "the load record of glim run 1" in done.stderr


def test_the_load_may_fall_while_it_waits(session, tmp_path):
    (tmp_path / "sstubs" / "loadavg").write_text(HIGH)
    done, log, stubs = session("t", "1", SIM_BENCH_LOAD_WAIT="60", STUB_LOAD_FALL="2")
    assert done.returncode == 0, done.stderr
    assert len((stubs / "sleep.log").read_text().split()) == 2  # only before the first run
    assert len([line for line in log if "bench_run.sh" in line]) == 3


@pytest.mark.parametrize("limit, load, started", [("1.0", "0.99", True), ("1.0", "1.00", False), ("2.5", "2.40", True)])
def test_the_limit_is_strict_and_set_per_session(session, tmp_path, limit, load, started):
    (tmp_path / "sstubs" / "loadavg").write_text(f"{load} 0.1 0.1 1/1 1\n")
    done, log, _ = session("t", "1", SIM_BENCH_LOAD_LIMIT=limit, SIM_BENCH_LOAD_WAIT="0")
    assert any("bench_run.sh" in line for line in log) == started


@pytest.mark.parametrize("extra", [{"SIM_BENCH_LOAD_WAIT": "301"}, {"SIM_BENCH_LOAD_WAIT": "x"}, {"SIM_BENCH_LOAD_LIMIT": "0"},
                                   {"SIM_BENCH_LOAD_LIMIT": "1,0"}, {"SIM_BENCH_EXPECTED_CONTAINERS": "a b"}])
def test_bad_session_settings_exit_2_before_anything_runs(session, extra):
    done, log, _ = session("t", "1", **extra)
    assert done.returncode == 2 and log == []


def test_a_foreign_container_stops_the_session_and_is_only_listed(session):
    done, log, _ = session("t", "1", "walls", STUB_PS="other_job,mine")
    assert done.returncode == 6 and "STOPPED" in done.stderr
    assert not any("bench_run.sh" in line or "compare_methods.py" in line for line in log)
    (foreign,) = records(log, "foreign")
    assert foreign.endswith(" _ foreign /ws/out/t other_job mine")
    # it only lists: every call is a ps, an image or compose call, never stop, rm, kill
    assert not any(line.split()[0] in ("stop", "rm", "kill", "restart", "pause") for line in log)


def test_the_expected_set_must_be_equal_not_only_a_subset(session):
    done, log, _ = session("t", "1", SIM_BENCH_EXPECTED_CONTAINERS="a,b", STUB_PS="a,b")
    assert done.returncode == 0, done.stderr
    done, log, _ = session("t", "1", SIM_BENCH_EXPECTED_CONTAINERS="a,b", STUB_PS="a")
    assert done.returncode == 6 and records(log, "foreign")[0].endswith(" _ foreign /ws/out/t b")
    assert "unexpected containers before glim run 1: missing b" in done.stderr


def test_a_foreign_container_in_a_later_run_stops_there(session, tmp_path):
    done, log, _ = session("t", "1", "walls", STUB_PS="")
    assert done.returncode == 0
    stub = tmp_path / "sbin" / "docker"
    stub.write_text(stub.read_text().replace('tr , ', 'n=$(grep -c bench_run.sh "$STUB_DIR/docker.log"); [[ "$n" -lt 2 ]] || echo late; tr , '))
    done, log, _ = session("t", "1", "walls")
    assert done.returncode == 6
    assert len([line for line in log if "bench_run.sh" in line]) == 2  # the check is before EVERY run


def test_a_name_that_contains_an_expected_name_is_not_accepted(session):
    done, log, _ = session("t", "1", SIM_BENCH_EXPECTED_CONTAINERS="a", STUB_PS="ab")
    assert done.returncode == 6
    assert records(log, "foreign")[0].endswith(" _ foreign /ws/out/t ab a")
    assert "extra ab, missing a" in done.stderr


def test_a_container_that_appears_during_the_load_wait_stops_the_session(session, tmp_path):
    (tmp_path / "sstubs" / "loadavg").write_text(HIGH)
    done, log, _ = session("t", "1", SIM_BENCH_LOAD_WAIT="60", STUB_LOAD_FALL="2", STUB_PS="", STUB_PS_AFTER="newjob")
    assert done.returncode == 6
    assert "unexpected containers after the wait glim run 1: extra newjob" in done.stderr
    assert not any("bench_run.sh" in line for line in log)
    assert records(log, "foreign")[0].endswith(" _ foreign /ws/out/t newjob")


@pytest.mark.parametrize("text", ["", "\n", "abc 0.2 0.3 1/1 1\n", "0.1 0.2\n", "-1 0.2 0.3 1/1 1\n", "1e-3 0 0 1/1 1\n",
                                  "0,5 0 0 1/1 1\n", ".5 0 0 1/1 1\n"])
def test_a_load_that_cannot_be_read_stops_the_session(session, tmp_path, text):
    (tmp_path / "sstubs" / "loadavg").write_text(text)
    done, log, _ = session("t", "1", SIM_BENCH_LOAD_WAIT="0")
    assert done.returncode == 8 and "cannot be read" in done.stderr
    assert not any("bench_run.sh" in line or "compare_methods.py" in line for line in log)


@pytest.mark.parametrize("maps", [(), ("walls",)])
def test_a_missing_load_file_stops_the_session(session, tmp_path, maps):
    done, log, _ = session("t", "1", *maps, BENCH_LOADAVG=str(tmp_path / "nowhere"))
    assert done.returncode == 8 and "STOPPED by exit 8" in done.stderr
    assert not any("bench_run.sh" in line or "compare_methods.py" in line for line in log)


def test_a_session_that_cannot_list_containers_does_not_go_on(session):
    done, log, _ = session("t", "1", STUB_PS_FAIL="1")
    assert done.returncode == 125 and not any("bench_run.sh" in line for line in log)


def test_the_limits_and_the_expected_set_are_in_host_json(session):
    done, _, stubs = session("t", "1", SIM_BENCH_LOAD_LIMIT="0.5", SIM_BENCH_LOAD_WAIT="120",
                             SIM_BENCH_EXPECTED_CONTAINERS="a,b", STUB_PS="a,b")
    host = json.loads((stubs / "host.json").read_text())
    assert (host["load_limit"], host["load_wait_s"], host["expected_containers"]) == (0.5, 120, ["a", "b"])


def test_load_records_a_run_that_did_not_start_and_a_plain_run(rec):
    (rec / "bench").mkdir()
    (rec / "bench" / "host.json").write_text("{}")
    assert main("load", rec, "glim", 2, "", "3.5 2.0 1.0", "", "--status", "not run: load") == 0
    assert main("load", rec, "glim", 2, "", "0.1 0.2 0.3", "0.4 0.2 0.3") == 0
    first, second = json.loads((rec / "bench" / "host.json").read_text())["loads"]
    assert first == {"method": "glim", "run": 2, "variant": None, "before": ["3.5", "2.0", "1.0"], "after": [],
                     "status": "not run: load"}
    assert "status" not in second and second["variant"] is None


def test_foreign_writes_the_names_to_host_json(rec):
    (rec / "bench").mkdir()
    (rec / "bench" / "host.json").write_text(json.dumps({"cpu": "x"}))
    assert main("foreign", rec, "job1", "job2") == 0
    assert json.loads((rec / "bench" / "host.json").read_text()) == {"cpu": "x", "foreign_containers": ["job1", "job2"]}


# ---- the received count of the node (bench_recorder.py --node-input)
def recorder_module(monkeypatch):
    import types

    for name in ("rclpy", "rclpy.qos", "rclpy.signals", "geometry_msgs", "geometry_msgs.msg", "sensor_msgs",
                 "sensor_msgs.msg", "diagnostic_msgs", "diagnostic_msgs.msg"):
        monkeypatch.setitem(sys.modules, name, types.SimpleNamespace(**{k: object for k in (
            "HistoryPolicy", "QoSProfile", "ReliabilityPolicy", "SignalHandlerOptions", "PoseWithCovarianceStamped",
            "PointCloud2", "DiagnosticArray")}))
    sys.modules.pop("bench_recorder", None)
    import bench_recorder

    return bench_recorder


ENTRY = "glim_localization: input"


def test_the_received_count_is_read_from_the_input_entry_only(monkeypatch):
    rec = recorder_module(monkeypatch)
    assert rec.input_from_status(ENTRY, {"received": "598", "missing_by_stamp": "2"}) == {
        "received": 598, "missing_by_stamp": 2}
    assert rec.input_from_status(ENTRY, {"received": "0", "missing_by_stamp": "unknown"}) == {
        "received": 0, "missing_by_stamp": None}
    for name, values in [("glim_localization: relocalize", {"received": "5"}), (ENTRY, {}), (ENTRY, {"received": "n/a"}),
                         (ENTRY, {"received": "-1"}), (ENTRY, {"received": ""})]:
        assert rec.input_from_status(name, values) is None  # unknown, never 0


def test_the_count_is_the_last_entry_with_its_receive_time(monkeypatch):
    rec = recorder_module(monkeypatch)
    count = rec.InputCount()
    assert count.result() is None  # no entry: unknown, never {"received": 0}
    count.add("other entry", {"received": "9"}, 5)
    count.add(ENTRY, {"received": "bad"}, 6)
    assert count.result() is None
    count.add(ENTRY, {"received": "10", "missing_by_stamp": "0"}, 100)
    count.add(ENTRY, {"received": "20", "missing_by_stamp": "1"}, 200)
    count.add("other entry", {"received": "99"}, 300)
    assert count.result() == {"received": 20, "missing_by_stamp": 1, "recv_ns": 200, "entries": 2}


def test_the_recorder_listens_to_diagnostics_with_the_count(monkeypatch):
    rec = recorder_module(monkeypatch)
    assert rec.DIAGNOSTICS_TOPIC == "/diagnostics"
    source = open(rec.__file__).read()
    assert "create_subscription(DiagnosticArray, DIAGNOSTICS_TOPIC," in source
    assert 'resources["input"] = node_input.result()' in source


def test_only_the_glim_runs_ask_for_the_count(rec, harness):
    for method, expected in (("glim", True), ("lidarloc", False), ("lidarloc_noimu", False)):
        done, _ = harness(method)
        assert done.returncode == 0, done.stderr
        assert ("--node-input" in (rec.parent / "stubs" / "recorder.args").read_text().split()) == expected


def test_a_result_without_a_count_is_still_kept_and_stays_unknown(rec, harness):
    done, base = harness("lidarloc", FAKE_NODE_EXIT="")
    assert done.returncode == 0, done.stderr
    assert "input" not in json.loads((base / "resources.json").read_text())


def test_finish_keeps_the_count_when_it_marks_the_node_as_gone(rec):
    run_dir = rec / "bench" / "glim" / "run1"
    run_dir.mkdir(parents=True)
    (run_dir / "clouds.csv").write_text("stamp_ns,recv_ns\n1,1\n")
    (run_dir / "resources.json").write_text(json.dumps({"pid": 1, "input": {"received": 1}}))
    assert bench_maps.main(["finish", str(run_dir), "1", "1"]) == 0
    assert json.loads((run_dir / "resources.json").read_text()) == {"pid": 1, "input": {"received": 1},
                                                                    "node_exited": True}


# ---- the opt-in method glim_gpu (SIM_BENCH_GPU=1) ----
def gpu_run(rec, harness, variant=None, **extra):
    base = rec / "bench" / ("maps/" + variant if variant else "") / "glim_gpu" / "run1"
    env = dict(GLIM_LOC_BUILD_WITH_CUDA="ON", STUB_BACKEND="[INFO] odometry backend: gpu", BENCH_GPU_INTERVAL="0.02",
               STUB_SAMPLES=str(base / "gpu_samples.jsonl"))
    return harness("glim_gpu", variant, **dict(env, **extra))


@pytest.mark.parametrize("variant", [None, "walls"])
def test_a_gpu_run_is_kept_with_its_record(rec, harness, variant):
    done, base = gpu_run(rec, harness, variant)
    assert done.returncode == 0, done.stderr
    assert json.loads((base / "resources.json").read_text())["gpu"] == {
        "backend": "gpu", "source": "nvidia-smi", "before_mib": 500, "peak_mib": 900, "after_mib": 500, "peak_delta_mib": 400,
        "utilization_before": 3}
    assert f"config_path:={base}/config/gpu map_path:=" in (base / "launch.txt").read_text()
    assert (rec.parent / "stubs" / "ros_config.args").read_text() == "--gpu\n"
    assert (base / "map_ref.json").exists() == bool(variant)


@pytest.mark.parametrize("extra", [{"GLIM_LOC_BUILD_WITH_CUDA": "OFF"}, {"STUB_BACKEND": "odometry backend: cpu"},
                                   {"FAKE_CLOUDS": "4"}, {"STUB_NODE_NAME": "/usr/bin/python3"}])
def test_a_run_that_is_not_a_gpu_run_does_not_exist(rec, harness, extra):
    done, base = gpu_run(rec, harness, **extra)
    assert done.returncode == 1
    assert not (base / "resources.json").exists()


def test_the_after_sample_is_taken_without_the_node(rec, harness):
    done, base = gpu_run(rec, harness)
    assert done.returncode == 0, done.stderr
    assert not harness.node_left
    rows = [json.loads(line) for line in (base / "gpu_samples.jsonl").read_text().splitlines()]
    assert (rows[-1]["kind"], rows[-1]["memory_mib"]) == ("after", 500)


def test_a_node_that_ignores_term_is_killed_and_fails_the_run(rec, harness):
    done, base = gpu_run(rec, harness, STUB_IGNORE_TERM="1")
    assert done.returncode == 1 and "did not stop" in done.stderr
    assert not (base / "resources.json").exists() and not harness.node_left


def test_a_failed_gpu_run_stops_the_sampler(rec, harness):
    _, base = gpu_run(rec, harness, FAKE_CLOUDS="4")
    assert json.loads((base / "gpu_samples.jsonl").read_text().splitlines()[-1])["kind"] == "after"


def test_a_glim_run_stops_the_node_itself(rec, harness):
    done, _ = harness("glim")
    assert done.returncode == 0 and not harness.node_left


def test_another_method_still_stops_the_launch_only(rec, harness):
    done, _ = harness("lidarloc")
    assert done.returncode == 0 and harness.node_left


def test_a_glim_node_that_ignores_term_is_killed_and_fails_the_run(rec, harness):
    done, base = harness("glim", STUB_IGNORE_TERM="1")
    assert done.returncode == 1 and "did not stop" in done.stderr
    assert not (base / "resources.json").exists() and not harness.node_left


def test_a_traced_run_has_its_stage_trace(rec, harness):
    done, base = harness("glim", SIM_BENCH_STAGE_TRACE="1")
    assert done.returncode == 0, done.stderr
    assert (base / "stages.csv").read_text() == "stamp\n" and (base / "resources.json").exists()


def test_a_traced_run_without_its_stage_trace_does_not_exist(rec, harness):
    done, base = harness("glim", SIM_BENCH_STAGE_TRACE="1", STUB_NO_TRACE="1")
    assert done.returncode == 1 and "did not write the stage trace" in done.stderr
    assert not (base / "resources.json").exists()


def test_a_cpu_run_has_no_gpu_file_and_the_same_config(rec, harness):
    done, base = harness("glim")
    assert done.returncode == 0, done.stderr
    assert sorted(p.name for p in base.iterdir()) == [".recorder_ready", "clouds.csv", "config", "launch.txt", "node.log",
                                                      "play.log", "poses.csv", "recorder.log", "resources.json"]
    assert json.loads((base / "resources.json").read_text()) == {"pid": 1}
    assert f"config_path:={base}/config map_path:=" in (base / "launch.txt").read_text()
    assert (rec.parent / "stubs" / "ros_config.args").read_text() == "\n"


DPKG = ("-W -f ${Package} ${Version}\\n ros-jazzy-rclcpp ros-jazzy-fastrtps ros-jazzy-rmw-fastrtps-cpp ros-jazzy-rosbag2")
LOCAL = "-e ROS_DOMAIN_ID=42 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST "
OFF = [  # the docker calls of a plain session before glim_gpu existed, without the part up to `run --rm -T`
    "build sim baseline",
    'sim bash -c rm -rf "$1/bench" && mkdir -p "$1/bench" && python3 sim/scripts/restamp_bag.py "$1/bag" "$1/bench/bag" _ /ws/out/t',
    'loc bash -c { scripts/build_core.sh && scripts/build_colcon.sh; } > "$1/bench/build.log" 2>&1 _ /ws/out/t',
    "image inspect --format {{.Id}} base", "image inspect --format {{.Id}} dev",
    f"run --rm --entrypoint dpkg-query base {DPKG}", f"run --rm --entrypoint dpkg-query dev {DPKG}",
    'sim bash -c cat > "$1/bench/host.json" _ /ws/out/t',
    LOCAL + "loc sim/scripts/bench_run.sh /ws/out/t glim 1",
    "baseline sim/scripts/bench_run.sh /ws/out/t lidarloc 1",
    "baseline sim/scripts/bench_run.sh /ws/out/t lidarloc_noimu 1",
    'loc bash -c env -u PYTHONPATH "${GLIM_LOC_PYTHON}" scripts/compare_methods.py --bench "$1/bench" \\',
    '  --gt "$1/traj_gt.txt" --settle 2 --svg "$1/bench/benchmark.svg" "${@:2}" _ /ws/out/t']


def is_record(line):
    return 'sim/scripts/bench_maps.py "$@"' in line


def short(log):
    """The calls without the compose prefix and the load averages (real values of the host, they differ between two
    sessions); the five around host.json run in a pipeline, so they are sorted."""
    log = [re.sub(r"^compose -f \S+/docker/sim/compose.yaml (run --rm -T )?", "", line) for line in log]
    # the session checks (docker ps) and the records of loads and foreign containers have their own tests
    log = [line for line in log if not line.startswith("ps --format") and 'sim/scripts/bench_maps.py "$@"' not in line]
    piped = [line for line in log if line.startswith(("image inspect --", "run --rm --")) or "host.json" in line]
    first = min(log.index(line) for line in piped)
    rest = [line for line in log if line not in piped]
    return rest[:first] + sorted(piped, key=lambda line: ("host.json" in line, line)) + rest[first:]


@pytest.mark.parametrize("extra", [{}, {"SIM_BENCH_GPU": "0"}, {"SIM_BENCH_GPU_ALLOW": "a b,"}])
def test_without_the_variable_the_session_is_the_one_before(session, extra):
    done, log, stubs = session("t", "1", STUB_BUSY="1", STUB_NO_IMAGE="cuda", **extra)
    assert done.returncode == 0, done.stderr
    assert short(log) == OFF
    assert not (stubs / "idle.log").exists()  # no nvidia-smi either
    host = json.loads((stubs / "host.json").read_text())
    assert list(host) == ["cpu", "nproc", "images", "packages", "commit", "dirty", "runs", "methods",
                         "load_limit", "load_wait_s", "expected_containers"]
    assert host["methods"] == ["glim", "lidarloc", "lidarloc_noimu"] and list(host["images"]) == ["dev", "base"]


@pytest.mark.parametrize("args", [("t", "2"), ("t", "1", "walls")])
def test_with_the_variable_only_the_cuda_calls_are_added(session, args):
    _, off, _ = session(*args)
    done, log, stubs = session(*args, SIM_BENCH_GPU="1")
    assert done.returncode == 0, done.stderr
    on = [line for line in short(log) if "glim_gpu" not in line and "cuda" not in line]
    assert on == short(off)
    assert log[0] == "image inspect cuda"
    cuda = [line for line in short(log) if "loc-cuda" in line]
    assert cuda[0].startswith("-e GLIM_LOC_REQUIRE_GPU=1 loc-cuda bash -c { scripts/check_cuda_image_inputs.sh && scripts/build_core.sh")
    assert cuda[1] == "loc-cuda python3 sim/scripts/bench_gpu.py host /ws/out/t cuda sha256:abc  "
    tails = ["1 same", "1 walls"] if len(args) == 3 else ["1", "2"]
    assert cuda[2:] == [LOCAL + f"loc-cuda sim/scripts/bench_run.sh /ws/out/t glim_gpu {tail}" for tail in tails]
    order = [line.split("/ws/out/t ")[1].split()[0] for line in log if "bench_run.sh" in line]
    assert order == ["glim", "lidarloc", "lidarloc_noimu", "glim_gpu"] * 2
    assert json.loads((stubs / "host.json").read_text())["methods"] == order[:4]


@pytest.mark.parametrize("extra, code, message", [
    ({"SIM_BENCH_GPU": "yes"}, 2, "SIM_BENCH_GPU"), ({"SIM_BENCH_GPU": "1", "STUB_BUSY": "1"}, 1, "the GPU is in use by someone\n"),
    ({"SIM_BENCH_GPU": "1", "STUB_SMI_FAIL": "1"}, 1, "nvidia-smi does not work"),
    ({"SIM_BENCH_GPU": "1", "STUB_NO_IMAGE": "cuda"}, 1, "build loc-cuda")])
def test_a_gpu_session_that_cannot_run_stops_before_step_1(session, extra, code, message):
    done, log, _ = session("t", "1", **extra)
    assert done.returncode == code and message in done.stderr
    assert not any("compose" in line for line in log)


DAEMON = "/usr/libexec/gnome-remote-desktop-daemon"
ALLOW = {"SIM_BENCH_GPU": "1", "SIM_BENCH_GPU_ALLOW": "other,gnome-remote-desktop-daemon"}


@pytest.mark.parametrize("apps, seen", [("", ""), (f"{DAEMON}, 158\\n", "gnome-remote-desktop-daemon=158"),
                                        (f"{DAEMON}, [N/A]\\nother, 2\\n", "gnome-remote-desktop-daemon=[N/A],other=2")])
def test_an_allowed_process_passes_and_is_recorded_without_pid_or_path(session, apps, seen):
    done, log, _ = session("t", "1", STUB_APPS=apps, **ALLOW)
    assert done.returncode == 0, done.stderr
    assert [line for line in log if "bench_gpu.py host" in line][0].endswith(
        f" host /ws/out/t cuda sha256:abc other,gnome-remote-desktop-daemon {seen}")
    assert [line for line in log if "bench_run.sh" in line][-1].endswith("glim_gpu 1")


@pytest.mark.parametrize("line, shown", [
    ("/usr/bin/python3, 10", "python3"), (f"{DAEMON}2, 10", "gnome-remote-desktop-daemon2"),
    ("/usr/bin/gnome-remote, 10", "gnome-remote"), ("/usr/libexec/gnome-remote-desktop-daemon/x, 10", "x"),
    ("[N/A], 10", "[N/A]"), ("[Not Found], [N/A]", "[Not Found]"), (", 10", "a process without a name"),
    (f"/opt/x --run {DAEMON}, 10", "gnome-remote-desktop-daemon"), (f"/opt/x,{DAEMON}, 10", "gnome-remote-desktop-daemon"),
    (f"{DAEMON},x, 10", "gnome-remote-desktop-daemon,x"), (DAEMON, "gnome-remote-desktop-daemon"),
    (f"/opt/a dir{DAEMON}, 10", "gnome-remote-desktop-daemon"), (f"\\n{DAEMON}, 158", "a process without a name")])
def test_any_other_process_stops_before_step_1(session, line, shown):
    done, log, _ = session("t", "1", STUB_APPS=f"{DAEMON}, 158\\n{line}\\n", **ALLOW)
    assert done.returncode == 1 and f"FAIL: the GPU is in use by {shown}\n" in done.stderr
    assert log == []


@pytest.mark.parametrize("bad", ["a,", ",a", "a b", "/usr/bin/a", "a,,b", "[N/A]", "*"])
def test_a_bad_allow_list_exits_2_only_with_the_gpu(session, bad):
    done, log, _ = session("t", "1", SIM_BENCH_GPU="1", SIM_BENCH_GPU_ALLOW=bad)
    assert done.returncode == 2 and log == [] and "SIM_BENCH_GPU_ALLOW" in done.stderr


def test_an_unlisted_process_stops_with_an_empty_list(session):
    done, log, _ = session("t", "1", SIM_BENCH_GPU="1", STUB_APPS=f"/usr/bin/, 1\\n{DAEMON}, 158\\n")
    assert done.returncode == 1 and log == []


def test_a_failing_cuda_build_stops_the_session(session):
    done, log, _ = session("t", "1", SIM_BENCH_GPU="1", STUB_CUDA_BUILD_FAIL="1")
    assert done.returncode == 1 and "FAIL: CUDA build" in done.stderr
    assert "build_cuda.log" in log[-1] and not any("bench_run.sh" in line for line in log)


def test_a_gpu_that_is_busy_before_a_run_fails_that_run(session):
    done, log, _ = session("t", "1", "walls", SIM_BENCH_GPU="1", STUB_BUSY="3")  # start, same, walls
    assert done.returncode == 1 and "FAILED: glim_gpu on walls, run 1 (nothing was run" in done.stderr
    assert [line.split()[-1] for line in log if "bench_run.sh" in line and "glim_gpu" in line] == ["same"]


def test_the_cuda_service_has_its_profile_and_its_own_build_volume():
    text = open(os.path.join(REPO, "docker", "sim", "compose.yaml")).read()
    blocks = {name: body for name, body in re.findall(r"^  ([\w-]+):\n((?:(?:    .*)?\n)*)", text, re.M)}
    assert "profiles: [cuda]" in blocks["loc-cuda"] and "- build_cuda:/ws/build\n" in blocks["loc-cuda"]
    assert "- build:/ws/build\n" in blocks["loc"] and "- build:/ws/build\n" not in blocks["loc-cuda"]


def test_ros_config_gpu_edits_the_gpu_odometry_only(tmp_path):
    import shutil

    shipped = os.path.join(REPO, "glim_localization", "config")
    shutil.copytree(shipped, tmp_path / "config", ignore=lambda d, names: [n for n in names if not n.endswith(".json")])
    (tmp_path / "traj_gt.txt").write_text("0 1 2 3 0 0 0 1\n")
    tool = [sys.executable, os.path.join(REPO, "sim", "scripts", "ros_config.py"), str(tmp_path)]
    files = {}
    for name, args in (("cpu", []), ("gpu", ["--gpu"])):
        subprocess.run(tool + [str(tmp_path / name)] + args, check=True)
        root = tmp_path / name
        files[name] = {str(p.relative_to(root)): p.read_bytes() for p in root.rglob("*.json")}
    cpu, gpu = files["cpu"], files["gpu"]
    assert gpu.pop("gpu/config.json") == open(os.path.join(shipped, "gpu", "config.json"), "rb").read()
    assert [n for n in cpu if cpu[n] != gpu[n]] and set(cpu) == set(gpu)
    edited = "config_odometry_localization_%s.json"
    assert {n for n in cpu if cpu[n] != gpu[n]} == {edited % "cpu", edited % "gpu"}
    for name, other in (("cpu", "gpu"), ("gpu", "cpu")):
        assert b'"init_T_world_imu": [1, 2, 3, 0, 0, 0, 1],' in files[name][edited % name]
        assert files[name][edited % other] == open(os.path.join(shipped, edited % other), "rb").read()
    os.remove(tmp_path / "config" / (edited % "gpu"))
    done = subprocess.run(tool + [str(tmp_path / "old"), "--gpu"], capture_output=True, text=True, check=False)
    assert done.returncode == 1 and "old recording" in done.stderr


# ---- --gt: the reference of a run, the shipped threads ----
SQ = 0.5 ** 0.5


def write_tum(path, moved=False, rows=5, twist=0.0, stamp=0.0):
    """A path in the world, or the same one after T_map_world (90 deg about z, then 3 -2 1)."""
    with open(path, "w") as handle:
        for i in range(rows):
            x, y, z = 10.0 + i, 5.0 + 0.1 * i * i, 1.0
            p, q = ((3.0 - y, -2.0 + x, 1.0 + z + twist * i), (0, 0, SQ, SQ)) if moved else ((x, y, z), (0, 0, 0, 1))
            handle.write(f"{i + stamp:.9f} " + " ".join(f"{v:.9f}" for v in p + tuple(q)) + "\n")


@pytest.mark.parametrize("method,file", [("glim", "ros_config"), ("glim_gpu", "ros_config"), ("lidarloc", "bench_params"),
                                         ("lidarloc_noimu", "bench_params")])
def test_bench_run_passes_the_reference_on_and_records_it(rec, harness, method, file):
    gt = rec / "bench" / "maps" / "walls" / "traj_gt.txt"
    write_tum(gt, moved=True)
    os.remove(rec / "traj_gt.txt")  # not needed, not read
    done, base = gpu_run(rec, harness, "walls", gt=gt) if method == "glim_gpu" else harness(method, "walls", gt=gt)
    assert done.returncode == 0, done.stderr
    stubs = rec.parent / "stubs"
    assert (stubs / f"{file}.args").read_text().split()[-2:] == ["--gt", str(gt)]
    assert json.loads((base / "map_ref.json").read_text())["gt_sha256"] == sha(gt.read_bytes())
    tiles = "--node-tiles" in (stubs / "recorder.args").read_text().split()
    resources = json.loads((base / "resources.json").read_text())
    assert (tiles, resources.get("tile_warning")) == ((True, False) if file == "ros_config" else (False, None))


def test_bench_run_records_the_tile_warning_and_needs_the_reference(rec, harness):
    warning = "[warn] 72 map tiles are within map_search_radius"
    done, base = harness("glim", "walls", gt=rec / "traj_gt.txt", STUB_BACKEND=warning)
    assert json.loads((base / "resources.json").read_text())["tile_warning"] is True
    done, base = harness("glim", "walls", STUB_BACKEND=warning)  # without --gt: as before
    assert json.loads((base / "resources.json").read_text()) == {"pid": 1}
    assert "--node-tiles" not in (rec.parent / "stubs" / "recorder.args").read_text()
    done, _ = harness("glim", "walls", gt=rec / "no_such.txt")
    assert done.returncode != 0 and "no_such.txt is missing" in done.stderr


def test_the_tiles_are_sampled_from_the_localization_entry(monkeypatch):
    rec = recorder_module(monkeypatch)
    assert rec.tiles_from_status({"num_tiles": "9"}) == 9
    assert [rec.tiles_from_status(v) for v in ({}, {"num_tiles": "0"}, {"num_tiles": "n/a"})] == [None] * 3
    assert rec.tiles_result([]) is None
    assert rec.tiles_result([5, 2, 9]) == {"samples": 3, "min": 2, "median": 5, "max": 9}


def test_ros_config_gt_is_the_initial_pose_and_is_recorded(tmp_path):
    import shutil

    shutil.copytree(os.path.join(REPO, "glim_localization", "config"), tmp_path / "config",
                    ignore=lambda d, names: [n for n in names if not n.endswith(".json")])
    write_tum(tmp_path / "traj_gt.txt")
    write_tum(tmp_path / "moved.txt", moved=True)
    tool = [sys.executable, os.path.join(REPO, "sim", "scripts", "ros_config.py"), str(tmp_path)]
    for name, args in (("plain", []), ("own", ["--gt", str(tmp_path / "traj_gt.txt")]), ("moved", ["--gt", str(tmp_path / "moved.txt")])):
        subprocess.run(tool + [str(tmp_path / name)] + args, check=True)
    odometry = "config_odometry_localization_cpu.json"
    assert "-2.000000000" not in (tmp_path / "plain" / odometry).read_text()
    assert '"init_T_world_imu": [-2.000000000, 8.000000000, 2.000000000, 0.000000000, 0.000000000, 0.707106781, 0.707106781],' \
        in (tmp_path / "moved" / odometry).read_text()
    assert json.loads((tmp_path / "moved" / "gt_ref.json").read_text())["sha256"] == sha((tmp_path / "moved.txt").read_bytes())
    assert not (tmp_path / "plain" / "gt_ref.json").exists()
    for path in (p for p in (tmp_path / "plain").rglob("*") if p.is_file()):  # the same files but for the record
        assert path.read_bytes() == (tmp_path / "own" / path.relative_to(tmp_path / "plain")).read_bytes()


def test_bench_params_gt_is_the_initial_pose_and_is_recorded(tmp_path, monkeypatch):
    import types

    pytest.importorskip("numpy")
    monkeypatch.setitem(sys.modules, "yaml", types.SimpleNamespace(  # not in every environment
        safe_load=lambda handle: json.load(handle), safe_dump=lambda data, handle, sort_keys: json.dump(data, handle)))
    sys.modules.pop("bench_params", None)
    import bench_params

    monkeypatch.setattr(bench_params, "first_cloud_frame", lambda *a: "lidar")
    (tmp_path / "default.yaml").write_text(json.dumps({"/**": {"ros__parameters": {}}}))
    (tmp_path / "map_export.pcd").write_bytes(b"FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nPOINTS 1\nDATA binary\n" + bytes(12))
    write_tum(tmp_path / "traj_gt.txt")
    write_tum(tmp_path / "moved.txt", moved=True)
    found = {}
    for name, args in (("plain", []), ("moved", ["--gt", str(tmp_path / "moved.txt")])):
        monkeypatch.setattr(sys, "argv", ["x", str(tmp_path / "default.yaml"), str(tmp_path), "bag", str(tmp_path / name)] + args)
        bench_params.main()
        found[name] = json.loads((tmp_path / name / "overrides.json").read_text())
        params = json.loads((tmp_path / name / "localization.yaml").read_text())["/**"]["ros__parameters"]
        pose = [params[f"initial_pose_{k}"] for k in ("x", "y", "z", "qx", "qy", "qz", "qw")]
        assert pose == pytest.approx([-2, 8, 2, 0, 0, SQ, SQ] if args else [10, 5, 1, 0, 0, 0, 1])
    assert list(found["plain"]) == ["default_yaml", "source_map", "cloud_frame_id", "overrides"]
    assert found["moved"]["gt"]["sha256"] == sha((tmp_path / "moved.txt").read_bytes())


@pytest.mark.parametrize("extra", [[], ["--gpu"]])
def test_ros_config_takes_the_shipped_threads_and_nothing_else(tmp_path, extra):
    import shutil

    import scenarios

    tool = os.path.join(REPO, "sim", "scripts", "ros_config.py")
    for world in ("room", "yard"):  # the config as localize.sh writes it: the rig extrinsic, one thread in the yard
        out = tmp_path / world
        shutil.copytree(os.path.join(REPO, "glim_localization", "config"), out / "config",
                        ignore=lambda d, names: [n for n in names if not n.endswith(".json")])
        sensors = out / "config" / "config_sensors.json"
        text = re.sub(r'"T_lidar_imu"\s*:\s*\[[^\]]*\]', '"T_lidar_imu": [-0.1, 0.0, -0.2, 0.0, 0.0, 0.0, 1.0]', sensors.read_text())
        sensors.write_text(text)
        if world == "yard":
            shutil.move(out / "config", out / "shipped")
            rewritten = scenarios.one_thread_config(str(out / "shipped"), str(out / "config"))
            assert {(r["file"], r["key"]) for r in rewritten if r["old"] != 1} >= {
                (f"config_odometry_localization_{unit}.json", key) for unit in ("cpu", "gpu")
                for key in ("num_threads", "init_yaw_search_num_threads")} | {("config_preprocess.json", "num_threads")}
        write_tum(out / "traj_gt.txt")
        before = {p.name: p.read_bytes() for p in (out / "config").iterdir()}
        subprocess.run([sys.executable, tool, str(out), str(out / "dest")] + extra, check=True)
        assert before == {p.name: p.read_bytes() for p in (out / "config").iterdir()}  # the recording's config stays
    files = [{str(p.relative_to(d)): p.read_bytes() for p in d.rglob("*") if p.is_file()}
             for d in (tmp_path / "room" / "dest", tmp_path / "yard" / "dest")]
    assert files[0] == files[1]
    shipped = open(os.path.join(REPO, "glim_localization", "config", "config_preprocess.json"), "rb").read()
    assert files[1]["config_preprocess.json"] == shipped and b"-0.1, 0.0, -0.2" in files[1]["config_sensors.json"]
    path = tmp_path / "yard" / "config" / "config_preprocess.json"
    path.write_text(path.read_text().replace('"num_threads"', '"old_num_threads"'))
    done = subprocess.run([sys.executable, tool, str(tmp_path / "yard"), str(tmp_path / "x")], capture_output=True, text=True, check=False)
    assert done.returncode == 1 and "old_num_threads" in done.stderr


# ---- prepared maps (sdf, dump, dump_pcd) and their references ----
FRAME = {"translation": [3.0, -2.0, 1.0], "quaternion_xyzw": [0, 0, SQ, SQ]}  # of write_tum(moved=True)


@pytest.fixture
def prep(rec):
    """rec with the three prepared maps and their source.json."""
    (rec / "bench").mkdir()
    write_tum(rec / "traj_gt.txt")
    for name in bench_maps.PREPARED:
        base = rec / "prepared_maps" / name
        (base / "map" / "000000").mkdir(parents=True)
        (base / "map" / "000000" / "data.txt").write_text(name)
        if name == "dump":
            (base / "map" / "graph.txt").write_text("num_submaps: 7\nnum_all_frames: 70\n")
        else:
            (base / "map" / "map_index.json").write_text(json.dumps({"num_submaps": 4}))
        (base / "map_export.pcd").write_bytes(f"VERSION 0.7\nPOINTS 12\nDATA binary\n{name}".encode())
        write_tum(base / "traj_gt.txt", moved=name != "sdf")
        if name != "sdf":
            (base / "map_frame.json").write_text(json.dumps({"T_map_world": FRAME}))
    for name, pcd in (("sdf", [rec / "map.pcd"]), ("dump", []), ("dump_pcd", [rec / "prepared_maps/dump/map_export.pcd"])):
        args = ["--source-pcd", pcd[0]] if pcd else []
        assert main("source", rec / "prepared_maps" / name, *args) == 0
    return rec


def resource(prep, name):
    """Write source.json again after a change, so that only the rule under test is broken."""
    path = prep / "prepared_maps" / name / "source.json"
    old = json.loads(path.read_text())
    path.unlink()
    pcd = {"sdf": prep / "map.pcd", "dump_pcd": prep / "prepared_maps/dump/map_export.pcd"}.get(name)
    assert main("source", path.parent, *(["--source-pcd", pcd] if pcd else [])) == 0
    assert json.loads(path.read_text()) != old or name == "dump"


def test_prepared_maps_are_copied_with_their_reference(prep, capsys):
    trees = {n: bench_maps.tree_sha256(str(prep / "prepared_maps" / n / "map")) for n in bench_maps.PREPARED}
    assert main("prepare", prep, "dump,dump_pcd", "--compiler", stub(prep)) == 0  # sdf is the control, not same
    assert capsys.readouterr().out.strip().splitlines()[-1] == "variants=sdf,dump,dump_pcd"
    assert not calls(prep)  # nothing is compiled
    assert main("check", prep, "dump,dump_pcd,added6") == 2 and "not mixed" in capsys.readouterr().err
    for name in trees:
        base = prep / "bench" / "maps" / name
        record = json.loads((base / "map.json").read_text())
        moved = name.startswith("dump")
        assert record["frame"] == ("map" if moved else "world")
        given = prep / "prepared_maps" / name / "traj_gt.txt" if moved else prep / "traj_gt.txt"
        assert (base / "traj_gt.txt").read_bytes() == given.read_bytes()
        assert record["gt_sha256"] == sha(given.read_bytes())
        assert (base / "map_frame.json").exists() == moved
        assert record["submaps"] == {"sdf": 4, "dump": 7, "dump_pcd": 4}[name]
        assert record["points"] == 12
        assert record.get("ndt_as") == ("dump_pcd" if name == "dump" else None)
        assert record["map_tree_sha256"] == trees[name] == bench_maps.tree_sha256(str(base / "map"))
        assert record["source"]["variant"] == name and record["removed"] == record["added"] == []


def test_check_names_the_map_without_an_ndt_run(prep, capsys):
    os.remove(prep / "scenarios" / "mapchange_maps" / "variants.json")  # not needed
    assert main("check", prep, "sdf,dump,dump_pcd") == 0
    assert capsys.readouterr().out == "variants=sdf,dump,dump_pcd\nno_ndt=dump\n"
    assert main("paths", prep, "lidarloc_noimu", 1, "dump") == 2 and main("paths", prep, "lidarloc", 1, "dump_pcd") == 0
    assert main("paths", prep, "glim_gpu", 1, "dump") == 0


def test_without_a_prepared_map_nothing_is_added(rec):
    assert main("prepare", rec, "added6", "--compiler", stub(rec)) == 0  # rec has no traj_gt.txt at all
    for name in ("same", "added6"):
        assert sorted(os.listdir(rec / "bench" / "maps" / name)) == ["map", "map.json", "map_compiler.log", "map_export.pcd"]


@pytest.mark.parametrize("file", ["map/000000/data.txt", "map_export.pcd", "traj_gt.txt", "map_frame.json"])
def test_a_prepared_file_that_changed_is_exit_2(prep, file, capsys):
    with open(prep / "prepared_maps" / "dump" / file, "a") as handle:
        handle.write("\n")
    assert main("prepare", prep, "sdf,dump,dump_pcd", "--compiler", stub(prep)) == 2
    assert "does not match its source.json" in capsys.readouterr().err
    assert not (prep / "bench" / "maps").exists()


def test_the_reference_must_be_that_of_the_recording_in_one_other_frame(prep, capsys):
    path = prep / "prepared_maps" / "dump_pcd" / "traj_gt.txt"
    for kwargs, text in (({}, "equal to"), ({"moved": True, "twist": 1e-4}, "after T_map_world"),
                         ({"moved": True, "stamp": 1.0}, "stamps"), ({"moved": True, "rows": 4}, "stamps")):
        write_tum(path, **kwargs)
        resource(prep, "dump_pcd")
        assert main("check", prep, "sdf,dump,dump_pcd") == 2
        assert text in capsys.readouterr().err
    text = (prep / "traj_gt.txt").read_text().replace(" 1.000000000 0.0", " 1.000000001 0.0")
    (prep / "prepared_maps" / "sdf" / "traj_gt.txt").write_text(text)
    resource(prep, "sdf")
    assert main("check", prep, "sdf") == 2


def test_a_turned_orientation_with_right_positions_is_refused(prep, capsys):
    path = prep / "prepared_maps" / "dump" / "traj_gt.txt"
    lines = path.read_text().splitlines()
    lines[2] = " ".join(lines[2].split()[:4] + ["0", "0.001", "0.7071063", "0.7071063"])
    path.write_text("\n".join(lines) + "\n")
    os.remove(prep / "prepared_maps" / "dump" / "source.json")
    assert main("source", path.parent) == 0
    assert main("check", prep, "sdf,dump,dump_pcd") == 2
    assert "rad" in capsys.readouterr().err


def change_dumps(prep, gt=None, frame=None):
    """The same change on dump and dump_pcd, with source.json written again."""
    for name in ("dump", "dump_pcd"):
        base = prep / "prepared_maps" / name
        if gt:
            rows = [gt(*(float(v) for v in line.split())) for line in (base / "traj_gt.txt").read_text().splitlines()]
            (base / "traj_gt.txt").write_text("".join(f"{r[0]:.9f} " + " ".join(f"{v:.9f}" for v in r[1:]) + "\n" for r in rows))
        if frame is not None:
            (base / "map_frame.json").write_text(frame)
        pcd = ["--source-pcd", prep / "prepared_maps/dump/map_export.pcd"] if name == "dump_pcd" else []
        os.remove(base / "source.json")
        assert main("source", base, *pcd) == 0


def yawed(angle, about_origin):
    """The whole trajectory turned about z; with about_origin the positions too (still one rigid transform)."""
    c, s = math.cos(angle), math.sin(angle)
    hc, hs = math.cos(angle / 2), math.sin(angle / 2)

    def turn(t, x, y, z, qx, qy, qz, qw):
        p = (c * x - s * y, s * x + c * y) if about_origin else (x, y)
        return (t, *p, z, hc * qx - hs * qy, hc * qy + hs * qx, hc * qz + hs * qw, hc * qw - hs * qz)
    return turn


@pytest.mark.parametrize("gt", [lambda t, x, *rest: (t, x + 0.06, *rest), yawed(1e-3, True), yawed(1e-3, False),
                                lambda t, x, y, z, *q: (t, x, y, z, 0, 0, 0, 0)],
                         ids=["offset", "rotation", "orientation", "no quaternion"])
def test_a_reference_that_is_not_the_one_of_map_frame_json_is_exit_2(prep, gt, capsys):
    change_dumps(prep, gt=lambda *row: row)
    assert main("check", prep, "sdf,dump,dump_pcd") == 0
    change_dumps(prep, gt=gt)
    assert main("check", prep, "sdf,dump,dump_pcd") == 2
    err = capsys.readouterr().err
    assert "after T_map_world" in err or "unit quaternion" in err


def frame_json(**change):
    return json.dumps({"T_map_world": {k: v for k, v in dict(FRAME, **change).items() if v is not None}})


@pytest.mark.parametrize("frame,text", [
    (frame_json(translation=[2.0, 3.0, -1.0], quaternion_xyzw=[0, 0, -SQ, SQ]), "after T_map_world"),  # T_world_map
    ("{}", "no T_map_world"), ("[]", "no T_map_world"), ("{", "no T_map_world"),
    (json.dumps({"T_map_world_first_pose": FRAME}), "no T_map_world"),
    (frame_json(translation=None), "no T_map_world"), (frame_json(quaternion_xyzw=None), "no T_map_world"),
    (frame_json(translation=[3, -2]), "unit quaternion"), (frame_json(quaternion_xyzw=[0, 0, 0, 0]), "unit quaternion"),
    (frame_json(quaternion_xyzw=[0, 0, 1, 1]), "unit quaternion"),
    (frame_json(quaternion_xyzw=[float("nan"), 0, 0, 1]), "unit quaternion")])
def test_a_map_frame_json_that_is_wrong_is_exit_2(prep, frame, text, capsys):
    change_dumps(prep, frame=frame)
    assert main("check", prep, "sdf,dump,dump_pcd") == 2
    assert text in capsys.readouterr().err


def test_the_prepared_maps_must_belong_together(prep, capsys):
    assert main("check", prep, "sdf,dump") == 2
    assert "needs dump_pcd" in capsys.readouterr().err
    assert main("check", prep, "sdf,dump_pcd") == 0
    (prep / "prepared_maps/dump/map_export.pcd").write_bytes(b"another export")
    os.remove(prep / "prepared_maps/dump/source.json")
    assert main("source", prep / "prepared_maps/dump") == 0
    assert main("check", prep, "sdf,dump,dump_pcd") == 2
    assert "not compiled from the export of dump" in capsys.readouterr().err
    resource(prep, "dump_pcd")
    (prep / "prepared_maps/dump_pcd/map_frame.json").write_text(json.dumps({"T_map_world": FRAME, "other": 1}))
    resource(prep, "dump_pcd")
    assert main("check", prep, "sdf,dump,dump_pcd") == 2
    assert "differ in map_frame_sha256" in capsys.readouterr().err
    (prep / "map.pcd").write_bytes(b"another recording")
    assert main("check", prep, "sdf") == 2
    assert "sdf was not compiled from" in capsys.readouterr().err


def test_source_refuses_what_it_cannot_describe(prep, capsys):
    base = prep / "prepared_maps"
    assert main("source", base / "dump") == 2  # exists
    for name in bench_maps.PREPARED:
        os.remove(base / name / "source.json")
    assert main("source", base / "sdf") == 2 and main("source", base / "dump", "--source-pcd", prep / "map.pcd") == 2
    (base / "dump" / "map" / "map_index.json").write_text(json.dumps({"num_submaps": 7}))
    assert main("source", base / "dump") == 2
    assert "not a GLIM dump" in capsys.readouterr().err
    os.remove(base / "dump_pcd" / "map" / "map_index.json")
    assert main("source", base / "dump_pcd", "--source-pcd", base / "dump/map_export.pcd") == 2
    os.remove(base / "dump" / "map_frame.json")
    os.remove(base / "dump" / "map" / "map_index.json")
    assert main("source", base / "dump") == 2
    assert not list(base.glob("*/source.json"))
    assert main("check", prep, "sdf") == 2


def test_a_prepared_session_gives_every_run_its_reference_and_skips_ndt_on_the_dump(session, tmp_path, prep):
    import shutil

    out = tmp_path / "srepo" / "out" / "t"
    shutil.copytree(prep / "prepared_maps", out / "prepared_maps", dirs_exist_ok=True)
    shutil.copy(prep / "traj_gt.txt", out)
    shutil.rmtree(out / "scenarios")  # not needed
    done, log, stubs = session("t", "1", "sdf,dump,dump_pcd", SIM_BENCH_GPU="1")
    assert done.returncode == 0, done.stderr
    runs = [re.sub(r".*bench_run.sh /ws/out/t ", "", line) for line in log if "bench_run.sh" in line]
    ndt = ("lidarloc", "lidarloc_noimu")
    assert runs == [f"{m} 1 {v} --gt /ws/out/t/bench/maps/{v}/traj_gt.txt" for v in ("sdf", "dump", "dump_pcd")
                    for m in ("glim", "lidarloc", "lidarloc_noimu", "glim_gpu") if v != "dump" or m not in ndt]
    assert json.loads((stubs / "host.json").read_text())["variants"] == ["sdf", "dump", "dump_pcd"]
    done, log, stubs = session("t", "1", "sdf,dump", SIM_BENCH_GPU="1")
    assert (done.returncode, log) == (2, [])


def test_a_session_on_world_variants_has_no_reference(session):
    done, log, _ = session("t", "1", "walls")
    assert done.returncode == 0 and not any("bench_run.sh" in line and "--gt" in line for line in log)


def test_a_traced_run_whose_node_died_is_kept_as_such(rec, harness):
    done, base = harness("glim", SIM_BENCH_STAGE_TRACE="1", STUB_KILL_NODE="1", STUB_NO_TRACE="1")
    assert done.returncode == 0, done.stderr
    assert json.loads((base / "resources.json").read_text())["node_exited"] is True


def test_a_glim_run_whose_pid_is_not_the_node_does_not_exist(rec, harness):
    done, base = harness("glim", STUB_NODE_NAME="/usr/bin/python3")
    assert done.returncode == 1 and "/glim_localization_node" in done.stderr and "is not" in done.stderr
    assert not (base / "resources.json").exists()
