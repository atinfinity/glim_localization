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
[[ -z "$STUB_FAIL" || "$1" != *"$STUB_FAIL"* ]] || exit 3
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
    assert "map_compiler failed for walls" in capsys.readouterr().err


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


def test_ref_hashes_the_files_of_the_variant_as_they_are(rec):
    assert main("prepare", rec, "walls", "--compiler", stub(rec)) == 0
    run_dir = rec / "bench" / "maps" / "walls" / "glim" / "run1"
    run_dir.mkdir(parents=True)
    assert main("ref", rec, "walls", run_dir) == 0
    record = json.loads((rec / "bench/maps/walls/map.json").read_text())
    ref = json.loads((run_dir / "map_ref.json").read_text())
    assert ref == {"variant": "walls", "export_sha256": record["export_sha256"],
                   "map_tree_sha256": record["map_tree_sha256"]}
    (rec / "bench/maps/walls/map_export.pcd").write_bytes(b"changed after prepare")
    assert main("ref", rec, "walls", run_dir) == 0
    assert json.loads((run_dir / "map_ref.json").read_text())["export_sha256"] != record["export_sha256"]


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
