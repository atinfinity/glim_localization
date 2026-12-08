"""Map cache of scripts/smoke_os1_128.sh: the key and validation logic on fake map directories, and the
script itself on a fake dataset with fake mapper, map_compiler and replay tools (no real data)."""

import fcntl
import json
import os
import shutil
import stat
import subprocess
import sys
import textwrap

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import smoke_map_cache as cache  # noqa: E402

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
SMOKE = os.path.join(REPO, "scripts", "smoke_os1_128.sh")


# ---------------------------------------------------------------------------------------------
# Unit tests: key, check, seal, install


def write(path, text):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as handle:
        handle.write(text)


def traj_text(n=20, t0=100.0):
    return "".join(f"{t0 + 0.1 * i:.9f} {0.5 * i:.6f} 0 0 0 0 0 1\n" for i in range(n))


def fake_entry(path, poses=20, coverage=0.99):
    write(os.path.join(path, "traj_glim.txt"), traj_text(poses))
    summary = {"failed": False, "trajectory_coverage": coverage, "num_trajectory_poses": poses}
    write(os.path.join(path, "mapper_summary.json"), json.dumps(summary))
    write(os.path.join(path, "dump", "000000", "data.txt"), "submap 0\n")
    write(os.path.join(path, "compiled", "tiles", "0.bin"), "tile 0\n")
    write(os.path.join(path, "mapper.log"), "log\n")
    return path


@pytest.fixture
def inputs(tmp_path):
    data = tmp_path / "data"
    write(str(data / "points" / "1.bin"), "a")
    write(str(data / "imu.csv"), "imu")
    config = tmp_path / "config"
    write(str(config / "config_sensors.json"), '{"T_lidar_imu": [0, 0, 0, 0, 0, 0, 1]}')
    write(str(config / "config_odometry.json"), '{"so_name": "libfake_module.so"}')
    tools = tmp_path / "tools"
    write(str(tools / "mapper"), "#!/bin/sh\n")
    libs = tmp_path / "libs"
    write(str(libs / "libfake_module.so"), "module v1")
    return tmp_path


def key_for(base, **override):
    args = {
        "inputs": [f"data={base / 'data'}", f"mapping_config={base / 'config'}"],
        "values": ["mapper_args=--end 80", "prior_end=80"],
        "binaries": [str(base / "tools" / "mapper")],
        "module_configs": [str(base / "config")],
        "search_path": [str(base / "libs")],
    }
    args.update(override)
    return cache.make_key(**args)


def test_key_is_deterministic_and_names_the_changed_component(inputs):
    first = key_for(inputs)
    assert key_for(inputs) == first
    assert f"binary:{os.path.realpath(inputs / 'libs' / 'libfake_module.so')}" in first["components"]

    write(str(inputs / "data" / "points" / "1.bin"), "b")
    changed = key_for(inputs)
    assert changed["key"] != first["key"]
    assert cache.changed_components(first["components"], changed["components"]) == ["input data"]

    assert cache.changed_components(changed["components"], key_for(inputs, values=["mapper_args=--end 70", "prior_end=70"])["components"]) == [
        "value mapper_args", "value prior_end"]

    write(str(inputs / "libs" / "libfake_module.so"), "module v2")
    assert cache.changed_components(changed["components"], key_for(inputs)["components"]) == ["binary libfake_module.so"]


def test_directory_hash_sees_names_contents_and_new_files(inputs):
    data = inputs / "data"
    base = cache.hash_tree(str(data))
    write(str(data / "points" / "2.bin"), "")
    added = cache.hash_tree(str(data))
    assert added != base
    os.rename(data / "points" / "2.bin", data / "points" / "3.bin")
    assert cache.hash_tree(str(data)) not in (base, added)
    with pytest.raises(cache.CacheError):
        cache.hash_tree(str(inputs / "missing"))


def test_directory_symlinks_are_followed(tmp_path):
    real = tmp_path / "real"
    write(str(real / "1.bin"), "a")
    data = tmp_path / "data"
    write(str(data / "imu.csv"), "imu")
    os.symlink("../real", data / "points")
    before = cache.hash_tree(str(data))
    write(str(real / "1.bin"), "b")  # the link text is the same, the contents are not
    assert cache.hash_tree(str(data)) != before


def test_symlink_loop_and_dangling_link_are_errors(tmp_path):
    data = tmp_path / "data"
    write(str(data / "points" / "1.bin"), "a")
    os.symlink("..", data / "points" / "up")
    with pytest.raises(cache.CacheError, match="symlink loop"):
        cache.hash_tree(str(data))
    os.remove(data / "points" / "up")
    os.symlink("missing", data / "points" / "gone")
    with pytest.raises(cache.CacheError, match="dangling"):
        cache.hash_tree(str(data))


# Runs <its path>.sh with its arguments, so a stub script can sit behind an ELF file with a DT_RPATH or DT_RUNPATH
EXEC_SH = '#include <stdio.h>\n#include <unistd.h>\nint main(int c, char** v) { char s[4096]; snprintf(s, sizeof s, "%s.sh", v[0]); ' \
          'v[0] = s; execv(s, v); return 127; }\n'


def elf_with_path(path, rpath, runpath):
    """An ELF executable at path with that DT_RPATH or DT_RUNPATH (the linker writes one of them); skips without cc or ELF."""
    if not sys.platform.startswith("linux") or shutil.which("cc") is None or shutil.which("readelf") is None:
        pytest.skip("needs cc and readelf on Linux")
    os.makedirs(os.path.dirname(path), exist_ok=True)
    flag = "--enable-new-dtags" if runpath else "--disable-new-dtags"
    subprocess.run(["cc", "-x", "c", "-o", path, "-", f"-Wl,{flag},-rpath,{rpath}"], input=EXEC_SH, text=True, check=True)


def test_modules_are_looked_up_like_the_loader(inputs, monkeypatch):
    for kind in ("rpath", "runpath", "env"):
        write(str(inputs / kind / "libfake_module.so"), f"module {kind}")
    rpath, runpath = str(inputs / "tools" / "rpath_tool"), str(inputs / "build" / "tools" / "runpath_tool")
    elf_with_path(rpath, str(inputs / "rpath"), runpath=False)
    elf_with_path(runpath, "$ORIGIN/../../runpath", runpath=True)
    rpath_dirs, runpath_dirs = cache.rpaths(runpath)
    assert rpath_dirs == [] and [os.path.normpath(d) for d in runpath_dirs] == [str(inputs / "runpath")]
    assert cache.rpaths(str(inputs / "config")) == ([], [])  # not an ELF file
    monkeypatch.setenv("LD_LIBRARY_PATH", str(inputs / "env"))

    def module(binary):
        return [c for c in key_for(inputs, binaries=[binary], search_path=None)["components"] if "libfake_module" in c]
    assert module(rpath) == [f"binary:{inputs / 'rpath' / 'libfake_module.so'}"]  # DT_RPATH before LD_LIBRARY_PATH
    assert module(runpath) == [f"binary:{inputs / 'env' / 'libfake_module.so'}"]  # LD_LIBRARY_PATH before DT_RUNPATH
    monkeypatch.setenv("LD_LIBRARY_PATH", str(inputs / "nowhere"))
    assert module(runpath) == [f"binary:{inputs / 'runpath' / 'libfake_module.so'}"]
    # The loader ignores DT_RPATH when DT_RUNPATH is set too (the linker writes one, other tools can write both)
    monkeypatch.setattr(cache, "rpaths", lambda path: ([str(inputs / "rpath")], [str(inputs / "runpath")]))
    assert module(runpath) == [f"binary:{inputs / 'runpath' / 'libfake_module.so'}"]
    monkeypatch.undo()
    with pytest.raises(cache.CacheError, match="is not on LD_LIBRARY_PATH nor on the RPATH or RUNPATH"):
        module(str(inputs / "tools" / "mapper"))


def test_a_module_that_is_not_found_is_an_error(inputs):
    with pytest.raises(cache.CacheError, match="libfake_module.so .* is not on LD_LIBRARY_PATH"):
        key_for(inputs, search_path=[str(inputs / "nowhere")])
    key_path = str(inputs / "key.json")
    assert cache.main(["key", "--out", key_path, "--modules", str(inputs / "config")]) == 2
    assert not os.path.exists(key_path)


def test_commented_out_modules_are_skipped(tmp_path):
    write(str(tmp_path / "config_odometry.json"), textwrap.dedent("""\
        {
          // "so_name": "libodometry_estimation_gpu.so",
          "so_name": "libodometry_estimation_cpu.so", // "so_name": "libother.so"
        }
        """))
    assert cache.so_names(str(tmp_path)) == ["libodometry_estimation_cpu.so"]


def test_parse_ldd():
    text = textwrap.dedent("""\
        \tlinux-vdso.so.1 (0x0000ffff9a1d0000)
        \tlibglim.so => /opt/glim/lib/libglim.so (0x0000ffff99e00000)
        \tlibgone.so => not found
        \tlibc.so.6 => /lib/aarch64-linux-gnu/libc.so.6 (0x0000ffff99c00000)
        \t/lib/ld-linux-aarch64.so.1 (0x0000ffff9a190000)
        """)
    resolved, missing = cache.parse_ldd(text)
    assert resolved == ["/opt/glim/lib/libglim.so", "/lib/aarch64-linux-gnu/libc.so.6", "/lib/ld-linux-aarch64.so.1"]
    assert missing == ["libgone.so"]


@pytest.fixture
def sealed(inputs):
    key = key_for(inputs)
    entry = fake_entry(str(inputs / "cache" / "map_full"))
    cache.seal(entry, key)
    assert cache.check(entry, key) is None
    return entry, key


def test_check_reports_a_missing_entry_and_a_key_change(inputs, sealed):
    entry, key = sealed
    assert cache.check(str(inputs / "cache" / "map_prefix"), key) == "no cached map"
    other = key_for(inputs, values=["mapper_args=--end 80", "prior_end=79"])
    assert cache.check(entry, other) == "the key changed: value prior_end"


@pytest.mark.parametrize("damage, expected", [
    (lambda e: write(os.path.join(e, "compiled", "tiles", "0.bin"), "tile X\n"), "contents differ"),
    (lambda e: write(os.path.join(e, "dump", "000000", "data.txt"), "sub"), "size differs"),
    (lambda e: os.remove(os.path.join(e, "dump", "000000", "data.txt")), "missing files"),
    (lambda e: write(os.path.join(e, "compiled", "extra.bin"), "x"), "unexpected files"),
    (lambda e: os.remove(os.path.join(e, cache.ENTRY_FILE)), "incomplete"),
    (lambda e: write(os.path.join(e, cache.ENTRY_FILE), "{"), "incomplete"),
])
def test_check_rejects_a_damaged_entry(sealed, damage, expected):
    entry, key = sealed
    damage(entry)
    reason = cache.check(entry, key)
    assert reason is not None and expected in reason


def test_check_revalidates_the_content_even_with_a_matching_manifest(sealed):
    entry, key = sealed
    # A file changed and its manifest entry forged: the content checks still run
    write(os.path.join(entry, "traj_glim.txt"), traj_text(19))
    meta = json.load(open(os.path.join(entry, cache.ENTRY_FILE)))
    meta["files"] = cache.manifest(entry)
    write(os.path.join(entry, cache.ENTRY_FILE), json.dumps(meta))
    assert "19 poses but mapper_summary.json says 20" in cache.check(entry, key)


@pytest.mark.parametrize("traj, summary, expected", [
    (traj_text(20).replace("0.500000", "nan", 1), None, "finite"),
    (traj_text(20).replace("0 0 0 1\n", "0 0 0 2\n", 1), None, "quaternion"),
    ("".join(reversed(traj_text(20).splitlines(True))), None, "not increasing"),
    ("100.0 1 2 3\n" + traj_text(19, 101.0), None, "8 finite numbers"),
    (traj_text(1), {"failed": False, "trajectory_coverage": 1.0}, "fewer than 2"),
    (None, {"failed": True, "trajectory_coverage": 1.0}, "failed: false"),
    (None, {"trajectory_coverage": 1.0}, "failed: false"),
    (None, {"failed": False, "trajectory_coverage": 0.94}, "below 0.95"),
    (None, {"failed": False, "trajectory_coverage": "1"}, "finite number"),
])
def test_seal_refuses_an_invalid_map_or_trajectory(tmp_path, traj, summary, expected):
    entry = fake_entry(str(tmp_path / "build"))
    if traj is not None:
        write(os.path.join(entry, "traj_glim.txt"), traj)
    if summary is not None:
        write(os.path.join(entry, "mapper_summary.json"), json.dumps(summary))
    with pytest.raises(cache.CacheError, match=expected):
        cache.seal(entry, {"key": "k", "components": {}})
    assert not os.path.exists(os.path.join(entry, cache.ENTRY_FILE))


def test_seal_refuses_an_empty_compiled_map(tmp_path):
    entry = fake_entry(str(tmp_path / "build"))
    shutil.rmtree(os.path.join(entry, "compiled"))
    os.makedirs(os.path.join(entry, "compiled", "empty"))
    with pytest.raises(cache.CacheError, match="compiled/ is missing or empty"):
        cache.seal(entry, {"key": "k", "components": {}})


def test_install_replaces_the_entry_and_refuses_an_unsealed_build(inputs, sealed):
    entry, key = sealed
    build = fake_entry(str(inputs / "cache" / ".tmp-map_full-1"), poses=30)
    with pytest.raises(cache.CacheError, match="not sealed"):
        cache.install(build, entry)
    cache.seal(build, key)
    cache.install(build, entry)
    assert not os.path.exists(build)
    assert sorted(os.listdir(inputs / "cache")) == ["map_full"]
    assert cache.check(entry, key) is None
    assert len(open(os.path.join(entry, "traj_glim.txt")).readlines()) == 30


def test_install_puts_the_old_entry_back_when_the_second_rename_fails(inputs, sealed, monkeypatch):
    entry, key = sealed
    build = fake_entry(str(inputs / "cache" / ".tmp-map_full-1"), poses=30)
    cache.seal(build, key)
    real_rename = os.rename

    def rename(src, dst):
        if src == build:
            raise OSError("simulated failure")
        real_rename(src, dst)

    monkeypatch.setattr(os, "rename", rename)
    with pytest.raises(OSError, match="simulated"):
        cache.install(build, entry)
    monkeypatch.undo()
    assert cache.check(entry, key) is None
    assert len(open(os.path.join(entry, "traj_glim.txt")).readlines()) == 20


def test_cleanup_removes_builds_and_restores_a_displaced_entry(inputs, sealed):
    entry, key = sealed
    cache_dir = os.path.dirname(entry)
    fake_entry(os.path.join(cache_dir, ".tmp-map_full-11"))
    fake_entry(os.path.join(cache_dir, ".old-map_full-12"))  # map_full exists: a leftover
    shutil.copytree(entry, os.path.join(cache_dir, ".old-map_prefix-13"))  # map_prefix is empty: put back
    write(os.path.join(cache_dir, ".smoke_os1_128_cache"), "marker")
    messages = cache.cleanup(cache_dir)
    assert len(messages) == 3 and "restored .old-map_prefix-13 as map_prefix" in messages[1]
    assert sorted(os.listdir(cache_dir)) == [".smoke_os1_128_cache", "map_full", "map_prefix"]
    assert cache.check(entry, key) is None
    assert cache.check(os.path.join(cache_dir, "map_prefix"), key) is None


def test_cli_check_exit_codes(inputs, sealed):
    entry, key = sealed
    key_path = str(inputs / "key.json")
    write(key_path, json.dumps(key))
    assert cache.main(["check", "--entry", entry, "--key", key_path]) == 0
    os.remove(os.path.join(entry, "mapper.log"))
    assert cache.main(["check", "--entry", entry, "--key", key_path]) == 1



def other_key(inputs):
    return key_for(inputs, values=["mapper_args=--end 80", "prior_end=80", "binary=candidate"])


def test_adopt_gives_a_copy_the_new_key_and_same_sees_the_same_files(inputs, sealed):
    entry, key = sealed
    new_key = other_key(inputs)
    target = str(inputs / "cache_b" / "map_full")
    os.makedirs(os.path.dirname(target))
    cache.adopt(entry, new_key, target)
    assert cache.check(target, new_key) is None and cache.check(entry, key) is None
    assert cache.check(target, key) is not None  # the copy answers to the new key only
    with open(os.path.join(target, cache.ENTRY_FILE)) as handle:
        assert json.load(handle)["notes"] == {"adopted_from": key["key"]}
    assert cache.same(entry, target) == (None, 5)
    assert sorted(os.listdir(os.path.dirname(target))) == [".lock", cache.CACHE_MARKER, "map_full"]  # no leftover build


def test_adopt_refuses_an_existing_entry_and_an_invalid_source(inputs, sealed):
    entry, _ = sealed
    target = str(inputs / "cache_b" / "map_full")
    fake_entry(target)
    with pytest.raises(cache.CacheError, match="exists"):
        cache.adopt(entry, other_key(inputs), target)
    shutil.rmtree(target)
    write(os.path.join(entry, "mapper.log"), "changed\n")
    with pytest.raises(cache.CacheError, match="not a valid entry"):
        cache.adopt(entry, other_key(inputs), target)
    assert os.listdir(os.path.dirname(target)) == []  # an invalid source writes nothing
    write(os.path.join(entry, "mapper.log"), "log\n")  # the source is valid again
    write(str(inputs / "other" / "file"), "x")  # a directory that is not a cache
    with pytest.raises(cache.CacheError, match="not a cache"):
        cache.adopt(entry, other_key(inputs), str(inputs / "other" / "map_full"))


def test_adopt_waits_for_no_run_and_refuses_a_symlinked_marker(inputs, sealed):
    entry, _ = sealed
    target = str(inputs / "cache_b" / "map_full")
    write(os.path.join(os.path.dirname(target), cache.CACHE_MARKER), cache.CACHE_MARKER_TEXT)  # the cache of that run
    with open(os.path.join(os.path.dirname(target), ".lock"), "a") as held:  # a smoke run holds the lock
        fcntl.flock(held, fcntl.LOCK_EX)
        with pytest.raises(cache.CacheError, match="holds"):
            cache.adopt(entry, other_key(inputs), target)
    assert not os.path.lexists(target)
    os.remove(os.path.join(os.path.dirname(target), cache.CACHE_MARKER))
    write(str(inputs / "elsewhere"), cache.CACHE_MARKER_TEXT)
    os.symlink(str(inputs / "elsewhere"), os.path.join(os.path.dirname(target), cache.CACHE_MARKER))
    with pytest.raises(cache.CacheError, match="symlink"):
        cache.adopt(entry, other_key(inputs), target)


def test_adopt_checks_the_entry_again_under_the_lock(inputs, sealed, monkeypatch):
    entry, _ = sealed
    target = str(inputs / "cache_b" / "map_full")
    installed = []

    def run_installs_first(handle, flags):  # a smoke run installed the map just before adopt got the lock
        os.makedirs(target)
        installed.append(target)

    monkeypatch.setattr(cache.fcntl, "flock", run_installs_first)
    with pytest.raises(cache.CacheError, match="exists"):
        cache.adopt(entry, other_key(inputs), target)
    assert installed and os.listdir(target) == []  # the run's entry is left alone


def test_adopt_leaves_nothing_when_the_copy_differs(inputs, sealed, monkeypatch):
    entry, _ = sealed
    target = str(inputs / "cache_b" / "map_full")
    os.makedirs(os.path.dirname(target))
    real_seal = cache.seal

    def damaging_seal(build, key, extra=None):  # the copy changes between the copy and the seal
        write(os.path.join(build, "mapper.log"), "other\n")
        real_seal(build, key, extra)

    monkeypatch.setattr(cache, "seal", damaging_seal)
    with pytest.raises(cache.CacheError, match="differs from the source"):
        cache.adopt(entry, other_key(inputs), target)
    assert sorted(os.listdir(os.path.dirname(target))) == [".lock", cache.CACHE_MARKER]


@pytest.mark.parametrize("damage", ["contents", "resealed", "extra"])
def test_same_reports_a_difference(inputs, sealed, damage):
    entry, key = sealed
    second = fake_entry(str(inputs / "cache_b" / "map_full"))
    cache.seal(second, other_key(inputs))
    assert cache.same(entry, second) == (None, 5)
    if damage == "contents":  # the manifest no longer matches: invalid, not merely different
        write(os.path.join(second, "mapper.log"), "lgo\n")  # same size
        reason, _ = cache.same(entry, second)
        assert reason.startswith(second) and "contents differ" in reason
        return
    if damage == "extra":
        write(os.path.join(second, "compiled", "tiles", "1.bin"), "tile 1\n")
    else:
        write(os.path.join(second, "mapper.log"), "lgo\n")  # same size, other contents
    cache.seal(second, other_key(inputs))  # valid under its own key, but not the same map
    reason, _ = cache.same(entry, second)
    assert reason.startswith("1 files differ")


def test_same_refuses_an_entry_that_is_not_sealed(inputs, sealed):
    entry, _ = sealed
    unsealed = fake_entry(str(inputs / "cache_b" / "map_full"))
    reason, count = cache.same(entry, unsealed)
    assert reason.startswith(unsealed) and count == 0


def test_cli_adopt_and_same(inputs, sealed, capsys):
    entry, _ = sealed
    key_path = str(inputs / "key_b.json")
    write(key_path, json.dumps(other_key(inputs)))
    target = str(inputs / "cache_b" / "map_full")
    os.makedirs(os.path.dirname(target))
    assert cache.main(["adopt", "--from", entry, "--key", key_path, "--entry", target]) == 0
    assert cache.main(["same", "--entry", entry, "--entry", target]) == 0
    assert "same 5 files" in capsys.readouterr().out
    assert cache.main(["adopt", "--from", entry, "--key", key_path, "--entry", target]) == 1
    os.remove(os.path.join(target, "mapper.log"))
    assert cache.main(["same", "--entry", entry, "--entry", target]) == 1
    with pytest.raises(SystemExit):
        cache.main(["same", "--entry", entry])


# ---------------------------------------------------------------------------------------------
# The script on a fake dataset: fake mapper, map_compiler and replay tools write plausible files

T0_NS = 1_000_000_000_000
FRAMES = 400  # 40 s at 10 Hz; a 20 s circle, so the tail revisits the prefix

CIRCLE = """
import math
def pose(t):  # a circle of radius 20 m, 20 s per turn, from the first frame
    a = 2 * math.pi * (t - %(t0)r) / 20.0
    return "%%.9f %%.6f %%.6f 0 0 0 %%.9f %%.9f" %% (t, 20 * math.cos(a), 20 * math.sin(a), math.sin(a / 2), math.cos(a / 2))
""" % {"t0": T0_NS * 1e-9}

FAKE_MAPPER = CIRCLE + """
import argparse, json, os, sys
p = argparse.ArgumentParser()
p.add_argument("--data"); p.add_argument("--config"); p.add_argument("--out"); p.add_argument("--end", type=float)
a = p.parse_args()
with open(os.environ["FAKE_LOG"], "a") as log:
    log.write("mapper %s\\n" % ("prefix" if a.end else "full"))
os.makedirs(os.path.join(a.out, "dump"), exist_ok=True)
open(os.path.join(a.out, "dump", "graph.txt"), "w").write("partial\\n")
if os.environ.get("FAKE_MAPPER_FAIL"):
    sys.exit(1)
stamps = sorted(int(n[:-4]) * 1e-9 for n in os.listdir(os.path.join(a.data, "points")))
stamps = [t for t in stamps if a.end is None or t <= a.end + 1e-6]
open(os.path.join(a.out, "traj_glim.txt"), "w").write("".join(pose(t) + "\\n" for t in stamps))
json.dump({"failed": False, "trajectory_coverage": 1.0, "num_trajectory_poses": len(stamps), "num_submaps": 3},
          open(os.path.join(a.out, "mapper_summary.json"), "w"))
"""

FAKE_COMPILER = """
import os, shutil, sys
shutil.copytree(sys.argv[1], sys.argv[2])
if os.environ.get("FAKE_COMPILER_FAIL"):  # a partial compiled/ is left behind
    sys.exit(1)
open(os.path.join(sys.argv[2], "map.txt"), "w").write("compiled\\n")
print("wrote 3 submaps")
"""

FAKE_REPLAY = CIRCLE + """
import argparse, json, os
p = argparse.ArgumentParser()
for name in ("--data", "--config", "--map", "--out", "--start", "--init-stamp"):
    p.add_argument(name)
p.add_argument("--init-pose", nargs=7)
a = p.parse_args()
assert os.path.isfile(os.path.join(a.map, "map.txt")), "not a compiled map"
start = float(a.start or a.init_stamp)
stamps = sorted(int(n[:-4]) for n in os.listdir(os.path.join(a.data, "points")))
stamps = [s for s in stamps if s * 1e-9 >= start - 1e-6]
os.makedirs(a.out, exist_ok=True)
open(os.path.join(a.out, "traj_localization.txt"), "w").write("".join(pose(s * 1e-9) + "\\n" for s in stamps))
with open(os.path.join(a.out, "frames.csv"), "w") as f:
    f.write("stamp_ns,result,t_load_ms,t_preprocess_ms,t_odometry_ms\\n")
    f.writelines("%d,estimated,1,1,10\\n" % s for s in stamps)
json.dump({"num_frames": len(stamps)}, open(os.path.join(a.out, "summary.json"), "w"))
backend = os.environ.get("FAKE_REPLAY_BACKEND") or ("gpu" if os.path.basename(a.config) == "gpu" else "cpu")
json.dump({"config": a.config, "effective": {"backend": backend}}, open(os.path.join(a.out, "replay_args.json"), "w"))
print("replayed %d frames" % len(stamps))
"""


def make_tool(path, body):
    write(path, f"#!{sys.executable}\n" + body)
    os.chmod(path, os.stat(path).st_mode | stat.S_IXUSR)


@pytest.fixture
def smoke(tmp_path):
    if shutil.which("flock") is None or shutil.which("realpath") is None:
        pytest.skip("needs flock and GNU realpath (run inside the container)")
    data = tmp_path / "dataset"
    os.makedirs(data / "points")
    for i in range(FRAMES):
        open(data / "points" / f"{T0_NS + i * 100_000_000}.bin", "w").close()
    write(str(data / "imu.csv"), "stamp_ns,acc_x,acc_y,acc_z,gyro_x,gyro_y,gyro_z\n")
    tools = tmp_path / "build" / "tools"
    make_tool(str(tools / "glim_localization_mapper"), FAKE_MAPPER)
    make_tool(str(tools / "map_compiler"), FAKE_COMPILER)
    make_tool(str(tools / "glim_localization_replay"), FAKE_REPLAY)
    log = tmp_path / "calls.log"
    cache_dir = tmp_path / "cache"
    libs = tmp_path / "libs"  # the GLIM modules named in config/mapping_cpu, found on LD_LIBRARY_PATH
    for name in cache.so_names(os.path.join(REPO, "glim_localization", "config", "mapping_cpu")):
        write(str(libs / name), f"fake {name}\n")

    def run(*args, expect=0, **env):
        log.write_text("")
        environment = dict(os.environ, GLIM_LOC_PYTHON=sys.executable, SMOKE_BUILD_DIR=str(tmp_path / "build"),
                           SMOKE_CACHE_DIR=str(cache_dir), FAKE_LOG=str(log), PRIOR_END="20", TAIL_START="22",
                           LD_LIBRARY_PATH=str(libs))
        environment.update(env)
        result = subprocess.run(["bash", SMOKE, *args, str(data), str(tmp_path / "run")], env=environment,
                                capture_output=True, text=True, check=False)
        output = result.stdout + result.stderr
        assert result.returncode == expect, output
        calls = log.read_text().split()[1::2]
        return output, calls

    run.tmp_path = tmp_path
    run.cache = cache_dir
    run.tools = tools
    run.libs = libs
    return run


def snapshot(*dirs):
    """Every path below the directories with its size and modification time."""
    state = {}
    for top in dirs:
        for root, subdirs, files in os.walk(top):
            for name in subdirs + files:
                full = os.path.join(root, name)
                info = os.lstat(full)
                state[full] = (info.st_size, info.st_mtime_ns)
    return state


def maps(run):
    return json.load(open(run.tmp_path / "run" / "smoke_summary.json"))["maps"]


def test_smoke_cold_warm_force_and_invalidation(smoke):
    output, calls = smoke()
    assert calls == ["full", "prefix"]
    assert "map_full: REBUILDING (no cached map)" in output
    assert "RESULT: PASS" in output
    summary = json.load(open(smoke.tmp_path / "run" / "smoke_summary.json"))
    for step in ("mapper_full", "map_compiler_full", "mapper_prefix", "map_compiler_prefix", "replay_heldout",
                 "evaluate_heldout", "total"):
        assert step in summary["timings_s"]
    assert sorted(os.listdir(smoke.cache)) == [".lock", ".smoke_os1_128_cache", "map_full", "map_prefix"]

    output, calls = smoke()
    assert calls == []
    assert "map_full: REUSED" in output and "map_prefix: REUSED" in output
    assert "replay_heldout" in json.load(open(smoke.tmp_path / "run" / "smoke_summary.json"))["timings_s"]
    assert "RESULT: PASS" in output

    output, calls = smoke("--force")
    assert calls == ["full", "prefix"]
    assert maps(smoke) == {"full": {"action": "rebuilt", "reason": "--force"},
                           "prefix": {"action": "rebuilt", "reason": "--force"}}

    # A config change invalidates both maps; a split change only the prefix
    output, calls = smoke(CONFIG_PATCH="random_downsample_target 5000")
    assert calls == ["full", "prefix"]
    assert maps(smoke)["full"]["reason"] == "the key changed: input mapping_config"
    output, calls = smoke(CONFIG_PATCH="random_downsample_target 5000", PRIOR_END="19")
    assert calls == ["prefix"]
    assert maps(smoke)["prefix"]["reason"] == "the key changed: value mapper_args, value prior_end"

    # A changed binary
    with open(smoke.tools / "map_compiler", "a") as handle:
        handle.write("# v2\n")
    output, calls = smoke()
    assert calls == ["full", "prefix"]
    assert "binary map_compiler" in maps(smoke)["full"]["reason"]


def test_smoke_reuses_an_adopted_map_of_another_binary(smoke):
    smoke()  # binary A builds both maps in smoke.cache
    with open(smoke.tools / "map_compiler", "a") as handle:
        handle.write("# v2\n")
    cache_b, cache_b2 = smoke.tmp_path / "cache_b", smoke.tmp_path / "cache_b2"
    output, calls = smoke(SMOKE_CACHE_DIR=str(cache_b))  # binary B rebuilds; its key files stay in the out dir
    assert calls == ["full", "prefix"]
    for label in ("full", "prefix"):
        assert cache.main(["adopt", "--from", str(smoke.cache / f"map_{label}"),
                           "--key", str(smoke.tmp_path / "run" / f"cache_key_{label}.json"),
                           "--entry", str(cache_b2 / f"map_{label}")]) == 0
    with open(cache_b2 / cache.CACHE_MARKER) as handle, open(smoke.cache / cache.CACHE_MARKER) as script_marker:
        assert handle.read() == script_marker.read()
    output, calls = smoke(SMOKE_CACHE_DIR=str(cache_b2))
    assert calls == [] and "RESULT: PASS" in output
    assert maps(smoke)["full"]["action"] == "reused" and maps(smoke)["prefix"]["action"] == "reused"
    for label in ("full", "prefix"):
        assert cache.main(["same", "--entry", str(smoke.cache / f"map_{label}"), "--entry", str(cache_b2 / f"map_{label}")]) == 0


def test_smoke_rejects_a_corrupt_cached_map(smoke):
    smoke()
    with open(smoke.cache / "map_full" / "compiled" / "map.txt", "w") as handle:
        handle.write("corrupted\n")
    output, calls = smoke()
    assert calls == ["full"]
    assert "map_full: REBUILDING (the cached map is corrupt (compiled/map.txt: size differs))" in output
    assert "map_prefix: REUSED" in output


def test_smoke_never_reuses_a_failed_build(smoke):
    output, calls = smoke(expect=1, FAKE_MAPPER_FAIL="1")
    assert calls == ["full"]
    assert sorted(os.listdir(smoke.cache)) == [".lock", ".smoke_os1_128_cache"]  # no entry, no temporary build left

    smoke()
    before = open(smoke.cache / "map_full" / "cache_entry.json").read()
    # A failed forced rebuild keeps the previous complete entry, which is then reused
    output, calls = smoke("--force", expect=1, FAKE_MAPPER_FAIL="1")
    assert sorted(os.listdir(smoke.cache)) == [".lock", ".smoke_os1_128_cache", "map_full", "map_prefix"]
    assert open(smoke.cache / "map_full" / "cache_entry.json").read() == before
    output, calls = smoke()
    assert calls == []


def test_smoke_refuses_a_foreign_cache_dir(smoke):
    os.makedirs(smoke.cache)
    write(str(smoke.cache / "keep.txt"), "not ours")
    output, _ = smoke(expect=1)
    assert "was not created by this script" in output
    assert os.path.exists(smoke.cache / "keep.txt")


def test_smoke_self_branch_caches_only_the_full_map(smoke):
    # The tail from 30 s spends only 10 s near the prefix: no revisit, so self-localization on the full map
    output, calls = smoke(TAIL_START="30")
    assert calls == ["full"]
    assert "no revisit, self-localization" in output and "RESULT: PASS" in output
    assert list(maps(smoke)) == ["full"]
    assert sorted(os.listdir(smoke.cache)) == [".lock", ".smoke_os1_128_cache", "map_full"]
    output, calls = smoke(TAIL_START="30")
    assert calls == []
    assert maps(smoke)["full"]["action"] == "reused" and "replay_self" in output


def test_smoke_never_caches_a_failed_map_compiler(smoke):
    output, calls = smoke(expect=1, FAKE_COMPILER_FAIL="1")
    assert calls == ["full"]
    assert sorted(os.listdir(smoke.cache)) == [".lock", ".smoke_os1_128_cache"]  # the partial compiled/ is gone
    output, calls = smoke()
    assert calls == ["full", "prefix"]
    assert maps(smoke)["full"]["reason"] == "no cached map"


def test_smoke_removes_leftovers_of_an_interrupted_run(smoke):
    smoke()
    fake_entry(str(smoke.cache / ".tmp-map_full-99999"))
    fake_entry(str(smoke.cache / ".old-map_prefix-99998"))  # map_prefix is still there: a leftover
    output, calls = smoke()
    assert calls == []
    assert "cache: removed the unfinished build .tmp-map_full-99999" in output
    assert "cache: removed the replaced entry .old-map_prefix-99998" in output
    assert sorted(os.listdir(smoke.cache)) == [".lock", ".smoke_os1_128_cache", "map_full", "map_prefix"]

    # An install interrupted between its two renames: the displaced entry is put back and reused
    os.rename(smoke.cache / "map_prefix", smoke.cache / ".old-map_prefix-99997")
    output, calls = smoke()
    assert calls == []
    assert "restored .old-map_prefix-99997 as map_prefix" in output and "map_prefix: REUSED" in output


def test_smoke_a_concurrent_run_exits_and_touches_nothing(smoke):
    import fcntl
    smoke()
    fake_entry(str(smoke.cache / ".tmp-map_full-99999"))  # would be removed by a run that got the lock
    before = snapshot(smoke.cache, smoke.tmp_path / "run")
    with open(smoke.cache / ".lock", "a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        output, calls = smoke("--force", expect=1)
    assert "another smoke_os1_128.sh run holds" in output
    assert calls == []
    assert snapshot(smoke.cache, smoke.tmp_path / "run") == before


def test_smoke_force_in_any_position_and_a_missing_module(smoke):
    environment = dict(os.environ, GLIM_LOC_PYTHON=sys.executable)
    for args in (["-x", "data"], ["data", "out", "more"], []):
        result = subprocess.run(["bash", SMOKE, *args], env=environment, capture_output=True, text=True)
        assert result.returncode == 2 and "usage" in result.stderr
    smoke()
    # --force after the positional arguments
    result = subprocess.run(["bash", SMOKE, str(smoke.tmp_path / "dataset"), str(smoke.tmp_path / "run"), "--force"],
                            env=dict(os.environ, GLIM_LOC_PYTHON=sys.executable, SMOKE_BUILD_DIR=str(smoke.tmp_path / "build"),
                                     SMOKE_CACHE_DIR=str(smoke.cache), FAKE_LOG=str(smoke.tmp_path / "calls.log"),
                                     PRIOR_END="20", TAIL_START="22", LD_LIBRARY_PATH=str(smoke.libs)),
                            capture_output=True, text=True)
    assert result.returncode == 0, result.stdout + result.stderr
    assert maps(smoke)["full"]["reason"] == "--force"
    # A GLIM module that is not on LD_LIBRARY_PATH is an error, not a key component
    output, calls = smoke(expect=2, LD_LIBRARY_PATH=str(smoke.tmp_path / "nowhere"))
    assert "is not on LD_LIBRARY_PATH" in output and calls == []


def test_smoke_backend_cpu_is_the_default_and_gpu_uses_config_gpu_with_the_patched_extrinsics(smoke):
    run_dir = smoke.tmp_path / "run"
    output, _ = smoke()
    args = json.load(open(run_dir / "replay_heldout" / "replay_args.json"))
    assert args["config"] == str(run_dir / "config_localization") and args["effective"]["backend"] == "cpu"
    assert json.load(open(run_dir / "smoke_summary.json"))["backend"] == "cpu"
    assert not (run_dir / "config_localization" / "gpu").exists()

    output, calls = smoke(SMOKE_BACKEND="gpu")  # the CPU maps are reused
    assert calls == [] and "replay (heldout): backend gpu" in output and "RESULT: PASS" in output
    args = json.load(open(run_dir / "replay_heldout" / "replay_args.json"))
    assert args["config"] == str(run_dir / "config_localization" / "gpu") and args["effective"]["backend"] == "gpu"
    assert json.load(open(run_dir / "smoke_summary.json"))["backend"] == "gpu"
    # config/gpu reads the shared files of its parent: the OS1 extrinsic is in the one the replay uses
    assert "0.006253, -0.011775, 0.007645" in (run_dir / "config_localization" / "config_sensors.json").read_text()
    assert (run_dir / "config_localization" / "gpu" / "config.json").read_text() == open(
        os.path.join(REPO, "glim_localization", "config", "gpu", "config.json")).read()


def test_smoke_backend_self_branch_checks_the_backend_too(smoke):
    output, _ = smoke(TAIL_START="30", SMOKE_BACKEND="gpu")
    assert "replay (self): backend gpu" in output
    output, _ = smoke(TAIL_START="30", SMOKE_BACKEND="gpu", FAKE_REPLAY_BACKEND="cpu", expect=1)
    assert "did not run with the backend gpu" in output and "RESULT: PASS" not in output


def test_smoke_fails_when_the_replay_ran_with_another_backend(smoke):
    output, _ = smoke(FAKE_REPLAY_BACKEND="gpu", expect=1)  # cpu requested
    assert "did not run with the backend cpu" in output and "RESULT: PASS" not in output


def test_smoke_refuses_an_unknown_backend(smoke):
    output, calls = smoke(SMOKE_BACKEND="cuda", expect=2)
    assert "SMOKE_BACKEND must be cpu or gpu" in output and calls == []
    assert not (smoke.tmp_path / "run").exists()
