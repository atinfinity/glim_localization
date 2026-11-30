"""Tests for scripts/replay_drop.py: windows, options, hard links, meta, errors, and mutations of the selection."""
import errno
import hashlib
import json
import os
import stat
import struct
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import replay_drop  # noqa: E402

BASE = 5_000_000_000  # first frame, ns
FRAME_PERIOD = 100_000_000
NUM_FRAMES = 30
IMU_PERIOD = 10_000_000  # 100 Hz, from 0.5 s before the first frame
IMU_LEAD = 500_000_000
NUM_IMU = 400
IMU_HEADER = "stamp_ns,acc_x,acc_y,acc_z,gyro_x,gyro_y,gyro_z"


def cloud(stamp, fill=0):
    """A valid point file: the 32 byte header and one point."""
    return struct.pack("<4sIqIIII", b"GLRP", 1, stamp, 1, 3, 20, 0) + bytes([fill]) * 20


def make_dataset(root, wheel=False):
    os.makedirs(root / "points")
    for i in range(NUM_FRAMES):
        stamp = BASE + i * FRAME_PERIOD
        (root / "points" / f"{stamp:019d}.bin").write_bytes(cloud(stamp, i))
    rows = [IMU_HEADER]
    for k in range(NUM_IMU):
        stamp = BASE - IMU_LEAD + k * IMU_PERIOD
        rows.append(f"{stamp},{k}.5,0,9.81,0,0,0.{k}")
    (root / "imu.csv").write_text("\n".join(rows) + "\n")
    (root / "traj_gt.txt").write_text("# gt\n1.0 0 0 0 0 0 0 1\n")
    meta = {
        "format": "glim_localization_replay",
        "version": 1,
        "stamp_definition": "first_point",
        "per_point_time": True,
        "num_frames": NUM_FRAMES,
        "num_imu": NUM_IMU,
    }
    if wheel:
        (root / "wheel_odom.csv").write_text("stamp_ns,vx,vy,vz,wx,wy,wz\n1,0,0,0,0,0,0\n")
        meta["num_wheel_odom"] = 1
    meta["conversion"] = {"tool": "test"}
    (root / "meta.json").write_text(json.dumps(meta, indent=2) + "\n")
    return root


@pytest.fixture
def src(tmp_path):
    return make_dataset(tmp_path / "src")


def snapshot(root):
    """Relative path -> (sha256, mode, mtime_ns, inode link count)."""
    out = {}
    for base, dirs, files in os.walk(root):
        for name in files + dirs:
            full = os.path.join(base, name)
            st = os.stat(full)
            digest = hashlib.sha256(open(full, "rb").read()).hexdigest() if os.path.isfile(full) else None
            out[os.path.relpath(full, root)] = (digest, stat.S_IMODE(st.st_mode), st.st_mtime_ns)
    return out


def run(src, out, *options):
    return replay_drop.main([str(src), "--out", str(out), *options])


def imu_stamps(root):
    lines = (root / "imu.csv").read_text().splitlines()[1:]
    return [int(line.split(",")[0]) for line in lines]


def frame_stamps(root):
    return [int(n[:-4]) for n in sorted(os.listdir(root / "points"))]


def meta_of(root):
    return json.loads((root / "meta.json").read_text())


# ---- windows ----


def test_imu_window_is_half_open_at_both_ends(src, tmp_path):
    # Relative times: the sample at exactly START is removed, the one at exactly START + DUR is kept.
    out = tmp_path / "o"
    assert run(src, out, "--drop-imu", "1:0.1") == 0
    stamps = imu_stamps(out)
    rel = [s - BASE for s in stamps]
    assert 1_000_000_000 not in rel
    assert 1_090_000_000 not in rel
    assert 1_100_000_000 in rel
    assert 990_000_000 in rel
    assert len(stamps) == NUM_IMU - 10  # exactly 10 samples in [1.0, 1.1)
    removed = meta_of(out)["drop"]["drop_imu"][0]["removed"]
    assert removed == 10


def test_imu_window_one_ns_off_at_both_ends(src, tmp_path):
    out = tmp_path / "o"
    # [0.99999999999, ...) is finer than 1 ns: rejected. 1 ns windows: START inclusive, START + 1 ns exclusive.
    assert run(src, out, "--drop-imu", "1.000000001:0.000000001") == 2  # no sample at that instant
    assert run(src, out, "--drop-imu", "1:0.000000001") == 0
    assert len(imu_stamps(out)) == NUM_IMU - 1


def test_imu_times_are_relative_to_the_first_frame(src, tmp_path):
    out = tmp_path / "o"
    assert run(src, out, "--drop-imu", "0:0.02") == 0
    rel = {s - BASE for s in imu_stamps(out)}
    assert 0 not in rel and 10_000_000 not in rel and 20_000_000 in rel and -10_000_000 in rel


def test_frame_window_starts_at_the_first_frame_at_or_after_start(src, tmp_path):
    out = tmp_path / "o"
    assert run(src, out, "--drop-frames", "1.0:3") == 0
    rel = [(s - BASE) // FRAME_PERIOD for s in frame_stamps(out)]
    assert rel == [i for i in range(NUM_FRAMES) if i not in (10, 11, 12)]
    out2 = tmp_path / "o2"
    assert run(src, out2, "--drop-frames", "1.000000001:1") == 0  # just after frame 10: starts at frame 11
    rel = [(s - BASE) // FRAME_PERIOD for s in frame_stamps(out2)]
    assert 10 in rel and 11 not in rel
    out3 = tmp_path / "o3"
    assert run(src, out3, "--drop-frames", "0.999999999:1") == 0  # just before frame 10: frame 10 goes
    rel = [(s - BASE) // FRAME_PERIOD for s in frame_stamps(out3)]
    assert 10 not in rel and 9 in rel and 11 in rel


def test_frame_window_last_frame_exactly_fits_and_one_more_fails(src, tmp_path):
    assert run(src, tmp_path / "ok", "--drop-frames", "2.8:2") == 0
    assert len(frame_stamps(tmp_path / "ok")) == NUM_FRAMES - 2
    assert run(src, tmp_path / "bad", "--drop-frames", "2.8:3") == 2
    assert not (tmp_path / "bad").exists()
    assert run(src, tmp_path / "bad2", "--drop-frames", "2.9000001:1") == 2


def test_keep_every(src, tmp_path):
    out = tmp_path / "o"
    assert run(src, out, "--keep-every", "3") == 0
    idx = [(s - BASE) // FRAME_PERIOD for s in frame_stamps(out)]
    assert idx == list(range(0, NUM_FRAMES, 3))
    assert meta_of(out)["drop"]["keep_every"] == {"n": 3, "removed": NUM_FRAMES - 10}


def test_keep_every_one_removes_nothing_and_fails(src, tmp_path):
    assert run(src, tmp_path / "o", "--keep-every", "1") == 2
    assert not (tmp_path / "o").exists()


def test_random_is_deterministic_and_depends_on_the_seed(src, tmp_path):
    for name, seed in (("a", 7), ("b", 7), ("c", 8)):
        assert run(src, tmp_path / name, "--drop-random", "0.3", "--seed", str(seed)) == 0
    assert frame_stamps(tmp_path / "a") == frame_stamps(tmp_path / "b")
    assert frame_stamps(tmp_path / "a") != frame_stamps(tmp_path / "c")
    removed = NUM_FRAMES - len(frame_stamps(tmp_path / "a"))
    assert 0 < removed < NUM_FRAMES
    assert meta_of(tmp_path / "a")["drop"]["removed_frame_stamps_ns"] == [
        s for s in frame_stamps(src) if s not in set(frame_stamps(tmp_path / "a"))
    ]
    rec = meta_of(tmp_path / "a")["drop"]
    assert rec["drop_random"] == {"p": 0.3, "seed": 7, "removed": removed}


def test_random_draw_does_not_depend_on_the_other_options(src, tmp_path):
    assert run(src, tmp_path / "a", "--drop-random", "0.3", "--seed", "5") == 0
    assert run(src, tmp_path / "b", "--drop-random", "0.3", "--seed", "5", "--drop-frames", "0:3") == 0
    only_random = set(range(NUM_FRAMES)) - {(s - BASE) // FRAME_PERIOD for s in frame_stamps(tmp_path / "a")}
    both = set(range(NUM_FRAMES)) - {(s - BASE) // FRAME_PERIOD for s in frame_stamps(tmp_path / "b")}
    assert both == only_random | {0, 1, 2}


def test_option_order_does_not_matter_and_overlaps_are_united(src, tmp_path):
    a = ["--keep-every", "2", "--drop-frames", "0.2:3", "--drop-imu", "1:0.1", "--drop-random", "0.2", "--seed", "1"]
    b = ["--drop-random", "0.2", "--seed", "1", "--drop-imu", "1:0.1", "--drop-frames", "0.2:3", "--keep-every", "2"]
    assert run(src, tmp_path / "a", *a) == 0
    assert run(src, tmp_path / "b", *b) == 0
    assert frame_stamps(tmp_path / "a") == frame_stamps(tmp_path / "b")
    assert (tmp_path / "a" / "imu.csv").read_bytes() == (tmp_path / "b" / "imu.csv").read_bytes()
    # frames 2 and 4 are removed by both keep-every 2 and the window: counted once in the total
    rec = meta_of(tmp_path / "a")["drop"]
    assert rec["frames"]["removed"] == NUM_FRAMES - len(frame_stamps(tmp_path / "a"))
    assert rec["frames"]["removed"] < rec["keep_every"]["removed"] + 3 + rec["drop_random"]["removed"]


def test_two_imu_windows_and_overlapping_windows(src, tmp_path):
    assert run(src, tmp_path / "a", "--drop-imu", "0.5:0.1", "--drop-imu", "2:0.1") == 0
    assert len(imu_stamps(tmp_path / "a")) == NUM_IMU - 20
    # overlapping windows remove each sample once
    assert run(src, tmp_path / "b", "--drop-imu", "0.5:0.2", "--drop-imu", "0.6:0.2") == 0
    assert len(imu_stamps(tmp_path / "b")) == NUM_IMU - 30
    rec = meta_of(tmp_path / "b")["drop"]
    assert rec["imu"]["removed"] == 30
    assert [w["removed"] for w in rec["drop_imu"]] == [20, 20]  # each window counts all its samples


# ---- output structure ----


def test_point_files_are_hard_links_and_other_files_are_copies(tmp_path):
    src = make_dataset(tmp_path / "src", wheel=True)
    out = tmp_path / "o"
    assert run(src, out, "--drop-frames", "0:2", "--drop-imu", "1:0.1") == 0
    for name in os.listdir(out / "points"):
        assert os.path.samefile(out / "points" / name, src / "points" / name)
        assert os.stat(out / "points" / name).st_nlink == 2
    for name in ("traj_gt.txt", "wheel_odom.csv", "imu.csv", "meta.json"):
        assert not os.path.samefile(out / name, src / name)
    assert (out / "traj_gt.txt").read_bytes() == (src / "traj_gt.txt").read_bytes()
    assert (out / "wheel_odom.csv").read_bytes() == (src / "wheel_odom.csv").read_bytes()
    assert meta_of(out)["num_wheel_odom"] == 1
    assert not os.path.lexists(str(out) + ".partial")


def test_writing_the_output_never_changes_the_source(tmp_path):
    src = make_dataset(tmp_path / "src", wheel=True)
    before = snapshot(src)
    assert run(src, tmp_path / "o", "--drop-frames", "0:2", "--drop-imu", "1:0.1", "--keep-every", "2") == 0
    assert snapshot(src) == before
    # a failing run leaves it alone as well, and no partial output
    assert run(src, tmp_path / "o2", "--drop-imu", "100:1") == 2
    assert snapshot(src) == before
    assert not (tmp_path / "o2").exists() and not os.path.lexists(str(tmp_path / "o2") + ".partial")


@pytest.mark.parametrize("name", ["EXDEV", "EPERM", "EMLINK", "ENOSYS", "ENOTSUP", "EOPNOTSUPP"])
def test_copy_fallback_across_devices(src, tmp_path, monkeypatch, capsys, name):
    code = getattr(errno, name)

    def no_link(a, b):
        raise OSError(code, os.strerror(code))

    monkeypatch.setattr(os, "link", no_link)
    out = tmp_path / "o"
    assert run(src, out, "--drop-frames", "0:1") == 0
    err = capsys.readouterr().err
    assert err.count("cannot hard link") == 1  # one message
    for name in os.listdir(out / "points"):
        assert not os.path.samefile(out / "points" / name, src / "points" / name)
        assert (out / "points" / name).read_bytes() == (src / "points" / name).read_bytes()


def test_other_os_errors_of_link_are_not_swallowed(src, tmp_path, monkeypatch):
    def no_link(a, b):
        raise OSError(13, "Permission denied")

    monkeypatch.setattr(os, "link", no_link)
    assert run(src, tmp_path / "o", "--drop-frames", "0:1") == 2  # an error, no silent copy
    assert not (tmp_path / "o").exists() and not os.path.lexists(str(tmp_path / "o") + ".partial")


def test_nothing_dropped_is_byte_identical_except_meta(tmp_path):
    src = make_dataset(tmp_path / "src", wheel=True)
    out = tmp_path / "o"
    assert run(src, out) == 0
    a, b = snapshot(src), snapshot(out)
    assert set(a) == set(b)
    for rel in a:
        if rel != "meta.json":
            assert a[rel][0] == b[rel][0], rel
    old, new = meta_of(src), meta_of(out)
    drop = new.pop("drop")
    assert new == old
    assert drop["frames"]["removed"] == 0 and drop["imu"]["removed"] == 0


def test_nothing_dropped_with_zero_probability(src, tmp_path):
    assert run(src, tmp_path / "o", "--drop-random", "0", "--seed", "1") == 0
    assert frame_stamps(tmp_path / "o") == frame_stamps(src)


def test_imu_rows_are_kept_verbatim_and_counts_match_the_reader(src, tmp_path):
    out = tmp_path / "o"
    assert run(src, out, "--drop-imu", "1:0.1", "--drop-frames", "0.5:4") == 0
    src_rows = (src / "imu.csv").read_text().splitlines()
    out_rows = (out / "imu.csv").read_text().splitlines()
    assert out_rows[0] == IMU_HEADER
    assert out_rows[1:] == [r for r in src_rows[1:] if not 1_000_000_000 <= int(r.split(",")[0]) - BASE < 1_100_000_000]
    meta = meta_of(out)
    assert meta["num_imu"] == len(out_rows) - 1
    assert meta["num_frames"] == len(os.listdir(out / "points")) == NUM_FRAMES - 4


def test_meta_record(tmp_path):
    src = make_dataset(tmp_path / "src")
    out = tmp_path / "o"
    assert run(src, out, "--drop-imu", "1:0.1", "--drop-frames", "2:3", "--keep-every", "5", "--drop-random", "0.1", "--seed", "9") == 0
    rec = meta_of(out)["drop"]
    assert rec["dataset_start_ns"] == BASE
    assert rec["drop_imu"] == [{"start_s": 1.0, "duration_s": 0.1, "removed": 10}]
    assert rec["drop_frames"] == [{"start_s": 2.0, "count": 3, "first_index": 20}]
    assert rec["keep_every"]["n"] == 5 and rec["drop_random"]["seed"] == 9
    assert rec["frames"]["source"] == NUM_FRAMES and rec["imu"]["source"] == NUM_IMU
    assert rec["frames"]["kept"] + rec["frames"]["removed"] == NUM_FRAMES
    assert len(rec["removed_frame_stamps_ns"]) == rec["frames"]["removed"]
    assert rec["source_sha256"] == replay_drop.dataset_hash(src)
    kept = set(frame_stamps(out))
    assert rec["removed_frame_stamps_ns"] == [x for x in frame_stamps(src) if x not in kept]
    assert len(rec["removed_frame_stamps_ns"]) > 0 and all(x > 0 for x in rec["removed_frame_stamps_ns"])
    assert rec["source_sha256"] != "0" * 64
    assert meta_of(out)["conversion"] == {"tool": "test"}


def test_source_hash_depends_on_content_and_is_stable(tmp_path):
    a = make_dataset(tmp_path / "a")
    b = make_dataset(tmp_path / "b")
    assert replay_drop.dataset_hash(a) == replay_drop.dataset_hash(b)
    (a / "notes.txt").write_text("x")
    (b / "other.txt").write_text("x")
    assert replay_drop.dataset_hash(a) != replay_drop.dataset_hash(b)  # same content, another name
    (b / "other.txt").rename(b / "notes.txt")
    assert replay_drop.dataset_hash(a) == replay_drop.dataset_hash(b)
    name = sorted(os.listdir(b / "points"))[3]
    (b / "points" / name).write_bytes(cloud(int(name[:-4]), 99))
    assert replay_drop.dataset_hash(a) != replay_drop.dataset_hash(b)


def test_a_derived_dataset_can_be_derived_again(src, tmp_path):
    assert run(src, tmp_path / "o1", "--drop-frames", "0:2") == 0
    assert run(tmp_path / "o1", tmp_path / "o2", "--keep-every", "2") == 0
    rec = meta_of(tmp_path / "o2")["drop"]
    assert rec["previous"]["frames"]["removed"] == 2
    assert rec["frames"]["source"] == NUM_FRAMES - 2
    assert rec["dataset_start_ns"] == BASE + 2 * FRAME_PERIOD


# ---- errors ----


@pytest.mark.parametrize(
    "options",
    [
        ["--drop-imu", "1"],
        ["--drop-imu", "1:0"],
        ["--drop-imu=-1:1"],
        ["--drop-imu", "1:-1"],
        ["--drop-imu", "a:1"],
        ["--drop-imu", "nan:1"],
        ["--drop-imu", "inf:1"],
        ["--drop-imu", "1:1e-12"],
        ["--drop-imu", "50:1"],  # past the end
        ["--drop-imu=-0.4:0.3"],  # negative start
        ["--drop-frames", "1"],
        ["--drop-frames", "1:0"],
        ["--drop-frames", "1:-2"],
        ["--drop-frames", "1:1.5"],
        ["--drop-frames=-1:2"],
        ["--drop-frames", "50:1"],
        ["--drop-frames", "2.5:10"],
        ["--keep-every", "0"],
        ["--keep-every", "-2"],
        ["--drop-random", "0.5"],
        ["--seed", "3"],
        ["--drop-random", "1", "--seed", "1"],
        ["--drop-random", "-0.1", "--seed", "1"],
        ["--drop-random", "nan", "--seed", "1"],
    ],
)
def test_bad_arguments_fail_without_output(src, tmp_path, options, capsys):
    out = tmp_path / "o"
    code = run(src, out, *options)
    assert code == 2, options
    assert not out.exists() and not os.path.lexists(str(out) + ".partial")


def test_window_between_samples_removes_nothing_and_fails(src, tmp_path, capsys):
    assert run(src, tmp_path / "o", "--drop-imu", "0.0001:0.001") == 2
    assert "no IMU sample" in capsys.readouterr().err


def test_error_messages_name_the_problem(src, tmp_path, capsys):
    assert run(src, tmp_path / "o", "--drop-frames", "2.5:10") == 2
    assert "run past the last frame" in capsys.readouterr().err
    assert run(src, tmp_path / "o", "--drop-random", "0.5") == 2
    assert "needs --seed" in capsys.readouterr().err


def test_every_frame_dropped_is_an_error(src, tmp_path, capsys):
    assert run(src, tmp_path / "o", "--drop-frames", "0:30") == 2
    assert "no frame would be left" in capsys.readouterr().err
    assert not (tmp_path / "o").exists()


def test_existing_output_is_not_touched(src, tmp_path, capsys):
    out = tmp_path / "o"
    out.mkdir()
    (out / "keep.txt").write_text("x")
    assert run(src, out, "--keep-every", "2") == 2
    assert "already exists" in capsys.readouterr().err
    assert os.listdir(out) == ["keep.txt"]
    file_out = tmp_path / "f"
    file_out.write_text("x")
    assert run(src, file_out) == 2
    link = tmp_path / "link"
    os.symlink(tmp_path / "nowhere", link)
    assert run(src, link) == 2


def test_output_inside_the_source_is_refused(src, tmp_path, capsys):
    assert run(src, src / "derived") == 2
    assert "inside the source" in capsys.readouterr().err
    assert not (src / "derived").exists()
    assert run(src, src / "points" / "x") == 2
    # through a symlink to the source
    alias = tmp_path / "alias"
    os.symlink(src, alias)
    assert run(src, alias / "derived") == 2
    assert run(alias, src / "d2") == 2
    assert not (src / "d2").exists() and not (src / "derived").exists()
    # the source itself as output
    assert run(src, src) == 2


def test_output_beside_the_source_with_a_shared_prefix_is_allowed(src, tmp_path):
    assert run(src, tmp_path / "src2") == 0


def test_output_parent_must_exist(src, tmp_path):
    assert run(src, tmp_path / "no" / "such" / "o") == 2


def test_stale_partial_directory_is_refused_and_kept(src, tmp_path):
    (tmp_path / "o.partial").mkdir()
    assert run(src, tmp_path / "o") == 2
    assert (tmp_path / "o.partial").is_dir()


def test_invalid_sources(tmp_path):
    assert run(tmp_path / "missing", tmp_path / "o") == 2
    bad = make_dataset(tmp_path / "bad")
    (bad / "imu.csv").write_text("wrong header\n1,2\n")
    assert run(bad, tmp_path / "o") == 2
    bad2 = make_dataset(tmp_path / "bad2")
    (bad2 / "points" / "notastamp.bin").write_bytes(b"x")
    assert run(bad2, tmp_path / "o") == 2
    bad3 = make_dataset(tmp_path / "bad3")
    (bad3 / "meta.json").write_text("{}")
    assert run(bad3, tmp_path / "o") == 2


def test_the_selection_is_what_the_counts_say(src, tmp_path):
    # The counts are computed from the files and must equal the arithmetic expectation; this and the window tests
    # fail for a tool that keeps rows it should drop or closes the IMU window at both ends (docs/progress entry).
    out = tmp_path / "o"
    assert run(src, out, "--drop-imu", "1:0.1", "--drop-frames", "1:5") == 0
    assert len(imu_stamps(out)) == NUM_IMU - 10
    assert len(frame_stamps(out)) == NUM_FRAMES - 5
    assert len(os.listdir(out / "points")) == meta_of(out)["num_frames"]


def test_fewer_than_two_imu_samples_left_is_an_error(tmp_path, capsys):
    src = make_dataset(tmp_path / "src")
    rows = (src / "imu.csv").read_text().splitlines()[:1] + [f"{BASE + k},0,0,9.81,0,0,0" for k in range(3)]
    (src / "imu.csv").write_text("\n".join(rows) + "\n")
    meta = meta_of(src)
    meta["num_imu"] = 3
    (src / "meta.json").write_text(json.dumps(meta))
    assert run(src, tmp_path / "ok", "--drop-imu", "0:0.000000001") == 0
    assert replay_drop.main([str(src), "--out", str(tmp_path / "o"), "--drop-imu", "0:0.000000002"]) == 2
    assert "fewer than 2 IMU samples" in capsys.readouterr().err


def test_subdirectories_are_copied(tmp_path):
    src = make_dataset(tmp_path / "src")
    (src / "extra" / "deep").mkdir(parents=True)
    (src / "extra" / "deep" / "a.txt").write_text("a")
    assert run(src, tmp_path / "o", "--keep-every", "2") == 0
    assert (tmp_path / "o" / "extra" / "deep" / "a.txt").read_text() == "a"


def test_symlinked_frames_are_linked_by_target_and_hashed(tmp_path):
    src = make_dataset(tmp_path / "src")
    real = tmp_path / "real_points"
    os.rename(src / "points", real)
    os.symlink(real, src / "points")  # a symlinked points/
    before = replay_drop.dataset_hash(src)
    name = sorted(os.listdir(real))[0]
    (real / name).write_bytes(cloud(int(name[:-4]), 77))
    assert replay_drop.dataset_hash(src) != before  # the hash follows the link
    # relative symlinked frames in a real points/
    src2 = make_dataset(tmp_path / "src2")
    store = src2 / "store"
    store.mkdir()
    for name in os.listdir(src2 / "points"):
        os.rename(src2 / "points" / name, store / name)
        os.symlink(os.path.join("..", "store", name), src2 / "points" / name)
    out = tmp_path / "o"
    assert run(src2, out, "--drop-frames", "0:1") == 0
    for name in os.listdir(out / "points"):
        assert (out / "points" / name).read_bytes() == (store / name).read_bytes()  # not dangling
        assert not os.path.islink(out / "points" / name)


def test_source_checks_like_the_reader(tmp_path, capsys):
    def fresh(name):
        return make_dataset(tmp_path / name)

    bad = fresh("count_frames")
    meta = meta_of(bad)
    meta["num_frames"] = NUM_FRAMES + 5
    (bad / "meta.json").write_text(json.dumps(meta))
    assert run(bad, tmp_path / "o1") == 2
    assert "num_frames" in capsys.readouterr().err

    bad = fresh("count_imu")
    meta = meta_of(bad)
    meta["num_imu"] = 1
    (bad / "meta.json").write_text(json.dumps(meta))
    assert run(bad, tmp_path / "o2") == 2

    for value in (7, 1.0, True, "1"):
        bad = fresh(f"version_{value!r}")
        meta = meta_of(bad)
        meta["version"] = value
        (bad / "meta.json").write_text(json.dumps(meta))
        assert run(bad, tmp_path / f"v{value!r}") == 2, value

    bad = fresh("order")
    lines = (bad / "imu.csv").read_text().splitlines()
    lines[5], lines[6] = lines[6], lines[5]
    (bad / "imu.csv").write_text("\n".join(lines) + "\n")
    assert run(bad, tmp_path / "o3") == 2
    assert "not strictly increasing" in capsys.readouterr().err

    bad = fresh("trunc")
    name = sorted(os.listdir(bad / "points"))[4]
    (bad / "points" / name).write_bytes((bad / "points" / name).read_bytes()[:-3])
    assert run(bad, tmp_path / "o4") == 2

    bad = fresh("stampname")
    name = sorted(os.listdir(bad / "points"))[4]
    (bad / "points" / name).write_bytes(cloud(123))
    assert run(bad, tmp_path / "o5") == 2


def test_wheel_file_without_a_count_is_accepted(tmp_path):
    src = make_dataset(tmp_path / "src")
    (src / "wheel_odom.csv").write_text("stamp_ns,vx,vy,vz,wx,wy,wz\n1,0,0,0,0,0,0\n")
    assert run(src, tmp_path / "o") == 0


def test_wheel_count_mismatch_is_refused(tmp_path):
    src = make_dataset(tmp_path / "src", wheel=True)
    meta = meta_of(src)
    meta["num_wheel_odom"] = 5
    (src / "meta.json").write_text(json.dumps(meta))
    assert run(src, tmp_path / "o") == 2


@pytest.mark.parametrize(
    "options",
    [
        ["--drop-imu", "1e999999:1"],
        ["--drop-frames", "1e400:1"],
        ["--drop-frames", "1:" + "9" * 5000],
        ["--drop-imu", "1:" + "9" * 40],
        ["--drop-imu", "1.0000000000000000000000000001:1"],
        ["--drop-imu", "1e-400:1"],
        ["--drop-random", "0.5", "--seed", "-5"],
    ],
)
def test_huge_or_odd_numbers_exit_2_without_traceback(src, tmp_path, options):
    assert run(src, tmp_path / "o", *options) == 2
    assert not (tmp_path / "o").exists() and not os.path.lexists(str(tmp_path / "o") + ".partial")


def test_odd_sources_exit_2_without_traceback(tmp_path, capsys):
    bad = make_dataset(tmp_path / "bad")
    lines = (bad / "imu.csv").read_text().splitlines()
    lines[3] = "--5,0,0,0,0,0,0"
    (bad / "imu.csv").write_text("\n".join(lines) + "\n")
    assert run(bad, tmp_path / "o1") == 2

    bad = make_dataset(tmp_path / "bad2")
    name = sorted(os.listdir(bad / "points"))[0]
    os.remove(bad / "points" / name)
    os.symlink(tmp_path / "nowhere", bad / "points" / name)
    assert run(bad, tmp_path / "o2") == 2

    bad = make_dataset(tmp_path / "bad3")
    name = sorted(os.listdir(bad / "points"))[0]
    os.remove(bad / "points" / name)
    os.mkdir(bad / "points" / name)
    assert run(bad, tmp_path / "o3") == 2
    assert "Traceback" not in capsys.readouterr().err


@pytest.mark.skipif(os.geteuid() == 0, reason="root ignores permissions")
def test_unwritable_parent_exits_2(src, tmp_path):
    parent = tmp_path / "ro"
    parent.mkdir()
    parent.chmod(0o500)
    try:
        assert run(src, parent / "o") == 2
    finally:
        parent.chmod(0o700)


def test_random_that_removes_nothing_is_an_error_unless_p_is_zero(src, tmp_path, capsys):
    assert run(src, tmp_path / "o", "--drop-random", "1e-9", "--seed", "1") == 2
    assert "nothing is removed" in capsys.readouterr().err
    assert not (tmp_path / "o").exists()
    assert run(src, tmp_path / "z", "--drop-random", "0", "--seed", "1") == 0


def test_inside_compares_identity_not_only_names(src, tmp_path):
    # the ancestor identity is what catches a case-insensitive spelling of the source; a symlink alias stands in for it
    alias = tmp_path / "alias"
    os.symlink(src, alias)
    assert replay_drop.inside(str(alias / "derived"), str(src))
    assert not replay_drop.inside(str(tmp_path / "other" / "derived"), str(src))


def test_sigterm_removes_the_partial_directory(src, tmp_path, monkeypatch):
    import signal

    def killed(*args):
        os.kill(os.getpid(), signal.SIGTERM)

    monkeypatch.setattr(replay_drop, "link_or_copy", killed)
    with pytest.raises(SystemExit):
        run(src, tmp_path / "o", "--drop-frames", "0:1")
    assert not (tmp_path / "o").exists() and not os.path.lexists(str(tmp_path / "o") + ".partial")


def header_variant(**changes):
    fields = {"magic": b"GLRP", "version": 1, "stamp": None, "num_points": 1, "flags": 3, "point_step": 20, "reserved": 0}
    fields.update(changes)
    return fields


@pytest.mark.parametrize(
    "changes",
    [
        {"magic": b"XLRP"},
        {"version": 2},
        {"num_points": 0},
        {"flags": 4},
        {"point_step": 16},
        {"reserved": 1},
    ],
)
def test_each_frame_header_check_fires_alone(tmp_path, changes):
    src = make_dataset(tmp_path / "src")
    name = sorted(os.listdir(src / "points"))[3]
    f = header_variant(**changes)
    stamp = int(name[:-4])
    body = bytes(20 * max(f["num_points"], 1))
    size_ok = f["num_points"] == 1
    data = struct.pack("<4sIqIIII", f["magic"], f["version"], stamp, f["num_points"], f["flags"], f["point_step"], f["reserved"])
    (src / "points" / name).write_bytes(data + (body[:20] if size_ok else b""))
    assert run(src, tmp_path / "o") == 2
    assert not (tmp_path / "o").exists()


def test_frame_name_with_a_stamp_beyond_int64_is_refused(tmp_path):
    src = make_dataset(tmp_path / "src")
    (src / "points" / ("9" * 19 + ".bin")).write_bytes(cloud(1))
    assert run(src, tmp_path / "o") == 2


def rewrite_imu(root, edit):
    lines = (root / "imu.csv").read_text().splitlines()
    edit(lines)
    (root / "imu.csv").write_text("\n".join(lines) + "\n")


@pytest.mark.parametrize(
    "edit",
    [
        lambda lines: lines.__setitem__(4, "1,2,3"),  # 3 columns
        lambda lines: lines.__setitem__(4, lines[4] + ",1"),  # 8 columns
        lambda lines: lines.__setitem__(5, lines[4]),  # duplicate stamp: <= and not <
        lambda lines: lines.__setitem__(4, lines[4].split(",")[0] + ",nan,0,0,0,0,0"),
        lambda lines: lines.__setitem__(4, lines[4].split(",")[0] + ",inf,0,0,0,0,0"),
        lambda lines: lines.__setitem__(4, lines[4].split(",")[0] + ",1e999,0,0,0,0,0"),
        lambda lines: lines.__setitem__(4, lines[4].split(",")[0] + ",0x10,0,0,0,0,0"),
        lambda lines: lines.__setitem__(4, lines[4].split(",")[0] + ", 1,0,0,0,0,0"),
        lambda lines: lines.__setitem__(4, lines[4].split(",")[0] + ",,0,0,0,0,0"),
        lambda lines: lines.__setitem__(-1, "9223372036854775808,0,0,0,0,0,0"),  # int64 + 1, increasing
        lambda lines: lines.__setitem__(-1, "9" * 5000 + ",0,0,0,0,0,0"),
    ],
)
def test_imu_rows_the_reader_rejects_are_refused(tmp_path, edit):
    src = make_dataset(tmp_path / "src")
    rewrite_imu(src, edit)
    assert run(src, tmp_path / "o") == 2
    assert not (tmp_path / "o").exists()


def test_a_bad_row_inside_a_dropped_window_is_still_refused(tmp_path):
    src = make_dataset(tmp_path / "src")
    rewrite_imu(src, lambda lines: lines.__setitem__(60, f"{BASE + 100_000_000},nan,0,0,0,0,0"))
    assert run(src, tmp_path / "o", "--drop-imu", "0:0.5") == 2


@pytest.mark.parametrize(
    "edit",
    [
        lambda m: m.pop("per_point_time"),
        lambda m: m.__setitem__("per_point_time", 1),
        lambda m: m.__setitem__("stamp_definition", "last_point"),
        lambda m: m.pop("stamp_definition"),
        lambda m: m.__setitem__("conversion", [1]),
        lambda m: m.__setitem__("num_wheel_odom", 0),  # a count without a file
    ],
)
def test_meta_fields_the_reader_requires(tmp_path, edit):
    src = make_dataset(tmp_path / "src")
    meta = meta_of(src)
    edit(meta)
    (src / "meta.json").write_text(json.dumps(meta))
    assert run(src, tmp_path / "o") == 2


def test_deeply_nested_meta_is_an_error_not_a_traceback(tmp_path):
    src = make_dataset(tmp_path / "src")
    (src / "meta.json").write_text("[" * 100000 + "]" * 100000)
    assert run(src, tmp_path / "o") == 2


def test_wheel_file_rows_are_checked_like_imu_rows(tmp_path):
    src = make_dataset(tmp_path / "src")
    (src / "wheel_odom.csv").write_text("stamp_ns,vx,vy,vz,wx,wy,wz\n2,0,0,0,0,0,0\n1,0,0,0,0,0,0\n")
    assert run(src, tmp_path / "o") == 2


def test_the_sigterm_handler_is_restored(src, tmp_path):
    import signal

    before = signal.getsignal(signal.SIGTERM)
    assert run(src, tmp_path / "o", "--keep-every", "2") == 0
    assert signal.getsignal(signal.SIGTERM) == before
    assert run(src, tmp_path / "o2", "--drop-imu", "99:1") == 2
    assert signal.getsignal(signal.SIGTERM) == before


def test_the_script_is_executable():
    assert os.access(os.path.join(os.path.dirname(__file__), "..", "replay_drop.py"), os.X_OK)


def test_unusual_but_valid_values_are_accepted(src, tmp_path):
    lines = (src / "imu.csv").read_text().splitlines()
    for i, value in enumerate(("1e-05", "2E+3", "+1", "-0", "-2.5e-03", ".5", "1."), start=1):
        cells = lines[i].split(",")
        lines[i] = ",".join([cells[0], value, *cells[2:6], value])
    (src / "imu.csv").write_text("\n".join(lines) + "\n")
    assert run(src, tmp_path / "o") == 0
    assert (tmp_path / "o" / "imu.csv").read_bytes() == (src / "imu.csv").read_bytes()


@pytest.mark.parametrize("column", range(1, 7))
def test_a_nan_in_any_value_column_is_an_error(src, tmp_path, column):
    lines = (src / "imu.csv").read_text().splitlines()
    cells = lines[5].split(",")
    cells[column] = "nan"
    lines[5] = ",".join(cells)
    (src / "imu.csv").write_text("\n".join(lines) + "\n")
    assert run(src, tmp_path / "o") == 2
    assert not (tmp_path / "o").exists()
