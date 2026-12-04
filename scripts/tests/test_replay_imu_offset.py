"""Tests for scripts/replay_imu_offset.py: the offset per channel, the files of the output, meta, and errors."""
import importlib.util
import json
import os
import sys

import pytest

HERE = os.path.dirname(__file__)
sys.path.insert(0, os.path.join(HERE, ".."))
import replay_drop  # noqa: E402
import replay_imu_offset  # noqa: E402

# The synthetic dataset of the replay_drop tests (30 frames, 400 IMU samples at 100 Hz)
_spec = importlib.util.spec_from_file_location("test_replay_drop", os.path.join(HERE, "test_replay_drop.py"))
drop_tests = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(drop_tests)

CHANNELS = ["acc_x", "acc_y", "acc_z", "gyro_x", "gyro_y", "gyro_z"]


@pytest.fixture
def src(tmp_path):
    return drop_tests.make_dataset(tmp_path / "src", wheel=True)


def run(src, out, *offsets):
    argv = [str(src), "--out", str(out)]
    for text in offsets:
        argv += ["--offset", text]
    return replay_imu_offset.main(argv)


def imu_rows(root):
    return [line.split(",") for line in (root / "imu.csv").read_text().splitlines()[1:]]


def test_adds_the_offset_to_the_named_channels_only(src, tmp_path):
    out = tmp_path / "out"
    assert run(src, out, "acc_y=0.2", "gyro_z=-0.01") == 0
    before, after = imu_rows(src), imu_rows(out)
    assert len(after) == len(before) == drop_tests.NUM_IMU
    for old, new in zip(before, after):
        assert new[0] == old[0]  # stamps keep their text
        for k, name in enumerate(CHANNELS, start=1):
            if name == "acc_y":
                assert float(new[k]) == float(old[k]) + 0.2
            elif name == "gyro_z":
                assert float(new[k]) == float(old[k]) - 0.01
            else:
                assert new[k] == old[k]  # untouched columns keep their text
    assert (out / "imu.csv").read_text().splitlines()[0] == drop_tests.IMU_HEADER


@pytest.mark.parametrize("name", CHANNELS)
def test_each_channel_maps_to_its_column(src, tmp_path, name):
    out = tmp_path / name
    assert run(src, out, f"{name}=1.5") == 0
    k = CHANNELS.index(name) + 1
    for old, new in zip(imu_rows(src), imu_rows(out)):
        assert float(new[k]) - float(old[k]) == pytest.approx(1.5, abs=1e-12)
        assert [f for j, f in enumerate(new) if j != k] == [f for j, f in enumerate(old) if j != k]


def test_other_files_are_kept_and_meta_records_the_offset(src, tmp_path):
    out = tmp_path / "out"
    source_hash = replay_drop.dataset_hash(src)
    assert run(src, out, "acc_x=0.2") == 0
    assert replay_drop.dataset_hash(src) == source_hash  # the source is not modified
    assert sorted(os.listdir(out / "points")) == sorted(os.listdir(src / "points"))
    for name in sorted(os.listdir(src / "points")):
        assert (out / "points" / name).read_bytes() == (src / "points" / name).read_bytes()
    for name in ("traj_gt.txt", "wheel_odom.csv"):
        assert (out / name).read_bytes() == (src / name).read_bytes()
    meta_src = json.loads((src / "meta.json").read_text())
    meta = json.loads((out / "meta.json").read_text())
    record = meta.pop("imu_offset")
    assert meta == meta_src  # counts and the rest unchanged
    assert record["source_sha256"] == source_hash
    assert record["offset"] == {"acc_x": 0.2, "acc_y": 0.0, "acc_z": 0.0, "gyro_x": 0.0, "gyro_y": 0.0, "gyro_z": 0.0}
    assert record["units"] == {"acc": "m/s^2", "gyro": "rad/s"}
    assert record["num_imu"] == drop_tests.NUM_IMU
    assert "previous" not in record


def test_output_passes_the_checks_and_chains(src, tmp_path):
    first, second = tmp_path / "first", tmp_path / "second"
    assert run(src, first, "gyro_x=0.5") == 0
    assert run(first, second, "gyro_x=0.25") == 0  # the output is a valid source again
    for old, new in zip(imu_rows(src), imu_rows(second)):
        assert float(new[4]) == pytest.approx(float(old[4]) + 0.75, abs=1e-12)
    record = json.loads((second / "meta.json").read_text())["imu_offset"]
    assert record["offset"]["gyro_x"] == 0.25
    assert record["previous"]["offset"]["gyro_x"] == 0.5
    # replay_drop reads it too
    assert replay_drop.main([str(second), "--out", str(tmp_path / "dropped"), "--keep-every", "2"]) == 0


def test_crlf_lines_keep_their_ending(src, tmp_path):
    text = (src / "imu.csv").read_text()
    (src / "imu.csv").write_bytes(text.replace("\n", "\r\n").encode())
    out = tmp_path / "out"
    assert run(src, out, "acc_z=-9.81") == 0
    lines = (out / "imu.csv").read_bytes().split(b"\r\n")
    assert len(lines) == drop_tests.NUM_IMU + 2 and lines[-1] == b""
    assert float(lines[1].split(b",")[3]) == pytest.approx(0.0, abs=1e-12)  # 9.81 - 9.81


@pytest.mark.parametrize(
    "offsets, message",
    [
        ((), "at least one --offset"),
        (("acc_w=1",), "CHANNEL one of"),
        (("acc_x",), "CHANNEL one of"),
        (("acc_x=1", "acc_x=2"), "given twice"),
        (("acc_x=abc",), "not a number"),
        (("acc_x=0",), "finite and not 0"),
        (("gyro_y=nan",), "finite and not 0"),
        (("gyro_y=inf",), "finite and not 0"),
    ],
)
def test_errors(src, tmp_path, capsys, offsets, message):
    out = tmp_path / "out"
    assert run(src, out, *offsets) == 2
    assert message in capsys.readouterr().err
    assert not out.exists() and not (tmp_path / "out.partial").exists()


def test_a_sum_that_overflows_is_an_error(src, tmp_path, capsys):
    rows = (src / "imu.csv").read_text().splitlines()
    fields = rows[5].split(",")
    fields[1] = "1.7e308"
    rows[5] = ",".join(fields)
    (src / "imu.csv").write_text("\n".join(rows) + "\n")
    assert run(src, tmp_path / "out", "acc_x=1e308") == 2
    assert "imu.csv:6: acc_x plus the offset is not finite" in capsys.readouterr().err
    assert not (tmp_path / "out").exists()


def test_rejects_a_bad_source_and_existing_or_inner_outputs(src, tmp_path, capsys):
    out = tmp_path / "out"
    out.mkdir()
    assert run(src, out, "acc_x=1") == 2
    assert "already exists" in capsys.readouterr().err
    assert run(src, src / "inner", "acc_x=1") == 2
    assert "inside the source" in capsys.readouterr().err
    meta = json.loads((src / "meta.json").read_text())
    meta["num_imu"] += 1
    (src / "meta.json").write_text(json.dumps(meta))
    assert run(src, tmp_path / "other", "acc_x=1") == 2
    assert "num_imu" in capsys.readouterr().err
    assert not (tmp_path / "other").exists()


def test_point_files_are_hard_links_of_the_source(src, tmp_path):
    out = tmp_path / "out"
    assert run(src, out, "acc_x=0.2") == 0
    for name in os.listdir(src / "points"):
        assert os.path.samefile(out / "points" / name, src / "points" / name)
    for name in ("traj_gt.txt", "wheel_odom.csv", "imu.csv", "meta.json"):
        assert not os.path.samefile(out / name, src / name)


def test_offsetting_a_dropped_dataset_keeps_its_drop_record(src, tmp_path):
    dropped, out = tmp_path / "dropped", tmp_path / "out"
    assert replay_drop.main([str(src), "--out", str(dropped), "--keep-every", "2"]) == 0
    assert run(dropped, out, "gyro_z=0.01") == 0
    meta_dropped = json.loads((dropped / "meta.json").read_text())
    meta = json.loads((out / "meta.json").read_text())
    assert "drop" in meta_dropped
    assert meta["drop"] == meta_dropped["drop"]
    assert meta["num_frames"] == meta_dropped["num_frames"] and meta["num_imu"] == meta_dropped["num_imu"]
    assert meta["imu_offset"]["source_sha256"] == replay_drop.dataset_hash(dropped)
    assert "previous" not in meta["imu_offset"]
