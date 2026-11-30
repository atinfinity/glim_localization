import json
import os
import struct
import sys

import numpy as np
import pytest
from scipy.spatial.transform import Rotation, Slerp

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import odyssey_align  # noqa: E402
import odyssey_to_replay  # noqa: E402

BIN_HEADER = struct.Struct("<4sIqIIII")
T0 = 1_749_568_069_000_018_432  # a real Odyssey stamp: beyond float64's integer precision
LAT0, LON0, ALT0 = 51.5413, 9.9158, 160.0


def ecef_to_geodetic(xyz):
    """Inverse of geodetic_to_ecef by fixed-point iteration (test helper)."""
    a, f = odyssey_to_replay.WGS84_A, odyssey_to_replay.WGS84_F
    e2 = f * (2 - f)
    x, y, z = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    lon = np.arctan2(y, x)
    p = np.hypot(x, y)
    lat = np.arctan2(z, p * (1 - e2))
    for _ in range(10):
        n = a / np.sqrt(1 - e2 * np.sin(lat) ** 2)
        alt = p / np.cos(lat) - n
        lat = np.arctan2(z, p * (1 - e2 * n / (n + alt)))
    return np.degrees(lat), np.degrees(lon), alt


def trajectory(num, yaw_total=4.0, wobble=0.04):
    """GT poses (num x 4 x 4) along a 60 m curve, the first one the identity, with some roll and pitch.

    The curvature changes along the path: on a circular arc a forward lever arm could not be told from a rotation.
    """
    s = np.linspace(0.0, 1.0, num)
    yaw = yaw_total * s**2
    rot = Rotation.from_euler("zyx", np.stack([yaw, wobble * np.sin(20 * s), wobble * np.cos(17 * s) - wobble], axis=1))
    rot = rot[0].inv() * rot
    poses = np.tile(np.eye(4), (num, 1, 1))
    poses[:, 0:3, 0:3] = rot.as_matrix()
    step = 60.0 / max(num - 1, 1)
    poses[1:, 0, 3] = np.cumsum(step * np.cos(yaw[:-1]))
    poses[1:, 1, 3] = np.cumsum(step * np.sin(yaw[:-1]))
    poses[:, 2, 3] = 0.5 * s
    return poses


def frame_in_ecef(heading_deg, offset_enu):
    """T_ecef_gt for a GT frame at ENU offset from (LAT0, LON0, ALT0), rotated by a heading."""
    lat, lon = np.radians(LAT0), np.radians(LON0)
    r_ecef_enu = np.array(
        [
            [-np.sin(lon), -np.sin(lat) * np.cos(lon), np.cos(lat) * np.cos(lon)],
            [np.cos(lon), -np.sin(lat) * np.sin(lon), np.cos(lat) * np.sin(lon)],
            [0.0, np.cos(lat), np.sin(lat)],
        ]
    )
    origin = odyssey_to_replay.geodetic_to_ecef(np.array([LAT0]), np.array([LON0]), np.array([ALT0]))[0]
    transform = np.eye(4)
    transform[0:3, 0:3] = r_ecef_enu @ Rotation.from_euler("z", heading_deg, degrees=True).as_matrix()
    transform[0:3, 3] = origin + r_ecef_enu @ np.asarray(offset_enu, dtype=float)
    return transform


def write_sequence(root, name, num_frames=4, poses=None, t_ecef_gt=None, acc_norm=9.81, published=None, stamp0=T0):
    """A sequence whose reference system (navsatfix + orientation) follows T_ecef_gt @ poses at 200 Hz."""
    seq = root / name
    for sub in ("ouster", "m300", "metadata", "refsys"):
        (seq / sub).mkdir(parents=True)
    stamps = [stamp0 + k * 100_000_000 + (k % 2) * 117 for k in range(num_frames)]
    (seq / "metadata" / "lidar_timestamps.txt").write_text("".join(f"{s}\n" for s in stamps))
    rng = np.random.default_rng(1)
    for k, stamp in enumerate(stamps):
        pts = np.zeros((40, 6), dtype="<f4")
        pts[:, 0:3] = rng.uniform(-20, 20, size=(40, 3))
        pts[:, 3] = 2_000 + k + np.clip(np.arange(40) - 4, 0, None) * 2_500_000  # ns since the sweep start
        pts[:, 4] = np.arange(40)  # reflectivity
        pts[:, 5] = 1000  # near_ir
        pts[0:3, 0:3] = np.nan  # no return
        pts[3, 0:3] = 0.0  # zero point
        pts.tofile(seq / "ouster" / f"{stamp}.bin")

    imu_t = stamp0 - 50_000_000 + np.arange(int(0.1 * num_frames * 300) + 40) * 3_333_333
    rows = []
    for t in imu_t:
        vals = [0.0, 0.0, 0.0, 1.0, 1e-4, 1e-4, 1e-4, 0.01, -0.02, 0.3, 1e-5, 1e-5, 1e-5, 0.1, 0.2, acc_norm, 1e-3, 1e-3, 1e-3]
        rows.append(f"{t} " + " ".join(f"{v:.9g}" for v in vals))
    (seq / "m300" / "imu.txt").write_text("\n".join(rows) + "\n")

    if poses is None:
        poses = trajectory(num_frames)
    if published is not None:
        kitti = published[:, 0:3, :].reshape(len(published), 12)
        (seq / "refsys" / "lidar_poses_ref.txt").write_text("".join(" ".join(f"{v:.12e}" for v in row) + "\n" for row in kitti))
    if t_ecef_gt is None:
        t_ecef_gt = frame_in_ecef(30.0, (5.0, -3.0, 1.0))
    # Reference at 200 Hz: the GT path in ECEF (positions and orientation interpolated)
    nav_t = np.arange(stamps[0] - 10_000_000, stamps[-1] + 10_000_000, 5_000_000, dtype=np.int64)
    gt_s = np.array([(s - stamps[0]) for s in stamps], dtype=np.float64)
    x = (nav_t - stamps[0]).astype(np.float64)
    local = np.stack([np.interp(x, gt_s, poses[:, k, 3]) for k in range(3)], axis=1)
    ecef = local @ t_ecef_gt[0:3, 0:3].T + t_ecef_gt[0:3, 3]
    lat, lon, alt = ecef_to_geodetic(ecef)
    rots = Slerp(gt_s, Rotation.from_matrix(poses[:, 0:3, 0:3]))(np.clip(x, gt_s[0], gt_s[-1]))
    nav = "".join(f"{t} {la:.12f} {lo:.12f} {al:.6f} 0.0001 0.0001 0.0004\n" for t, la, lo, al in zip(nav_t, lat, lon, alt))
    (seq / "refsys" / "navsatfix.txt").write_text(nav)
    imu_rows = []
    for t, la, lo, rot in zip(nav_t, lat, lon, rots):
        q = Rotation.from_matrix(odyssey_to_replay.ecef_to_enu_rotation(la, lo) @ t_ecef_gt[0:3, 0:3] @ rot.as_matrix()).as_quat()
        vals = [*q, *[1e-9] * 3, *[0.0] * 3, *[1e-9] * 3, 0.0, 0.0, 9.8, *[1e-9] * 3]
        imu_rows.append(f"{t} " + " ".join(f"{v:.15g}" for v in vals))
    (seq / "refsys" / "imu.txt").write_text("\n".join(imu_rows) + "\n")
    return seq, stamps, poses, t_ecef_gt


def expected_gt(out, t_ecef_gt, poses):
    """The GT in the dataset's frame (ENU at the first reference fix)."""
    geo = json.loads((out / "geo.json").read_text())
    return np.linalg.inv(np.array(geo["T_ecef_gt"])) @ t_ecef_gt @ poses


def read_bin(path):
    raw = open(path, "rb").read()
    magic, version, stamp, n, flags, step, _ = BIN_HEADER.unpack_from(raw)
    body = np.frombuffer(raw[BIN_HEADER.size :], dtype="<f4").reshape(n, 5)
    return magic, version, stamp, flags, step, body


def test_converts_points_imu_and_gt(tmp_path):
    seq, stamps, poses, t_ecef_gt = write_sequence(tmp_path, "Seq1")
    out = tmp_path / "out"
    assert odyssey_to_replay.main([str(seq), "--out", str(out)]) == 0

    meta = json.loads((out / "meta.json").read_text())
    assert meta["format"] == "glim_localization_replay" and meta["version"] == 1 and meta["per_point_time"] is True
    assert meta["num_frames"] == 4
    assert meta["conversion"]["excluded"]["points_dropped"] == 4 * 4

    names = sorted(os.listdir(out / "points"))
    assert len(names) == 4
    for k, name in enumerate(names):
        expected_stamp = stamps[k] + 2_000 + k  # the first valid point (index 4) is not the first one in the file
        magic, version, stamp, flags, step, body = read_bin(out / "points" / name)
        assert name == f"{expected_stamp:019d}.bin" and stamp == expected_stamp
        assert (magic, version, flags, step) == (b"GLRP", 1, 3, 20)
        assert body.shape == (36, 5)
        assert body[0, 3] == 0.0 and 0.0 < body[-1, 3] < 0.1
        np.testing.assert_allclose(body[:, 3], np.arange(36) * 2.5e-3, rtol=1e-6)
        np.testing.assert_array_equal(body[:, 4], np.arange(4, 40))

    lines = (out / "imu.csv").read_text().splitlines()
    assert lines[0] == "stamp_ns,acc_x,acc_y,acc_z,gyro_x,gyro_y,gyro_z"
    first = lines[1].split(",")
    assert int(first[0]) == T0 - 50_000_000
    np.testing.assert_allclose([float(v) for v in first[1:]], [0.1, 0.2, 9.81, 0.01, -0.02, 0.3])

    gt = np.loadtxt(out / "traj_gt.txt")
    assert gt.shape == (4, 8)
    np.testing.assert_allclose(gt[:, 0], np.array(stamps) * 1e-9, atol=1e-6)
    expected = expected_gt(out, t_ecef_gt, poses)
    np.testing.assert_allclose(gt[:, 1:4], expected[:, 0:3, 3], atol=1e-3)  # linear interpolation at 200 Hz
    np.testing.assert_allclose(Rotation.from_quat(gt[:, 4:8]).as_matrix(), expected[:, 0:3, 0:3], atol=1e-4)
    # The stamps keep every nanosecond in the text
    assert (out / "traj_gt.txt").read_text().split()[0] == f"{stamps[0] // 10**9}.{stamps[0] % 10**9:09d}"


def test_gt_with_extrinsic(tmp_path):
    seq, _, poses, t_ecef_gt = write_sequence(tmp_path, "Seq1")
    out = tmp_path / "out"
    assert odyssey_to_replay.main([str(seq), "--out", str(out), "--t-lidar-imu", "0.1", "0", "0", "0", "0", "0.7071067811865476", "0.7071067811865476"]) == 0
    gt = np.loadtxt(out / "traj_gt.txt")
    t_lidar_imu = np.eye(4)
    t_lidar_imu[0:3, 0:3] = Rotation.from_euler("z", 90, degrees=True).as_matrix()
    t_lidar_imu[0, 3] = 0.1
    expected = expected_gt(out, t_ecef_gt, poses) @ t_lidar_imu
    np.testing.assert_allclose(gt[:, 1:4], expected[:, 0:3, 3], atol=1e-3)


def test_published_gt_is_only_compared(tmp_path):
    poses = trajectory(80)
    distorted = poses.copy()
    distorted[:, 0, 3] *= 1.002  # a stretched east axis, like the published file
    seq, _, _, t_ecef_gt = write_sequence(tmp_path, "Seq1", num_frames=80, poses=poses, t_ecef_gt=frame_in_ecef(0.0, (0.0, 0.0, 0.0)), published=distorted)
    out = tmp_path / "out"
    assert odyssey_to_replay.main([str(seq), "--out", str(out), "--max-frames", "2"]) == 0
    geo = json.loads((out / "geo.json").read_text())
    assert geo["published_gt"]["file"] == "lidar_poses_ref.txt"
    assert geo["published_gt"]["affine_fit_rms_m"] < 2e-3
    assert 1.0015 < max(geo["published_gt"]["published_over_metric_east_north"]) < 1.0025
    assert geo["published_gt"]["rigid_fit_rms_m"] > 5 * geo["published_gt"]["affine_fit_rms_m"]
    gt = np.loadtxt(out / "traj_gt.txt")
    np.testing.assert_allclose(gt[:, 1:4], expected_gt(out, t_ecef_gt, poses)[:, 0:3, 3], atol=2e-3)
    assert len(os.listdir(out / "points")) == 2 and len(gt) == 80  # the GT stays complete


def test_reference_must_cover_the_lidar_stamps(tmp_path, capsys):
    seq, stamps, _, _ = write_sequence(tmp_path, "Seq1")
    nav = seq / "refsys" / "navsatfix.txt"
    lines = nav.read_text().splitlines(True)
    nav.write_text("".join(lines[: len(lines) // 2]))
    assert odyssey_to_replay.main([str(seq), "--out", str(tmp_path / "o")]) == 1
    assert "does not cover" in capsys.readouterr().err


def test_acc_in_g_needs_scale(tmp_path, capsys):
    seq, _, _, _ = write_sequence(tmp_path, "Seq1", acc_norm=1.0)
    assert odyssey_to_replay.main([str(seq), "--out", str(tmp_path / "a")]) == 1
    assert "--acc-scale" in capsys.readouterr().err
    assert odyssey_to_replay.main([str(seq), "--out", str(tmp_path / "b"), "--acc-scale", "9.80665"]) == 0
    first = (tmp_path / "b" / "imu.csv").read_text().splitlines()[1].split(",")
    assert float(first[3]) == pytest.approx(9.80665)


def test_rejects_bad_inputs(tmp_path, capsys):
    seq, _, _, _ = write_sequence(tmp_path, "Seq1")
    # A published file with the wrong number of poses
    (seq / "refsys" / "lidar_poses_ref.txt").write_text("1 0 0 0 0 1 0 0 0 0 1 0\n" * 3)
    assert odyssey_to_replay.main([str(seq), "--out", str(tmp_path / "a")]) == 1
    assert "has 3 poses but metadata/lidar_timestamps.txt has 4" in capsys.readouterr().err
    (seq / "refsys" / "lidar_poses_ref.txt").unlink()
    # Not a sequence
    assert odyssey_to_replay.main([str(tmp_path), "--out", str(tmp_path / "b")]) == 1
    # Output not empty
    (tmp_path / "c").mkdir()
    (tmp_path / "c" / "x").write_text("x")
    assert odyssey_to_replay.main([str(seq), "--out", str(tmp_path / "c")]) == 1
    # Bad arguments
    assert odyssey_to_replay.main([str(seq), "--out", str(tmp_path / "d"), "--acc-scale", "-1"]) == 2
    assert odyssey_to_replay.main([str(seq), "--out", str(tmp_path / "d"), "--t-lidar-imu", "0", "0", "0", "0", "0", "0", "2"]) == 2


def convert_fails(seq, out, capsys, message, *args):
    assert odyssey_to_replay.main([str(seq), "--out", str(out), *args]) == 1
    assert message in capsys.readouterr().err
    assert not (out / "meta.json").exists()


def edit_lines(path, change):
    path.write_text("".join(change(path.read_text().splitlines(True))))


def test_geodetic_to_ecef_known_points():
    """Published values, not derived from the constants of the converter."""
    to_ecef = odyssey_to_replay.geodetic_to_ecef
    # WGS84 axes (NIMA TR8350.2): semi-major 6378137.0 m, semi-minor 6356752.3142 m
    np.testing.assert_allclose(to_ecef(np.array([0.0]), np.array([0.0]), np.array([0.0])), [[6378137.0, 0.0, 0.0]], atol=1e-6)
    np.testing.assert_allclose(to_ecef(np.array([90.0]), np.array([0.0]), np.array([0.0])), [[0.0, 0.0, 6356752.3142]], atol=1e-4)
    # IOGP Guidance Note 7-2, example of method EPSG:9602 (WGS 84): 53 deg 48'33.820" N, 2 deg 07'46.380" E, h 73.0 m
    lat, lon = 53 + 48 / 60 + 33.820 / 3600, 2 + 7 / 60 + 46.380 / 3600
    # The example's angles have 0.001" (about 3 cm), its coordinates 1 mm
    np.testing.assert_allclose(to_ecef(np.array([lat]), np.array([lon]), np.array([73.0])), [[3771793.968, 140253.342, 5124304.349]], atol=0.02)


@pytest.mark.parametrize("name", ["navsatfix.txt", "imu.txt"])
def test_rejects_a_reference_gap(tmp_path, capsys, name):
    seq, _, _, _ = write_sequence(tmp_path, "Seq1")
    path = seq / "refsys" / name
    original = path.read_text()
    edit_lines(path, lambda lines: lines[:20] + lines[23:])  # 4 periods of 5 ms: 20 ms is accepted
    assert odyssey_to_replay.main([str(seq), "--out", str(tmp_path / "a")]) == 0
    path.write_text(original)
    edit_lines(path, lambda lines: lines[:20] + lines[24:])
    convert_fails(seq, tmp_path / "b", capsys, f"refsys/{name} has a gap of 25.0 ms")


def test_missing_frames_need_the_flag(tmp_path, capsys):
    seq, stamps, _, _ = write_sequence(tmp_path, "Seq1")
    (seq / "ouster" / f"{stamps[2]}.bin").unlink()
    convert_fails(seq, tmp_path / "a", capsys, "1 of 4 frames of metadata/lidar_timestamps.txt have no file")
    out = tmp_path / "b"
    assert odyssey_to_replay.main([str(seq), "--out", str(out), "--allow-missing-frames"]) == 0
    assert json.loads((out / "meta.json").read_text())["conversion"]["excluded"]["frames_missing_file"] == 1
    # Frames beyond --max-frames are not looked at
    assert odyssey_to_replay.main([str(seq), "--out", str(tmp_path / "c"), "--max-frames", "2"]) == 0


def test_empty_frames_need_the_flag(tmp_path, capsys):
    seq, stamps, _, _ = write_sequence(tmp_path, "Seq1")
    (seq / "ouster" / f"{stamps[2]}.bin").write_bytes(b"")
    convert_fails(seq, tmp_path / "a", capsys, "has no valid point")
    out = tmp_path / "b"
    assert odyssey_to_replay.main([str(seq), "--out", str(out), "--allow-missing-frames"]) == 0
    assert json.loads((out / "meta.json").read_text())["conversion"]["excluded"]["frames_empty"] == 1


@pytest.mark.parametrize("extra", [1, 2, 4, 23])
def test_rejects_trailing_bytes(tmp_path, capsys, extra):
    seq, stamps, _, _ = write_sequence(tmp_path, "Seq1")
    with open(seq / "ouster" / f"{stamps[1]}.bin", "ab") as handle:
        handle.write(b"\0" * extra)
    convert_fails(seq, tmp_path / "out", capsys, "not a multiple of the 24-byte point record")


def test_imu_must_cover_the_frames(tmp_path, capsys):
    seq, _, _, _ = write_sequence(tmp_path, "Seq1")
    path = seq / "m300" / "imu.txt"
    original = path.read_text()
    edit_lines(path, lambda lines: lines[:-30])  # 100 ms: the last sweep is no longer covered to its end
    convert_fails(seq, tmp_path / "a", capsys, "does not cover the LiDAR frames")
    path.write_text(original)
    edit_lines(path, lambda lines: lines[20:])  # starts 17 ms after the first frame
    convert_fails(seq, tmp_path / "b", capsys, "does not cover the LiDAR frames")


def test_rejects_an_imu_gap(tmp_path, capsys):
    seq, _, _, _ = write_sequence(tmp_path, "Seq1")
    path = seq / "m300" / "imu.txt"
    original = path.read_text()
    edit_lines(path, lambda lines: lines[:40] + lines[54:])  # 15 periods: 50 ms
    assert odyssey_to_replay.main([str(seq), "--out", str(tmp_path / "a")]) == 0
    path.write_text(original)
    edit_lines(path, lambda lines: lines[:40] + lines[55:])  # 16 periods: 53.3 ms
    convert_fails(seq, tmp_path / "b", capsys, "has a gap of 53.3 ms within the LiDAR frames")


def test_point_time_is_bounded_by_the_sweep(tmp_path, capsys):
    seq, stamps, _, _ = write_sequence(tmp_path, "Seq1")
    path = seq / "ouster" / f"{stamps[1]}.bin"
    pts = np.fromfile(path, dtype="<f4").reshape(-1, 6)
    pts[-1, 3] = 100_500_000
    pts.tofile(path)
    assert odyssey_to_replay.main([str(seq), "--out", str(tmp_path / "a")]) == 0
    pts[-1, 3] = 102_000_000
    pts.tofile(path)
    convert_fails(seq, tmp_path / "b", capsys, "per-point time 102000000 ns is above 101000000 ns")


@pytest.mark.parametrize("name", ["metadata/lidar_timestamps.txt", "refsys/navsatfix.txt", "refsys/imu.txt", "m300/imu.txt"])
def test_a_missing_file_is_a_clear_error(tmp_path, capsys, name):
    seq, _, _, _ = write_sequence(tmp_path, "Seq1")
    (seq / name).unlink()
    convert_fails(seq, tmp_path / "out", capsys, f"{name} not found")


def test_georeference_is_exact_for_an_ecef_frame(tmp_path):
    poses = trajectory(200)
    t_ecef_gt = frame_in_ecef(-70.0, (120.0, 40.0, 2.0))
    seq, _, _, _ = write_sequence(tmp_path, "Seq1", num_frames=200, poses=poses, t_ecef_gt=t_ecef_gt)
    out = tmp_path / "out"
    assert odyssey_to_replay.main([str(seq), "--out", str(out), "--max-frames", "1"]) == 0
    geo = json.loads((out / "geo.json").read_text())
    gt = np.loadtxt(out / "traj_gt.txt")
    # gt = inv(T_ecef_gt_out) @ T_ecef_gt @ poses, to the interpolation error
    np.testing.assert_allclose(gt[:, 1:4], expected_gt(out, t_ecef_gt, poses)[:, 0:3, 3], atol=5e-3)
    assert "published_gt" not in geo
    # ENU frame: up is the ellipsoid normal, so the tilt of T_ecef_gt's z axis against the first fix is small
    r = np.array(geo["T_ecef_gt"])[0:3, 0:3]
    np.testing.assert_allclose(r.T @ r, np.eye(3), atol=1e-12)


def test_align_prepare_composes_the_frames(tmp_path):
    poses_m = trajectory(150)
    poses_q = trajectory(150, yaw_total=3.5)
    t_ecef_m = frame_in_ecef(20.0, (0.0, 0.0, 0.0))
    t_ecef_q = frame_in_ecef(35.0, (3.0, 2.0, 0.2))
    seq_m, _, _, _ = write_sequence(tmp_path, "Run1", num_frames=150, poses=poses_m, t_ecef_gt=t_ecef_m)
    seq_q, stamps_q, _, _ = write_sequence(tmp_path, "Run2", num_frames=150, poses=poses_q, t_ecef_gt=t_ecef_q, stamp0=T0 + 86_400 * 10**9)
    data_m, data_q = tmp_path / "data_m", tmp_path / "data_q"
    assert odyssey_to_replay.main([str(seq_m), "--out", str(data_m), "--max-frames", "1"]) == 0
    assert odyssey_to_replay.main([str(seq_q), "--out", str(data_q), "--max-frames", "1"]) == 0

    # A GLIM trajectory of the map run in an arbitrary map frame: GT = T_gtm_map * glim
    t_gtm_map = np.eye(4)
    t_gtm_map[0:3, 0:3] = Rotation.from_euler("xyz", [0.01, -0.02, 1.2]).as_matrix()
    t_gtm_map[0:3, 3] = [4.0, -7.0, 0.3]
    gt_m = np.loadtxt(data_m / "traj_gt.txt")
    glim = np.linalg.inv(t_gtm_map) @ odyssey_align.to_matrices(gt_m)
    (tmp_path / "traj_glim.txt").write_text("\n".join(odyssey_align.to_tum_rows(gt_m[:, 0] + 0.001, glim)) + "\n")

    out = tmp_path / "align"
    init_stamp = stamps_q[10] * 1e-9 + 0.05
    assert (
        odyssey_align.main(
            [
                "prepare",
                "--map-data", str(data_m),
                "--map-traj", str(tmp_path / "traj_glim.txt"),
                "--query-data", str(data_q),
                "--out", str(out),
                "--init-stamp", repr(init_stamp),
            ]
        )
        == 0
    )
    report = json.loads((out / "alignment.json").read_text())
    assert report["map_fit"]["trans_m"]["max"] < 1e-6
    geo_m = json.loads((data_m / "geo.json").read_text())
    expected_t_map_ecef = np.linalg.inv(t_gtm_map) @ np.linalg.inv(np.array(geo_m["T_ecef_gt"]))
    gt_q_map = np.loadtxt(out / "traj_gt_map.txt")
    expected = expected_t_map_ecef @ t_ecef_q @ poses_q
    np.testing.assert_allclose(gt_q_map[:, 1:4], expected[:, 0:3, 3], atol=5e-3)
    np.testing.assert_allclose(Rotation.from_quat(gt_q_map[:, 4:8]).as_matrix(), expected[:, 0:3, 0:3], atol=1e-3)

    init = np.loadtxt(out / "init_pose.txt")
    middle = 0.5 * (expected[10, 0:3, 3] + expected[11, 0:3, 3])
    np.testing.assert_allclose(init[0:3], middle, atol=5e-3)
    halfway = Slerp([0.0, 1.0], Rotation.from_matrix(expected[10:12, 0:3, 0:3]))([0.5])[0]
    np.testing.assert_allclose(Rotation.from_quat(init[3:7]).as_matrix(), halfway.as_matrix(), atol=2e-3)
    perturbed = tmp_path / "perturbed"
    args = ["prepare", "--map-data", str(data_m), "--map-traj", str(tmp_path / "traj_glim.txt"), "--query-data", str(data_q), "--out", str(perturbed)]
    assert odyssey_align.main([*args, "--init-stamp", repr(init_stamp), "--init-perturb", "0.5", "-0.25", "3.0"]) == 0
    moved = np.loadtxt(perturbed / "init_pose.txt")
    np.testing.assert_allclose(moved[0:3] - init[0:3], [0.5, -0.25, 0.0], atol=1e-9)
    delta = Rotation.from_quat(moved[3:7]) * Rotation.from_quat(init[3:7]).inv()
    np.testing.assert_allclose(delta.as_euler("zyx", degrees=True), [3.0, 0.0, 0.0], atol=1e-6)
    vel = np.loadtxt(out / "init_vel.txt")
    np.testing.assert_allclose(vel, (expected[11, 0:3, 3] - expected[10, 0:3, 3]) / 0.1, rtol=0.05)


def test_align_compare_reports_aligned_ate(tmp_path, capsys):
    poses = trajectory(100)
    stamps = np.arange(100) * 0.1 + 1000.0
    offset = np.eye(4)
    offset[0:3, 3] = [1.0, 2.0, 0.0]
    (tmp_path / "gt.txt").write_text("\n".join(odyssey_align.to_tum_rows(stamps, poses)) + "\n")
    (tmp_path / "est.txt").write_text("\n".join(odyssey_align.to_tum_rows(stamps, offset @ poses)) + "\n")
    assert odyssey_align.main(["compare", "--est", str(tmp_path / "est.txt"), "--gt", str(tmp_path / "gt.txt"), "--out", str(tmp_path / "c.json")]) == 0
    report = json.loads((tmp_path / "c.json").read_text())
    assert report["trans_m"]["max"] < 1e-9
    assert report["alignment_size"]["trans_m"] == pytest.approx(np.sqrt(5.0))


def test_align_compare_settle_skips_the_start(tmp_path):
    poses = trajectory(100)
    stamps = np.arange(100) * 0.1 + 1000.0
    est = poses.copy()
    est[:40, 1, 3] += 3.0  # not yet converged
    (tmp_path / "gt.txt").write_text("\n".join(odyssey_align.to_tum_rows(stamps, poses)) + "\n")
    (tmp_path / "est.txt").write_text("\n".join(odyssey_align.to_tum_rows(stamps, est)) + "\n")

    def run(*extra):
        out = tmp_path / "c.json"
        assert odyssey_align.main(["compare", "--est", str(tmp_path / "est.txt"), "--gt", str(tmp_path / "gt.txt"), "--out", str(out), *extra]) == 0
        return json.loads(out.read_text())

    assert run()["num_poses"] == 100 and run()["trans_m"]["max"] > 0.5
    report = run("--settle", "3.95")
    assert report["num_poses"] == 60
    assert report["trans_m"]["max"] < 1e-9


@pytest.mark.parametrize("key", ["T_ecef_gt", "sequence", "gt_source", "navsat_sigma_m_median"])
def test_align_rejects_incomplete_geo(tmp_path, capsys, key):
    seq, _, _, _ = write_sequence(tmp_path, "Seq1")
    data = tmp_path / "data"
    assert odyssey_to_replay.main([str(seq), "--out", str(data)]) == 0
    geo = json.loads((data / "geo.json").read_text())
    del geo[key]
    (data / "geo.json").write_text(json.dumps(geo))
    args = ["prepare", "--map-data", str(data), "--map-traj", str(data / "traj_gt.txt"), "--query-data", str(data), "--out", str(tmp_path / "o")]
    assert odyssey_align.main(args) == 1
    assert f"has no {key}" in capsys.readouterr().err


def test_align_rejects_missing_geo(tmp_path, capsys):
    seq, _, _, _ = write_sequence(tmp_path, "Seq1")
    data = tmp_path / "data"
    assert odyssey_to_replay.main([str(seq), "--out", str(data)]) == 0
    (data / "geo.json").unlink()
    traj = tmp_path / "traj.txt"
    traj.write_text((data / "traj_gt.txt").read_text())
    args = ["prepare", "--map-data", str(data), "--map-traj", str(traj), "--query-data", str(data), "--out", str(tmp_path / "o")]
    assert odyssey_align.main(args) == 1
    assert "geo.json not found" in capsys.readouterr().err
