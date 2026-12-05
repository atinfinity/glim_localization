import json
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import evaluate  # noqa: E402


def quat_z(angle_rad):
    return (0.0, 0.0, math.sin(angle_rad / 2), math.cos(angle_rad / 2))  # x y z w


def write_tum(path, stamps, positions, quats):
    with open(path, "w") as handle:
        for t, p, q in zip(stamps, positions, quats):
            handle.write(f"{t:.9f} {p[0]:.9f} {p[1]:.9f} {p[2]:.9f} {q[0]:.9f} {q[1]:.9f} {q[2]:.9f} {q[3]:.9f}\n")


@pytest.fixture
def straight_line(tmp_path):
    """A 20 m straight line at 2 m/s, 10 Hz, 10 s."""
    stamps = np.arange(0, 100) * 0.1
    gt_positions = np.stack([2.0 * stamps, np.zeros_like(stamps), np.ones_like(stamps)], axis=1)
    gt_quats = [quat_z(0.0)] * len(stamps)
    write_tum(tmp_path / "gt.txt", stamps, gt_positions, gt_quats)
    return tmp_path, stamps, gt_positions, gt_quats


def run(tmp_path, *extra, est="est.txt", frames=None):
    argv = ["--est", str(tmp_path / est), "--gt", str(tmp_path / "gt.txt"), "--out", str(tmp_path / "eval"), *extra]
    if frames:
        argv += ["--frames", str(frames)]
    return evaluate.main(argv)


def test_constant_offset_gives_known_ate(straight_line):
    tmp_path, stamps, gt_positions, _ = straight_line
    offset = np.array([0.03, 0.04, 0.0])  # 0.05 m
    write_tum(tmp_path / "est.txt", stamps, gt_positions + offset, [quat_z(math.radians(0.5))] * len(stamps))

    assert run(tmp_path, "--settle", "1") == 0
    report = json.load(open(tmp_path / "eval" / "eval.json"))
    assert report["errors"]["ate_trans_m"]["max"] == pytest.approx(0.05, abs=1e-6)
    assert report["errors"]["ate_trans_m"]["rmse"] == pytest.approx(0.05, abs=1e-6)
    assert report["errors"]["ate_rot_deg"]["max"] == pytest.approx(0.5, abs=1e-4)
    # A constant offset does not change relative rotation. The constant yaw offset turns each
    # relative translation by 0.5 deg, so RPE translation is 2 sin(0.25 deg) per meter travelled
    # (evo may pair poses a little more than 1 m apart).
    assert report["errors"]["rpe_rot_deg"]["max"] == pytest.approx(0.0, abs=1e-4)
    assert report["errors"]["rpe_trans_m"]["mean"] == pytest.approx(2 * math.sin(math.radians(0.25)), rel=0.02)
    assert report["trajectory"]["num_matched"] == 100
    assert report["trajectory"]["num_evaluated"] == 90  # 10 poses within the 1 s settle time
    assert (tmp_path / "eval" / "eval.txt").read_text().rstrip().endswith("PASS")


def test_scale_error_gives_known_rpe(straight_line):
    tmp_path, stamps, gt_positions, gt_quats = straight_line
    scaled = gt_positions * np.array([1.01, 1.0, 1.0])
    write_tum(tmp_path / "est.txt", stamps, scaled, gt_quats)

    assert run(tmp_path) == 0
    report = json.load(open(tmp_path / "eval" / "eval.json"))
    # Every 1 m of ground truth motion is 1.01 m in the estimate
    assert report["errors"]["rpe_trans_m"]["mean"] == pytest.approx(0.01, abs=2e-4)
    assert report["errors"]["ate_trans_m"]["max"] == pytest.approx(0.01 * 2.0 * 9.9, abs=1e-6)


def test_thresholds_set_exit_code(straight_line):
    tmp_path, stamps, gt_positions, _ = straight_line
    write_tum(tmp_path / "est.txt", stamps, gt_positions + np.array([0.0, 0.2, 0.0]), [quat_z(math.radians(2.0))] * len(stamps))

    assert run(tmp_path, "--max-trans", "0.3", "--max-rot-deg", "3") == 0
    assert run(tmp_path, "--max-trans", "0.1", "--max-rot-deg", "3") == 1
    assert run(tmp_path, "--max-trans", "0.3", "--max-rot-deg", "1") == 1
    report = json.load(open(tmp_path / "eval" / "eval.json"))
    assert len(report["failures"]) == 1
    assert "rotation" in report["failures"][0]


def test_unaligned_estimate_is_not_realigned(straight_line):
    tmp_path, stamps, gt_positions, gt_quats = straight_line
    write_tum(tmp_path / "est.txt", stamps, gt_positions + np.array([5.0, 0.0, 0.0]), gt_quats)
    assert run(tmp_path, "--max-trans", "1") == 1


def test_pairs_only_within_tolerance(straight_line):
    tmp_path, stamps, gt_positions, gt_quats = straight_line
    # Estimates exist only for every other frame and are 5 ms late (inside the 10 ms tolerance)
    write_tum(tmp_path / "est.txt", stamps[::2] + 0.005, gt_positions[::2], gt_quats[::2])
    # Half of the frames have no estimate: the coverage check fails unless it is relaxed
    frames = tmp_path / "frames.csv"
    frames_csv(frames, stamps, ["estimated" if i % 2 == 0 else "dropped" for i in range(100)])
    assert run(tmp_path, frames=frames) == 1
    assert run(tmp_path, "--min-coverage", "0.5", frames=frames) == 0
    assert json.load(open(tmp_path / "eval" / "eval.json"))["trajectory"]["num_matched"] == 50

    # 20 ms late is outside it
    write_tum(tmp_path / "est.txt", stamps + 0.02, gt_positions, gt_quats)
    assert run(tmp_path) == 2


def test_bad_inputs_exit_with_2(straight_line):
    tmp_path, stamps, gt_positions, gt_quats = straight_line
    assert run(tmp_path, est="missing.txt") == 2
    (tmp_path / "empty.txt").write_text("")
    assert run(tmp_path, est="empty.txt") == 2
    write_tum(tmp_path / "est.txt", stamps[:1], gt_positions[:1], gt_quats[:1])
    assert run(tmp_path, "--settle", "0") == 2  # one pose is not enough
    write_tum(tmp_path / "est.txt", stamps, gt_positions, gt_quats)
    assert run(tmp_path, "--settle", "50") == 2


def test_processing_time_statistics(straight_line):
    tmp_path, stamps, gt_positions, gt_quats = straight_line
    write_tum(tmp_path / "est.txt", stamps, gt_positions, gt_quats)
    frames = tmp_path / "frames.csv"
    (tmp_path / "summary.json").write_text(json.dumps({"num_frames": 100}))
    with open(frames, "w") as handle:
        handle.write(
            "stamp_ns,result,frame_id,state,reset_count,num_points_raw,num_points_preprocessed,num_imu_fed,"
            "t_load_ms,t_preprocess_ms,t_odometry_ms,inlier_ratio,residual,num_map_factors,num_tiles\n"
        )
        for i, t in enumerate(stamps):
            slow = i % 10 == 0  # 10 % of the frames take 150 ms, the others 50 ms in total
            odometry = 140.0 if slow else 40.0
            result = "dropped" if i == 5 else "estimated"
            handle.write(f"{round(t * 1e9)},{result},{i},TRACKING,0,100,50,10,5.0,5.0,{odometry},0.9,0.1,10,3\n")

    assert run(tmp_path, frames=frames) == 0
    timing = json.load(open(tmp_path / "eval" / "eval.json"))["timing"]
    assert timing["frames_by_result"] == {"estimated": 99, "dropped": 1}
    assert timing["frame_period_s"] == pytest.approx(0.1)
    assert timing["data_duration_s"] == pytest.approx(9.9)
    assert timing["overrun_ratio"] == pytest.approx(0.1)  # 150 ms frames only
    assert timing["total_ms"]["max"] == pytest.approx(150.0)
    assert timing["total_ms"]["median"] == pytest.approx(50.0)
    # (10 * 150 + 90 * 50) ms over 9.9 s
    assert timing["realtime_factor"] == pytest.approx(6.0 / 9.9)
    assert timing["odometry_ms"]["median"] == pytest.approx(40.0)
    assert "processing time / data length" in (tmp_path / "eval" / "eval.txt").read_text()


def test_plot_option_writes_png(straight_line):
    tmp_path, stamps, gt_positions, gt_quats = straight_line
    write_tum(tmp_path / "est.txt", stamps, gt_positions + 0.01, gt_quats)
    assert run(tmp_path, "--plot") == 0
    assert (tmp_path / "eval" / "eval.png").stat().st_size > 0


def test_low_coverage_fails(straight_line):
    tmp_path, stamps, gt_positions, gt_quats = straight_line
    frames = tmp_path / "frames.csv"
    # 3 estimated poses of 100 frames
    write_tum(tmp_path / "est.txt", stamps[:3], gt_positions[:3], gt_quats[:3])
    frames_csv(frames, stamps, ["estimated"] * 3 + ["dropped"] * 97)
    assert run(tmp_path, frames=frames) == 1
    report = json.load(open(tmp_path / "eval" / "eval.json"))
    assert report["trajectory"]["coverage"] == pytest.approx(0.03)
    assert "coverage" in report["failures"][0]

    # A run that died halfway: the frames after the failure are `diverged`/`dropped`
    write_tum(tmp_path / "est.txt", stamps[:50], gt_positions[:50], gt_quats[:50])
    frames_csv(frames, stamps, ["estimated"] * 50 + ["diverged"] * 50)
    assert run(tmp_path, frames=frames) == 1


def test_leading_skipped_frames_count_as_missing(straight_line):
    tmp_path, stamps, gt_positions, gt_quats = straight_line
    frames = tmp_path / "frames.csv"
    write_tum(tmp_path / "est.txt", stamps[90:], gt_positions[90:], gt_quats[90:])
    frames_csv(frames, stamps, ["skipped_no_imu"] * 90 + ["estimated"] * 10)
    assert run(tmp_path, frames=frames) == 1
    assert json.load(open(tmp_path / "eval" / "eval.json"))["trajectory"]["coverage"] == pytest.approx(0.1)


def test_leading_dropped_frames_are_excluded(straight_line):
    # Frames before --init-stamp are `dropped` by design and must not count as missing
    tmp_path, stamps, gt_positions, gt_quats = straight_line
    frames = tmp_path / "frames.csv"
    write_tum(tmp_path / "est.txt", stamps[50:], gt_positions[50:], gt_quats[50:])
    frames_csv(frames, stamps, ["dropped"] * 50 + ["estimated"] * 50)
    assert run(tmp_path, frames=frames) == 0
    assert json.load(open(tmp_path / "eval" / "eval.json"))["trajectory"]["coverage"] == pytest.approx(1.0)
    # Nothing was estimated at all
    frames_csv(frames, stamps, ["dropped"] * 100)
    assert run(tmp_path, frames=frames) == 2


def test_pose_on_the_window_boundary_is_evaluated(straight_line):
    # The first frame is estimated at 0 s with --settle 3: the pose at exactly 3.0 s starts the window.
    # The bound for the evaluated poses and for the expected frames is the same, so coverage stays 1.0.
    tmp_path, stamps, gt_positions, gt_quats = straight_line
    frames = tmp_path / "frames.csv"
    write_tum(tmp_path / "est.txt", stamps, gt_positions, gt_quats)
    frames_csv(frames, stamps, ["estimated"] * 100)
    for settle in ("3.0", "2.9999999999", "3.0000000004"):
        assert run(tmp_path, "--settle", settle, frames=frames) == 0, settle
        report = json.load(open(tmp_path / "eval" / "eval.json"))["trajectory"]
        assert report["coverage"] == pytest.approx(1.0), settle
        assert report["num_unmatched_estimated"] == 0


def test_incomplete_run_is_rejected(straight_line):
    tmp_path, stamps, gt_positions, gt_quats = straight_line
    frames = tmp_path / "frames.csv"
    write_tum(tmp_path / "est.txt", stamps[:50], gt_positions[:50], gt_quats[:50])
    # An aborted run: frames.csv is cut short and there is no summary.json
    frames_csv(frames, stamps[:50], ["estimated"] * 50, summary=False)
    assert run(tmp_path, frames=frames) == 2
    # A summary of a longer run does not match a truncated frames.csv
    (tmp_path / "summary.json").write_text(json.dumps({"num_frames": 100}))
    assert run(tmp_path, frames=frames) == 2
    # The aborted run can still be inspected explicitly
    assert run(tmp_path, "--allow-incomplete", frames=frames) == 0
    report = json.load(open(tmp_path / "eval" / "eval.json"))
    assert report["incomplete"] is True
    assert report["trajectory"]["num_evaluated"] == 50
    assert "incomplete" in (tmp_path / "eval" / "eval.txt").read_text()


def test_tracking_ratio_shortfall_is_rejected_like_an_aborted_run(straight_line):
    tmp_path, stamps, gt_positions, gt_quats = straight_line
    frames = tmp_path / "frames.csv"
    write_tum(tmp_path / "est.txt", stamps, gt_positions, gt_quats)
    frames_csv(frames, stamps, ["estimated"] * 100)

    def summary(ratio, minimum):
        (tmp_path / "summary.json").write_text(json.dumps({"num_frames": 100, "tracking_ratio": ratio, "min_tracking_ratio": minimum}))

    summary(0.9, 0.9)  # At the gate
    assert run(tmp_path, frames=frames) == 0
    summary(0.89, 0.9)  # The replay exited 1 on this
    assert run(tmp_path, frames=frames) == 2
    summary(0.0, 0.0)  # The gate was disabled
    assert run(tmp_path, frames=frames) == 0
    summary(0.89, 0.9)
    assert run(tmp_path, "--allow-incomplete", frames=frames) == 0


def test_without_frames_coverage_is_not_checked(tmp_path):
    # A 10 Hz estimate against a 100 Hz ground truth, and a run that was limited with --end
    stamps = np.arange(0, 1000) * 0.01
    positions = np.stack([2.0 * stamps, np.zeros_like(stamps), np.ones_like(stamps)], axis=1)
    quats = [quat_z(0.0)] * len(stamps)
    write_tum(tmp_path / "gt.txt", stamps, positions, quats)
    write_tum(tmp_path / "est.txt", stamps[::10], positions[::10], quats[::10])
    assert run(tmp_path) == 0
    report = json.load(open(tmp_path / "eval" / "eval.json"))
    assert report["trajectory"]["coverage"] is None
    assert report["trajectory"]["expected_source"] == "none"
    assert "coverage: not checked, pass --frames" in (tmp_path / "eval" / "eval.txt").read_text()
    write_tum(tmp_path / "est.txt", stamps[:600], positions[:600], quats[:600])  # --end 6
    assert run(tmp_path) == 0


def test_unmatched_estimates_are_reported(straight_line):
    tmp_path, stamps, gt_positions, gt_quats = straight_line
    # Every second estimate is 50 ms off the ground truth stamps
    est_stamps = np.where(np.arange(100) % 2 == 0, stamps, stamps + 0.05)
    write_tum(tmp_path / "est.txt", est_stamps, gt_positions, gt_quats)
    assert run(tmp_path, "--min-coverage", "0.55") == 1
    report = json.load(open(tmp_path / "eval" / "eval.json"))
    assert report["trajectory"]["num_unmatched_estimated"] == 50
    assert any("no ground truth" in f for f in report["failures"])


def frames_csv(path, stamps, results, summary=True):
    if summary:  # A complete run: the tool writes summary.json next to frames.csv
        (path.parent / "summary.json").write_text(json.dumps({"num_frames": len(stamps)}))
    with open(path, "w") as handle:
        handle.write("stamp_ns,result,t_load_ms,t_preprocess_ms,t_odometry_ms\n")
        for t, result in zip(stamps, results):
            handle.write(f"{round(t * 1e9)},{result},1.0,1.0,5.0\n")


def test_frames_csv_counts_dropped_frames_as_missing(straight_line):
    tmp_path, stamps, gt_positions, gt_quats = straight_line
    # The ground truth is much longer than the replayed part: 40 frames, 10 of them not estimated
    keep = np.arange(40) % 4 != 3
    write_tum(tmp_path / "est.txt", stamps[:40][keep], gt_positions[:40][keep], [gt_quats[0]] * int(keep.sum()))
    frames_csv(tmp_path / "frames.csv", stamps[:40], ["estimated" if k else "dropped" for k in keep])
    assert run(tmp_path, frames=tmp_path / "frames.csv") == 1
    report = json.load(open(tmp_path / "eval" / "eval.json"))
    assert report["trajectory"]["expected_source"] == "frames.csv"
    assert report["trajectory"]["num_expected_in_window"] == 40
    assert report["trajectory"]["coverage"] == pytest.approx(0.75)
    # Without frames.csv there is no reference for the number of poses, so only the matching is checked
    assert run(tmp_path) == 0
    # The same estimate passes when the dropped frames are accepted
    assert run(tmp_path, "--min-coverage", "0.7", frames=tmp_path / "frames.csv") == 0


def test_malformed_frames_and_nan_pose_exit_2(straight_line):
    tmp_path, stamps, gt_positions, gt_quats = straight_line
    write_tum(tmp_path / "est.txt", stamps, gt_positions, gt_quats)
    (tmp_path / "frames.csv").write_text("stamp_ns,result\n1,estimated\n")
    assert run(tmp_path, frames=tmp_path / "frames.csv") == 2
    (tmp_path / "frames.csv").write_text("stamp_ns,result,t_load_ms,t_preprocess_ms,t_odometry_ms\nabc,estimated,1,1,1\n")
    assert run(tmp_path, frames=tmp_path / "frames.csv") == 2
    (tmp_path / "frames.csv").write_text("stamp_ns,result,t_load_ms,t_preprocess_ms,t_odometry_ms\n")
    assert run(tmp_path, frames=tmp_path / "frames.csv") == 2

    bad = gt_positions.copy()
    bad[50, 0] = float("nan")
    write_tum(tmp_path / "est.txt", stamps, bad, gt_quats)
    assert run(tmp_path) == 2
    quats = list(gt_quats)
    quats[10] = (0.0, 0.0, float("nan"), 1.0)
    write_tum(tmp_path / "est.txt", stamps, gt_positions, quats)
    assert run(tmp_path) == 2


# ---- --nees ----

COV_PAIRS = [(i, j) for i in range(6) for j in range(i, 6)]


def quat_of(rotation):
    from scipy.spatial.transform import Rotation

    return tuple(Rotation.from_matrix(rotation).as_quat())  # x y z w


def rot(axis, angle):
    from scipy.spatial.transform import Rotation

    return Rotation.from_rotvec(np.array(axis, float) * angle).as_matrix()


def nees_frames(path, stamps, covs, extra=None, columns=True):
    """frames.csv with the upper triangle of each 6x6 (None gives empty cells), plus optional extra columns."""
    (path.parent / "summary.json").write_text(json.dumps({"num_frames": len(stamps)}))
    extra = extra or {}
    header = ["stamp_ns", "result", "t_load_ms", "t_preprocess_ms", "t_odometry_ms"]
    if columns:
        header += [f"cov_{i}{j}" for i, j in COV_PAIRS]
    header += list(extra)
    with open(path, "w") as handle:
        handle.write(",".join(header) + "\n")
        for k, (t, cov) in enumerate(zip(stamps, covs)):
            cells = [str(round(t * 1e9)), "estimated", "1.0", "1.0", "5.0"]
            if columns:
                cells += ["" if cov is None else repr(float(cov[i, j])) for i, j in COV_PAIRS]
            cells += [str(values[k]) for values in extra.values()]
            handle.write(",".join(cells) + "\n")


def nees_run(tmp_path, *extra):
    return run(tmp_path, "--nees", *extra, frames=tmp_path / "frames.csv")


def test_nees_of_a_known_error_and_covariance(straight_line):
    tmp_path, stamps, gt_positions, _ = straight_line
    # Error: 0.3 m in x and 0.2 rad about the map z axis, the same on every frame
    write_tum(tmp_path / "gt.txt", stamps, gt_positions, [quat_z(0.0)] * len(stamps))
    write_tum(tmp_path / "est.txt", stamps, gt_positions + np.array([0.3, 0.0, 0.0]), [quat_z(0.2)] * len(stamps))
    e = np.array([0.3, 0, 0, 0, 0, 0.2])

    # Diagonal: 0.3^2 / 0.09 + 0.2^2 / 0.04 = 2
    cov = np.diag([0.09, 1, 1, 1, 1, 0.04])
    nees_frames(tmp_path / "frames.csv", stamps, [cov] * len(stamps))
    assert nees_run(tmp_path) == 0
    nees = json.load(open(tmp_path / "eval" / "eval.json"))["nees"]
    assert nees["available"]
    assert nees["mean"] == pytest.approx(2.0, abs=1e-6)
    assert nees["fraction_below_bound"] == 1.0
    assert nees["num_without_covariance"] == 0 and nees["num_singular"] == 0
    assert "NEES: mean 2.000" in (tmp_path / "eval" / "eval.txt").read_text()

    # Correlated x and rz: an off-diagonal entry (cov_05) that is read from the right place, with e^T P^-1 e as reference
    cov = np.diag([0.09, 1, 1, 1, 1, 0.04])
    cov[0, 5] = cov[5, 0] = 0.03
    nees_frames(tmp_path / "frames.csv", stamps, [cov] * len(stamps))
    assert nees_run(tmp_path) == 0
    expected = e @ np.linalg.inv(cov) @ e
    assert expected != pytest.approx(2.0, abs=0.1)
    assert json.load(open(tmp_path / "eval" / "eval.json"))["nees"]["mean"] == pytest.approx(expected, abs=1e-6)

    # An error above the bound: one frame in four is far outside its covariance
    covs = [np.diag([0.09, 1, 1, 1, 1, 0.04]) if k % 4 else np.diag([1e-4, 1, 1, 1, 1, 1e-4]) for k in range(len(stamps))]
    nees_frames(tmp_path / "frames.csv", stamps, covs)
    assert nees_run(tmp_path) == 0
    nees = json.load(open(tmp_path / "eval" / "eval.json"))["nees"]
    assert nees["fraction_below_bound"] == pytest.approx(0.75)


def test_nees_rotation_error_is_about_the_map_axes(straight_line):
    tmp_path, stamps, gt_positions, _ = straight_line
    # gt is turned about x; est is gt turned about the map z axis by 0.2 rad, so Log(R_est R_gt^T) = [0, 0, 0.2]
    R_gt = rot([1, 0, 0], 0.5)
    R_est = rot([0, 0, 1], 0.2) @ R_gt
    write_tum(tmp_path / "gt.txt", stamps, gt_positions, [quat_of(R_gt)] * len(stamps))
    write_tum(tmp_path / "est.txt", stamps, gt_positions, [quat_of(R_est)] * len(stamps))
    cov = np.diag([1, 1, 1, 1, 1, 0.01])
    nees_frames(tmp_path / "frames.csv", stamps, [cov] * len(stamps))
    assert nees_run(tmp_path) == 0
    assert json.load(open(tmp_path / "eval" / "eval.json"))["nees"]["mean"] == pytest.approx(0.2**2 / 0.01, abs=1e-6)


def test_nees_singular_and_missing_covariance(straight_line):
    tmp_path, stamps, gt_positions, _ = straight_line
    write_tum(tmp_path / "est.txt", stamps, gt_positions + np.array([0.1, 0.0, 0.0]), [quat_z(0.0)] * len(stamps))
    good = np.diag([0.04, 1, 1, 1, 1, 1])
    singular = np.diag([0.04, 1, 1, 1, 1, 0.0])
    nan = np.full((6, 6), np.nan)
    covs = []
    for k in range(len(stamps)):
        covs.append([good, singular, nan, None][k % 4])
    nees_frames(tmp_path / "frames.csv", stamps, covs)
    assert nees_run(tmp_path) == 0
    nees = json.load(open(tmp_path / "eval" / "eval.json"))["nees"]
    assert nees["num_frames"] == 100
    assert nees["num_without_covariance"] == 50  # k % 4 in {2, 3}
    assert nees["num_singular"] == 25  # k % 4 == 1: counted as above the bound, left out of the mean
    assert nees["num_with_covariance"] == 50
    assert nees["mean"] == pytest.approx(0.1**2 / 0.04)  # 0.25 on the good frames
    assert nees["fraction_below_bound"] == pytest.approx(0.5)


def test_nees_without_the_columns_says_no_covariance(straight_line, capsys):
    tmp_path, stamps, gt_positions, gt_quats = straight_line
    write_tum(tmp_path / "est.txt", stamps, gt_positions, gt_quats)
    frames_csv(tmp_path / "frames.csv", stamps, ["estimated"] * len(stamps))
    assert nees_run(tmp_path) == 2
    captured = capsys.readouterr()
    assert "no covariance" in captured.err
    assert "NEES: no covariance" in captured.out
    assert json.load(open(tmp_path / "eval" / "eval.json"))["nees"]["available"] is False
    # Without --frames there is nothing to read either
    assert run(tmp_path, "--nees") == 2


def read_nees(tmp_path):
    return json.load(open(tmp_path / "eval" / "eval.json"))["nees"]


def test_nees_singular_test_is_unit_free():
    # m^2 next to rad^2: the raw condition number is 1e12, the correlation matrix is the identity
    cov = np.diag([1e4, 1.0, 1.0, 1e-8, 1e-8, 1e-8])
    e = np.array([100.0, 2.0, 0.0, 0.0, 3e-4, 0.0])
    assert evaluate.nees_value(e, cov) == pytest.approx(1.0 + 4.0 + 9.0)
    # Far beyond 1e12 on the raw matrix, still valid
    cov = np.diag([1e8, 1.0, 1.0, 1e-10, 1e-10, 1e-10])
    assert evaluate.nees_value(np.array([1e4, 0, 0, 0, 0, 0.0]), cov) == pytest.approx(1.0)
    # Correlated, with a known inverse: [[1, .5], [.5, 1]] scaled by 4 and 1e-6
    cov = np.eye(6)
    cov[0, 0], cov[3, 3] = 4.0, 1e-6
    cov[0, 3] = cov[3, 0] = 0.5 * 2.0 * 1e-3
    e = np.array([1.0, 0, 0, 1e-3, 0, 0])
    assert evaluate.nees_value(e, cov) == pytest.approx(e @ np.linalg.inv(cov) @ e)


def test_nees_singular_when_axes_are_perfectly_correlated_or_not_positive_definite():
    e = np.array([0.1, 0.1, 0.0, 0.0, 0.0, 0.0])
    # x and y perfectly correlated: C has a zero eigenvalue
    cov = np.eye(6)
    cov[0, 1] = cov[1, 0] = 1.0
    assert evaluate.nees_value(e, cov) is None
    # Nearly so: condition number of the correlation matrix above 1e12
    cov[0, 1] = cov[1, 0] = 1.0 - 1e-14
    assert evaluate.nees_value(e, cov) is None
    # One negative eigenvalue, with positive diagonal entries
    cov = np.eye(6)
    cov[0, 1] = cov[1, 0] = 1.5
    assert np.linalg.eigvalsh(cov)[0] < 0.0
    assert evaluate.nees_value(e, cov) is None
    # Zero, negative or non-finite variance
    for bad in (0.0, -1.0, float("inf")):
        cov = np.eye(6)
        cov[2, 2] = bad
        assert evaluate.nees_value(e, cov) is None


def test_nees_valid_badly_scaled_covariance_is_not_singular(straight_line):
    tmp_path, stamps, gt_positions, _ = straight_line
    write_tum(tmp_path / "est.txt", stamps, gt_positions + np.array([100.0, 0.0, 0.0]), [quat_z(0.0)] * len(stamps))
    cov = np.diag([1e4, 1.0, 1.0, 1e-8, 1e-8, 1e-8])
    nees_frames(tmp_path / "frames.csv", stamps, [cov] * len(stamps))
    assert nees_run(tmp_path) == 0
    nees = read_nees(tmp_path)
    assert nees["num_singular"] == 0
    assert nees["mean"] == pytest.approx(1.0)


def test_nees_matches_frames_by_stamp(straight_line):
    tmp_path, stamps, gt_positions, gt_quats = straight_line
    n = len(stamps)
    write_tum(tmp_path / "est.txt", stamps, gt_positions + np.array([0.1, 0.0, 0.0]), gt_quats)
    # The variance of x is different in every row, so a row taken by index gives another NEES: NEES_k = 1 / (1 + k)
    rows = [(round(stamps[k] * 1e9), np.diag([0.01 * (1 + k), 1, 1, 1, 1, 1])) for k in range(n)]
    off = 50
    rows[off] = (rows[off][0] + 2000, rows[off][1])  # 2e-6 s away from its pose: no covariance
    rows.append((round(10.05 * 1e9), np.diag([1e-6, 1, 1, 1, 1, 1])))  # A row without a pose
    order = np.random.default_rng(3).permutation(len(rows))
    assert list(order) != sorted(order)
    shuffled = [rows[i] for i in order]
    stamps_ns = [t for t, _ in shuffled]
    nees_frames(tmp_path / "frames.csv", [t * 1e-9 for t in stamps_ns], [c for _, c in shuffled])
    # stamp_ns is written as round(t * 1e9): keep it exact for the check below
    written = [int(line.split(",")[0]) for line in (tmp_path / "frames.csv").read_text().splitlines()[1:]]
    assert written == stamps_ns

    assert nees_run(tmp_path, "--settle", "1") == 0
    nees = read_nees(tmp_path)
    window = [k for k in range(n) if stamps[k] >= 1.0 - 1e-9]  # k = 10 .. 99
    matched = [k for k in window if k != off]
    assert nees["num_frames"] == len(window)
    assert nees["num_without_covariance"] == 1
    assert nees["num_with_covariance"] == len(window) - 1
    assert nees["mean"] == pytest.approx(np.mean([1.0 / (1 + k) for k in matched]), rel=1e-9)


def test_nees_position_error_is_in_the_map_frame(straight_line):
    tmp_path, stamps, gt_positions, _ = straight_line
    # The body is turned 90 deg about z, P is in the map frame (y is the loose axis): e = (1, 0, 0) gives 1.
    # A position error rotated into the body frame would be (0, -1, 0) and give 0.01.
    R_gt = rot([0, 0, 1], math.pi / 2)
    write_tum(tmp_path / "gt.txt", stamps, gt_positions, [quat_of(R_gt)] * len(stamps))
    write_tum(tmp_path / "est.txt", stamps, gt_positions + np.array([1.0, 0.0, 0.0]), [quat_of(R_gt)] * len(stamps))
    cov = np.diag([1.0, 100.0, 1.0, 1.0, 1.0, 1.0])
    nees_frames(tmp_path / "frames.csv", stamps, [cov] * len(stamps))
    assert nees_run(tmp_path) == 0
    assert read_nees(tmp_path)["mean"] == pytest.approx(1.0, abs=1e-6)


def degeneracy_frames(tmp_path, stamps, n_eff, axes):
    n = len(stamps)
    extra = {
        "n_eff_0": [v[0] for v in n_eff],
        "n_eff_1": [v[1] for v in n_eff],
        "n_eff_2": [v[2] for v in n_eff],
        "degenerate_axis_x": [a[0] for a in axes],
        "degenerate_axis_y": [a[1] for a in axes],
        "degenerate_axis_z": [a[2] for a in axes],
    }
    nees_frames(tmp_path / "frames.csv", stamps, [np.eye(6)] * n, extra=extra)


def test_nees_degeneracy_numbers(straight_line):
    tmp_path, stamps, gt_positions, gt_quats = straight_line
    n = len(stamps)  # 100, all in the window
    write_tum(tmp_path / "est.txt", stamps, gt_positions, gt_quats)
    nan3 = ("nan", "nan", "nan")
    t = math.radians(5.0)  # inside the 10 deg limit
    u = math.radians(20.0)  # outside it
    n_eff, axes = [], []
    for k in range(n):
        if k < 20:  # exactly one below 100, along x (or -x)
            n_eff.append((40.0, 500.0, 900.0))
            axes.append((1.0, 0.0, 0.0) if k % 2 == 0 else (-1.0, 0.0, 0.0))
        elif k < 30:  # exactly one, 5 deg off x
            n_eff.append((500.0, 60.0, 900.0))
            axes.append((math.cos(t), math.sin(t), 0.0))
        elif k < 35:  # exactly one, 20 deg off x
            n_eff.append((500.0, 500.0, 70.0))
            axes.append((math.cos(u), math.sin(u), 0.0))
        elif k < 50:  # two below: any but not exactly one
            n_eff.append((10.0, 20.0, 900.0))
            axes.append((1.0, 0.0, 0.0))
        else:  # none below
            n_eff.append((300.0 + k, 500.0, 900.0))
            axes.append(nan3)
    degeneracy_frames(tmp_path, stamps, n_eff, axes)
    assert nees_run(tmp_path, "--degenerate-threshold", "100") == 0
    nees = read_nees(tmp_path)
    d = nees["degenerate"]
    assert d["threshold"] == 100.0 and d["num_frames"] == 100
    assert d["fraction_any"] == pytest.approx(0.50)
    assert d["fraction_exactly_one"] == pytest.approx(0.35)
    assert d["fraction_exactly_one_along_axis"] == pytest.approx(0.30)
    assert "degenerate_fraction" not in nees
    n_min = np.array([min(v) for v in n_eff])
    assert nees["n_min"]["p5"] == pytest.approx(np.percentile(n_min, 5))
    assert nees["n_min"]["p95"] == pytest.approx(np.percentile(n_min, 95))
    text = (tmp_path / "eval" / "eval.txt").read_text()
    assert "n_min" in text and "any 50.0 %, exactly one 35.0 %" in text and "30.0 %" in text

    # Another axis: the 5 deg frames and the 20 deg frames swap roles when the corridor runs along (cos 20, sin 20, 0)
    assert nees_run(tmp_path, "--degenerate-threshold", "100", "--corridor-axis", str(math.cos(u)), str(math.sin(u)), "0") == 0
    d = read_nees(tmp_path)["degenerate"]
    assert d["fraction_exactly_one_along_axis"] == pytest.approx(0.05)  # only the frames at 20 deg; 5 deg is 15 deg away
    assert d["corridor_axis"] == pytest.approx([math.cos(u), math.sin(u), 0.0])

    # Without a threshold the fractions are not computed, n_min still is
    assert nees_run(tmp_path) == 0
    nees = read_nees(tmp_path)
    assert "degenerate" not in nees and "n_min" in nees


def test_nees_degeneracy_counts_frames_without_columns_as_not_flagged(straight_line):
    tmp_path, stamps, gt_positions, gt_quats = straight_line
    n = len(stamps)
    write_tum(tmp_path / "est.txt", stamps, gt_positions, gt_quats)
    # Every frame is flagged on x, but a quarter have no n_eff (nan) and are not counted
    covs = [np.eye(6)] * n
    extra = {
        "n_eff_0": ["nan" if k % 4 == 0 else 10.0 for k in range(n)], "n_eff_1": [500.0] * n, "n_eff_2": [500.0] * n,
        "degenerate_axis_x": [1.0] * n, "degenerate_axis_y": [0.0] * n, "degenerate_axis_z": [0.0] * n,
    }
    nees_frames(tmp_path / "frames.csv", stamps, covs, extra=extra)
    assert nees_run(tmp_path, "--degenerate-threshold", "100") == 0
    d = read_nees(tmp_path)["degenerate"]
    assert d["fraction_any"] == pytest.approx(0.75)  # of all 100 window frames
    assert d["fraction_exactly_one_along_axis"] == pytest.approx(0.75)


def test_degenerate_options_need_nees_and_a_valid_axis(straight_line):
    tmp_path, stamps, gt_positions, gt_quats = straight_line
    write_tum(tmp_path / "est.txt", stamps, gt_positions, gt_quats)
    nees_frames(tmp_path / "frames.csv", stamps, [np.eye(6)] * len(stamps))
    assert run(tmp_path, "--degenerate-threshold", "100", frames=tmp_path / "frames.csv") == 2
    assert nees_run(tmp_path, "--corridor-axis", "0", "0", "0") == 2


def test_output_is_unchanged_without_nees(straight_line):
    tmp_path, stamps, gt_positions, gt_quats = straight_line
    write_tum(tmp_path / "est.txt", stamps, gt_positions + np.array([0.0, 0.05, 0.0]), gt_quats)
    nees_frames(tmp_path / "frames.csv", stamps, [np.eye(6)] * len(stamps))
    assert run(tmp_path, frames=tmp_path / "frames.csv") == 0
    report = json.load(open(tmp_path / "eval" / "eval.json"))
    assert "nees" not in report
    text = (tmp_path / "eval" / "eval.txt").read_text()
    assert "NEES" not in text and "degenerate" not in text
    # The same lines, and --nees only adds its own
    assert nees_run(tmp_path) == 0
    with_nees = (tmp_path / "eval" / "eval.txt").read_text()
    assert [line for line in with_nees.splitlines() if not line.startswith("NEES")] == text.splitlines()
