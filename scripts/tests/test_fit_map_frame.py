"""Tests of scripts/fit_map_frame.py: a known transform is recovered, the residuals and gates, the stamp matching,
apply and its inverse, the hashes and the argument checks, on synthetic trajectories (numpy only)."""
import hashlib
import json
import math
import os
import sys

import pytest

np = pytest.importorskip("numpy")
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import fit_map_frame as fmf  # noqa: E402

R_TRUE = fmf.quat_to_matrix(np.array([0.05, -0.03, 0.4, 0.9]))  # a yaw of ~47 deg with a tilt of ~6 deg
T_TRUE = np.array([-4.2, 11.5, -0.9])


def world_trajectory(n=200):
    """Stamp, position and orientation (a heading along the path with a little roll) of a smooth planar run."""
    rows = []
    for i in range(n):
        t = i * 0.1
        pos = [5 + 4 * math.cos(0.2 * t), 3 + 3 * math.sin(0.3 * t), 1.0 + 0.1 * math.sin(t)]
        yaw = 0.2 * t
        q = fmf.matrix_to_quat(fmf.quat_to_matrix([0.02 * math.sin(t), 0.0, math.sin(yaw / 2), math.cos(yaw / 2)]))
        rows.append((f"{100 + t:.6f}", pos + list(q)))
    return rows


def transformed(rows, r=R_TRUE, t=T_TRUE):
    out = []
    for stamp, v in rows:
        q = fmf.matrix_to_quat(r @ fmf.quat_to_matrix(v[3:]))
        out.append((stamp, list(r @ np.array(v[:3]) + t) + list(q)))
    return out


def write_tum(path, rows, header=("# a header",)):
    with open(path, "w") as handle:
        handle.write("\n".join(header) + "\n")
        for stamp, v in rows:
            handle.write(stamp + " " + " ".join(f"{x:.9f}" for x in v) + "\n")


def run(tmp_path, est, gt, *extra):
    write_tum(tmp_path / "est.txt", est)
    write_tum(tmp_path / "gt.txt", gt)
    code = fmf.main(["--est", str(tmp_path / "est.txt"), "--gt", str(tmp_path / "gt.txt"), "--out", str(tmp_path / "f.json"), *extra])
    frame = json.load(open(tmp_path / "f.json")) if (tmp_path / "f.json").exists() else None
    return code, frame


def test_a_known_transform_is_recovered(tmp_path):
    gt = world_trajectory()
    code, frame = run(tmp_path, transformed(gt), gt)
    assert code == 0 and frame["matched"] == 200
    q = frame["T_map_world"]["quaternion_xyzw"]
    assert np.allclose(fmf.quat_to_matrix(q), R_TRUE, atol=1e-8)
    assert np.allclose(frame["T_map_world"]["translation"], T_TRUE, atol=1e-8)
    # acos near 1 moves in steps of about 1e-6 deg (1.7e-6 was seen on one machine), so the angle cannot be tested finer
    assert frame["residual"]["translation_max_m"] < 1e-8 and frame["residual"]["rotation_max_deg"] < 1e-5
    # the first pose alone gives the same transform here; |t| is the norm of the translation; the tilt is the z axes' angle
    assert np.allclose(frame["T_map_world_first_pose"]["translation"], T_TRUE, atol=1e-6)
    assert frame["translation_norm_m"] == pytest.approx(float(np.linalg.norm(T_TRUE)))
    assert frame["tilt_deg"] == pytest.approx(math.degrees(math.acos(R_TRUE[2, 2])))
    assert frame["yaw_deg"] == pytest.approx(math.degrees(math.atan2(R_TRUE[1, 0], R_TRUE[0, 0])))


def test_a_mirrored_set_still_gives_a_proper_rotation():
    rng = np.random.default_rng(1)
    src = rng.normal(size=(50, 3))
    r, _ = fmf.kabsch(src, src * np.array([1.0, 1.0, -1.0]))
    assert np.linalg.det(r) == pytest.approx(1.0)


def test_the_residuals_are_those_of_the_misfit_and_the_gate_fails_above_its_limits(tmp_path):
    gt = world_trajectory()
    est = transformed(gt)
    bad = [list(v) for _, v in est]
    bad[100][0] += 0.5  # one pose 0.5 m off
    est = [(s, b) for (s, _), b in zip(est, bad)]
    code, frame = run(tmp_path, est, gt)
    assert code == 1 and not frame["gate"]["passed"]
    assert frame["gate"]["failed"] == ["translation rmse", "translation max"]
    assert 0.3 < frame["residual"]["translation_max_m"] < 0.5
    assert 0.02 < frame["residual"]["translation_rmse_m"] < 0.05
    (tmp_path / "f.json").unlink()
    code, frame = run(tmp_path, est, gt, "--max-rmse", "0.1", "--max-max", "1.0")  # the limits are the options'
    assert code == 0 and frame["gate"]["passed"]


def test_a_map_frame_close_to_the_world_frame_fails_the_translation_guard(tmp_path):
    gt = world_trajectory()
    code, frame = run(tmp_path, transformed(gt, np.eye(3), np.array([0.3, 0.2, 0.1])), gt)
    assert code == 1 and frame["gate"]["failed"] == ["translation norm"] and frame["translation_norm_m"] < 1.0
    (tmp_path / "f.json").unlink()
    assert run(tmp_path, transformed(gt, np.eye(3), np.array([0.3, 0.2, 0.1])), gt, "--min-t", "0.1")[0] == 0


def test_stamps_match_within_the_tolerance_only(tmp_path):
    gt = world_trajectory()
    est = [(f"{float(s) + 0.004:.6f}", v) for s, v in transformed(gt)]
    code, frame = run(tmp_path, est, gt)
    assert frame["matched"] == 200
    (tmp_path / "f.json").unlink()
    est = [(f"{float(s) + 0.006:.6f}", v) for s, v in transformed(gt)]
    code, frame = run(tmp_path, est, gt)
    assert code == 2 and frame is None  # no pose matches: an error, not a fit
    # a trajectory with gaps: only the poses that have a partner count
    sparse = transformed(gt)[::3]
    code, frame = run(tmp_path, sparse, gt)
    assert code == 0 and frame["matched"] == len(sparse) and frame["est_poses"] == len(sparse) and frame["gt_poses"] == 200


def test_inputs_are_hashed_and_an_existing_output_is_refused(tmp_path):
    gt = world_trajectory()
    code, frame = run(tmp_path, transformed(gt), gt)
    assert frame["inputs"]["est_sha256"] == hashlib.sha256((tmp_path / "est.txt").read_bytes()).hexdigest()
    assert frame["inputs"]["gt_sha256"] == hashlib.sha256((tmp_path / "gt.txt").read_bytes()).hexdigest()
    assert run(tmp_path, transformed(gt), gt)[0] == 2  # f.json exists


def test_apply_then_the_inverse_returns_the_input_and_keeps_stamps_and_header(tmp_path):
    gt = world_trajectory()
    run(tmp_path, transformed(gt), gt)
    out = tmp_path / "map_frame_gt.txt"
    assert fmf.main(["--frame", str(tmp_path / "f.json"), "--apply", str(tmp_path / "gt.txt"), str(out)]) == 0
    text = out.read_text().splitlines()
    assert text[0] == "# a header" and [l.split()[0] for l in text[1:]] == [s for s, _ in gt]
    assert all(len(l.split()[1].split(".")[1]) == 9 for l in text[1:])  # nine decimals
    header, applied = fmf.read_tum(str(out))
    assert header == ["# a header"]
    # applying the transform of the mapper's trajectory to the ground truth gives that trajectory
    assert np.allclose([v for _, v in applied], [v for _, v in transformed(gt)], atol=2e-9)
    # the inverse: the transform that takes the map frame back, applied to the result, returns the input
    r_inv = R_TRUE.T
    inverse = {"T_map_world": {"quaternion_xyzw": list(fmf.matrix_to_quat(r_inv)), "translation": list(-r_inv @ T_TRUE)}}
    back = [(s, v) for s, v in applied]
    for (s0, v0), line in zip(gt, fmf.apply_transform(inverse, back)):
        v = [float(x) for x in line.split()[1:]]
        assert np.allclose(v[:3], v0[:3], atol=1e-8)
        assert abs(abs(np.dot(v[3:], v0[3:])) - 1.0) < 1e-8


def test_the_ate_is_the_same_in_both_frames(tmp_path):
    gt = world_trajectory()
    rng = np.random.default_rng(3)
    est = [(s, [x + rng.normal(0, 0.01) if k < 3 else x for k, x in enumerate(v)]) for s, v in gt]
    run(tmp_path, transformed(gt), gt)
    frame = json.load(open(tmp_path / "f.json"))
    def ate(a, b):
        return math.sqrt(np.mean([np.sum((np.array(x[1][:3]) - np.array(y[1][:3])) ** 2) for x, y in zip(a, b)]))
    def moved(rows):
        return [(s, [float(x) for x in line.split()[1:]]) for (s, _), line in zip(rows, fmf.apply_transform(frame, rows))]
    assert ate(est, gt) == pytest.approx(ate(moved(est), moved(gt)), abs=1e-6)


@pytest.mark.parametrize("argv", [
    [], ["--est", "a"], ["--est", "a", "--gt", "b"], ["--frame", "f"], ["--frame", "f", "--est", "a", "--apply", "x", "y"],
    ["--est", "a", "--gt", "b", "--out", "c", "--tolerance", "0"], ["--est", "a", "--gt", "b", "--out", "c", "--max-max", "-1"],
    ["--est", "a", "--gt", "b", "--out", "c", "--apply", "x"]])
def test_bad_arguments_are_refused(argv):
    with pytest.raises(SystemExit) as stop:
        fmf.main(argv)
    assert stop.value.code == 2


def test_malformed_input_is_an_error_with_the_line(tmp_path, capsys):
    gt = world_trajectory()
    write_tum(tmp_path / "gt.txt", gt)
    (tmp_path / "est.txt").write_text("1.0 0 0 0 0 0 0\n")  # seven fields
    assert fmf.main(["--est", str(tmp_path / "est.txt"), "--gt", str(tmp_path / "gt.txt"), "--out", str(tmp_path / "f.json")]) == 2
    assert "est.txt:1" in capsys.readouterr().err
    (tmp_path / "est.txt").write_text("1.0 0 0 0 0 0 0 2\n")  # not a unit quaternion
    assert fmf.main(["--est", str(tmp_path / "est.txt"), "--gt", str(tmp_path / "gt.txt"), "--out", str(tmp_path / "f.json")]) == 2
    (tmp_path / "est.txt").write_text("1.0 0 0 nan 0 0 0 1\n")
    assert fmf.main(["--est", str(tmp_path / "est.txt"), "--gt", str(tmp_path / "gt.txt"), "--out", str(tmp_path / "f.json")]) == 2


def test_a_mapper_pose_without_a_ground_truth_partner_fails_the_gate(tmp_path):
    gt = world_trajectory()
    est = transformed(gt)
    code, frame = run(tmp_path, est, gt[:150])  # a ground truth that ends early
    assert code == 1 and frame["gate"]["failed"] == ["unmatched poses"]
    assert frame["gate"]["matched"] == 150 and frame["gate"]["est_poses"] == 200 and not frame["gate"]["all_est_matched"]
    (tmp_path / "f.json").unlink()
    code, frame = run(tmp_path, est, gt[:80] + gt[120:])  # a gap in the middle
    assert code == 1 and frame["gate"]["failed"] == ["unmatched poses"] and frame["gate"]["matched"] == 160
    (tmp_path / "f.json").unlink()
    code, frame = run(tmp_path, est, gt[:100] + gt[101:])  # a single pose missing
    assert code == 1 and frame["gate"]["failed"] == ["unmatched poses"] and frame["gate"]["matched"] == 199
    (tmp_path / "f.json").unlink()
    code, frame = run(tmp_path, est, gt)
    assert code == 0 and frame["gate"]["all_est_matched"]


def test_apply_warns_when_the_gate_did_not_pass_and_refuses_a_file_that_is_not_an_object(tmp_path, capsys):
    gt = world_trajectory()
    write_tum(tmp_path / "in.txt", gt)
    frame = {"T_map_world": {"translation": [0, 0, 0], "quaternion_xyzw": [0, 0, 0, 1]}, "gate": {"passed": False}}
    (tmp_path / "f.json").write_text(json.dumps(frame))
    assert fmf.main(["--frame", str(tmp_path / "f.json"), "--apply", str(tmp_path / "in.txt"), str(tmp_path / "o1.txt")]) == 0
    assert "warning" in capsys.readouterr().err
    frame["gate"]["passed"] = True
    (tmp_path / "f.json").write_text(json.dumps(frame))
    assert fmf.main(["--frame", str(tmp_path / "f.json"), "--apply", str(tmp_path / "in.txt"), str(tmp_path / "o2.txt")]) == 0
    assert "warning" not in capsys.readouterr().err
    (tmp_path / "f.json").write_text("[1, 2]")
    assert fmf.main(["--frame", str(tmp_path / "f.json"), "--apply", str(tmp_path / "in.txt"), str(tmp_path / "o3.txt")]) == 2
    assert "not a JSON object" in capsys.readouterr().err
