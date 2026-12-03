"""blind.py: counts the runs that say TRACKING while more than 2 m off, on a small synthetic suite."""
import json
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import blind  # noqa: E402

STAMPS = [i / 10 for i in range(61)]  # 10 Hz, 0 to 6 s, ground truth at 1 m/s along x


def write_run(suite, name, x_offset, data="/data/a"):
    """One run: an estimate at the ground truth plus x_offset(t), every frame TRACKING."""
    run = suite / "runs" / name
    run.mkdir(parents=True)
    rows = ["stamp_ns,result,state,inlier_ratio,residual"]
    poses = []
    for t in STAMPS:
        rows.append(f"{round(t * 1e9)},estimated,TRACKING,0.95,0.01")
        poses.append(f"{t:.9f} {t + x_offset(t):.9f} 0 1 0 0 0 1")
    (run / "frames.csv").write_text("\n".join(rows) + "\n")
    (run / "traj_localization.txt").write_text("\n".join(poses) + "\n")
    (run / "replay_args.json").write_text(json.dumps({"argv": ["replay", "--data", data, "--out", str(run)]}))


@pytest.fixture
def suite(tmp_path):
    (tmp_path / "gt.txt").write_text("".join(f"{t:.9f} {t:.9f} 0 1 0 0 0 1\n" for t in STAMPS))
    s = tmp_path / "suite"
    records = []
    for name, outcome, offset in [
        ("good", "pass", lambda t: 0.0),
        ("pose_t3_yaw45_nosearch", "inaccurate", lambda t: 3.0),  # Blind for all 61 frames
        ("short", "lost", lambda t: 3.0 if t < 0.45 else 0.0),  # 5 frames off: below the 10 of a blind run
    ]:
        write_run(s, name, offset)
        records.append({"name": name, "outcome": outcome, "group": "pose", "yaw_search": False,
                        "translation_m": 3.0, "yaw_deg": 45.0})
    (s / "results.json").write_text(json.dumps({"results": records}))
    return tmp_path


def test_counts(suite, capsys):
    assert blind.main(["--gt", str(suite / "gt.txt"), str(suite / "suite")]) == 0
    out = capsys.readouterr().out
    assert "[1] blind runs: 1 of 3; without search 1, with search 0" in out
    assert "[1] outcome classes among blind runs: inaccurate 1" in out
    assert "[1] runs with 1..9 such frames (not blind): 1 short(5)" in out
    assert "[2] blind runs flagged by 5 consecutive TRACKING frames > 5.0 m/s: 0 of 1 (0.0 %)" in out
    assert "[3] good frames: 61; blind frames: 61" in out
    assert "## [4] pose_t3_yaw45_nosearch under suite" in out
    assert "outcome inaccurate, blind True (61 frames)" in out


def test_runs_must_share_one_dataset(suite):
    write_run(suite / "suite", "other", lambda t: 0.0, data="/data/b")
    with pytest.raises(SystemExit, match="2 datasets"):
        blind.main(["--gt", str(suite / "gt.txt"), str(suite / "suite")])
