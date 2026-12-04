"""blind.py: counts the runs that say TRACKING while more than 2 m off, on a small synthetic suite."""
import json
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import blind  # noqa: E402

STAMPS = [i / 10 for i in range(61)]  # 10 Hz, 0 to 6 s, ground truth at 1 m/s along x


def first(n, offset, state="TRACKING"):
    """The first n frames are offset sideways (along y) and in the given state; the rest are right and TRACKING."""
    return lambda i: (offset, state) if i < n else (0.0, "TRACKING")


# (name, outcome, frames). The offset is along y, so the error is exactly the offset.
RUNS = [
    ("good", "pass", first(0, 0.0)),
    ("pose_t3_yaw45_nosearch", "inaccurate", first(61, 3.0)),  # Blind for all 61 frames
    ("short", "lost", first(5, 3.0)),  # 5 frames off: below the 10 of a blind run
    ("b10", "inaccurate", first(10, 2.1)),  # Exactly 10 frames just above 2 m: blind
    ("b9", "lost", first(9, 2.1)),  # 9 frames: not blind
    ("n19", "lost", first(10, 1.9)),  # Below 2 m: not counted
    ("n20", "lost", first(10, 2.0)),  # Exactly 2 m: not counted (error > 2 m)
    ("degraded", "lost", first(10, 3.0, "DEGRADED")),  # Off, but not TRACKING: not counted
]


def write_run(suite, name, frame, data="/data/a"):
    """One run: frame(i) gives the offset from the ground truth and the state of frame i."""
    run = suite / "runs" / name
    run.mkdir(parents=True)
    rows = ["stamp_ns,result,state,inlier_ratio,residual"]
    poses = []
    for i, t in enumerate(STAMPS):
        offset, state = frame(i)
        rows.append(f"{round(t * 1e9)},estimated,{state},0.95,0.01")
        poses.append(f"{t:.9f} {t:.9f} {offset} 1 0 0 0 1")
    (run / "frames.csv").write_text("\n".join(rows) + "\n")
    (run / "traj_localization.txt").write_text("\n".join(poses) + "\n")
    (run / "replay_args.json").write_text(json.dumps({"argv": ["replay", "--data", data, "--out", str(run)]}))


@pytest.fixture
def suite(tmp_path):
    (tmp_path / "gt.txt").write_text("".join(f"{t:.9f} {t:.9f} 0 1 0 0 0 1\n" for t in STAMPS))
    s = tmp_path / "suite"
    records = []
    for name, outcome, frame in RUNS:
        write_run(s, name, frame)
        records.append({"name": name, "outcome": outcome, "group": "pose", "yaw_search": False,
                        "translation_m": 3.0, "yaw_deg": 45.0})
    (s / "results.json").write_text(json.dumps({"results": records}))
    return tmp_path


def test_counts(suite, capsys):
    assert blind.main(["--gt", str(suite / "gt.txt"), str(suite / "suite")]) == 0
    out = capsys.readouterr().out
    assert "[1] blind runs: 2 of 8; without search 2, with search 0\n" in out
    assert "[1] outcome classes among blind runs: inaccurate 2\n" in out
    blind_runs = [line.split()[0] for line in out.split("[1] blind runs (name")[1].split("[1] runs with")[0].splitlines()[1:]]
    assert blind_runs == ["b10", "pose_t3_yaw45_nosearch"]
    assert "[1] runs with 1..9 such frames (not blind): 2 b9(9) short(5)\n" in out
    assert "[2] blind runs flagged by 5 consecutive TRACKING frames > 5.0 m/s: 0 of 2 (0.0 %)" in out
    assert "[3] good frames: 61; blind frames: 71\n" in out
    assert "## [4] pose_t3_yaw45_nosearch under suite" in out
    assert "outcome inaccurate, blind True (61 frames)" in out


def test_runs_must_share_one_dataset(suite):
    write_run(suite / "suite", "other", first(0, 0.0), data="/data/b")
    with pytest.raises(SystemExit, match="2 datasets"):
        blind.main(["--gt", str(suite / "gt.txt"), str(suite / "suite")])


def test_suites_with_the_same_name_keep_their_path(suite, capsys):
    other = suite / "other"
    other.mkdir()
    os.symlink(suite / "suite", other / "suite")
    assert blind.main(["--gt", str(suite / "gt.txt"), str(suite / "suite"), str(other / "suite")]) == 0
    out = capsys.readouterr().out
    assert f"## {suite / 'suite'}\n" in out and f"## {other / 'suite'}\n" in out
