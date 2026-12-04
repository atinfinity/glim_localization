"""frame_signals.py: classes, zero-flag shares and criterion S on synthetic runs against a reference."""
import json
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import frame_signals as fs  # noqa: E402

N = 120  # frames per run, 10 Hz; the reference moves along x at 1 m/s with the identity orientation


def write_run(path, frame, code=0, log="", n=N, shift=0.0, dropped=0, summary=None):
    """frame(i) -> (offset along y [m], yaw [deg], state, inlier_ratio, residual, map_conditioning); the first `dropped` rows have no pose."""
    path.mkdir(parents=True)
    rows, poses = ["stamp_ns,result,state,inlier_ratio,residual,map_conditioning"], []
    for i in range(n):
        (dy, yaw, state, ratio, res, cond), t = frame(i), i / 10 + shift
        rows.append(f"{round(t * 1e9)},{'dropped' if i < dropped else 'estimated'},{state},{ratio},{res},{cond}")
        if i < dropped:
            continue
        poses.append(f"{t:.9f} {i / 10} {dy} 0 0 0 {math.sin(math.radians(yaw) / 2)} {math.cos(math.radians(yaw) / 2)}")
    for name, text in (("frames.csv", "\n".join(rows) + "\n"), ("traj_localization.txt", "\n".join(poses) + "\n"), ("exit_code", f"{code}\n"), ("replay.log", log)):
        (path / name).write_text(text)
    if summary:
        (path / "summary.json").write_text(json.dumps({"init_search": summary}))


RIGHT = lambda i: (0.0, 0.0, "TRACKING", 0.9 + i / 1000, 0.01, 0.2)  # noqa: E731
OFF = lambda i: (3.0, 0.0, "TRACKING", 0.5, 0.01, 0.2)  # noqa: E731  ratio below every right frame
FLIP = lambda i: (0.0, 180.0, "TRACKING", 0.95, 0.01, 0.2)  # noqa: E731  in place: only the rotation term


def report(tmp_path, capsys, runs, extra=()):
    (tmp_path / "ref.txt").write_text("".join(f"{i / 10:.9f} {i / 10} 0 0 0 0 0 1\n" for i in range(N)))
    for name, frame, *rest in runs:
        write_run(tmp_path / name, frame, *rest)
    status = fs.main(["--gt", str(tmp_path / "ref.txt"), "--plot-dir", str(tmp_path / "plots"), *extra] + [str(tmp_path / r[0]) for r in runs])
    return status, capsys.readouterr().out


@pytest.mark.parametrize("pos, rot, rotation, expected", [
    (0.49, 4.99, True, "right"), (0.5, 0.0, True, "between"), (0.0, 5.0, True, "between"),
    (2.0, 0.0, True, "between"), (2.01, 0.0, True, "wrong"), (0.0, 30.0, True, "between"),
    (0.0, 30.01, True, "wrong"), (0.0, 180.0, False, "right"), (2.01, 0.0, False, "wrong"),
])
def test_classify_boundaries(pos, rot, rotation, expected):
    assert fs.classify(pos, rot, rotation) == expected


def test_rotation_error():
    assert fs.rot_deg((0, 0, 0, 1), (0, 0, 1, 0)) == pytest.approx(180.0)
    assert fs.rot_deg((0, 0, 0, 1), (0, 0, -math.sin(0.25), -math.cos(0.25))) == pytest.approx(math.degrees(0.5))
    assert fs.rot_deg((0, 0, 0, 2), (0, 0, math.sin(0.25), math.cos(0.25))) == pytest.approx(math.degrees(0.5))  # normalised


def test_right_blind_and_flip_undetermined_on_too_few_right_frames(tmp_path, capsys):
    status, out = report(tmp_path, capsys, [("exact_nosearch", RIGHT), ("t4_nosearch", OFF), ("yaw180_nosearch", FLIP)])
    assert status == 0
    assert "exact_nosearch: outcome completed, exit 0, search none; estimated 120 of 120 rows (TRACKING 120, DEGRADED 0, LOST 0); ATE rmse 0.0000 m over 120 paired" in out
    assert "yaw180_nosearch: right 0, between 0, wrong 120, unpaired 0; blind frames 120 (blind run)" in out
    assert "CRITERION S: undetermined (120 right TRACKING frames < 200)" in out
    assert "A1 gate (E): passes: exact_nosearch estimated 120 of 120 tail frames (120 rows; tail from the most frames.csv rows of any run), ATE rmse 0.0000 m" in out
    assert "  ratio: pooled 120 of 240 (50.0 %); per blind run t4_nosearch 120 of 120 (100.0 %); yaw180_nosearch 0 of 120 (0.0 %)" in out
    # Without the rotation term the flip in place is right
    pos_only = out.split("position-only")[1]
    assert "yaw180_nosearch: right 120, between 0, wrong 0, unpaired 0; blind frames 0" in pos_only
    assert "blind runs 1: t4_nosearch" in pos_only
    assert "exact_nosearch: estimated frames 120, nan 0, below 0.03: 0 of 120 (0.0 %)" in out
    assert (tmp_path / "plots" / "map_conditioning_exact_nosearch.svg").is_file()


@pytest.mark.parametrize("flagged, expected", [(120, "holds (by ratio, ratio OR residual)"), (119, "does not hold")])
def test_s_at_fifty_percent(tmp_path, capsys, flagged, expected):
    # Pooled: blind run t4 flags `flagged` frames, the flip none, out of 240; per run: 1 of 2 blind runs reach 50 %
    off = lambda i: OFF(i) if i < flagged else (3.0, 0.0, "TRACKING", 0.95, 0.01, 0.2)  # noqa: E731
    _, out = report(tmp_path, capsys, [("exact_nosearch", RIGHT), ("near_nosearch", RIGHT), ("t4_nosearch", off), ("yaw180_nosearch", FLIP)])
    assert f"CRITERION S: {expected}" in out
    assert "zero-flag thresholds: inlier_ratio < 0.9, residual > 0.01, map_conditioning < 0.2" in out
    assert "map_conditioning interquartile range (prediction 5): right TRACKING 0.2 to 0.2; blind 0.2 to 0.2" in out


def test_per_run_condition_needs_half_of_the_blind_runs(tmp_path, capsys):
    # Pooled 120 of 150 flagged, but only 1 of 4 blind runs reaches 50 % (three short flips of 10 frames)
    flip10 = lambda i: FLIP(i) if i < 10 else RIGHT(i)  # noqa: E731
    runs = [("exact_nosearch", RIGHT), ("t4_nosearch", OFF), ("f1", flip10), ("f2", flip10), ("f3", flip10)]
    _, out = report(tmp_path, capsys, runs)
    assert "  ratio: pooled 120 of 150 (80.0 %)" in out and "CRITERION S: does not hold" in out


def test_blind_run_pairing_nan_and_outcomes(tmp_path, capsys):
    nine = lambda i: (3.0, 0.0, "TRACKING", 0.5, 0.01, 0.6) if i < 9 else RIGHT(i)  # noqa: E731
    ten = lambda i: OFF(i) if i < 10 else RIGHT(i)  # noqa: E731
    cond = lambda i: (0.0, 0.0, "TRACKING", 0.95, "nan", "nan" if i < 2 else 0.02 if i < 32 else 0.5)  # noqa: E731
    nan_ratio = lambda i: (3.0, 0.0, "TRACKING", "nan", 0.01, 0.2)  # noqa: E731
    rejected = "[error] initial pose search (yaw grid) at 1.000 s rejected the given pose: best inlier ratio 0.4\n"
    accepted = "[info] initial pose search (yaw grid) at 1.000 s: accepted a yaw correction of 180.0 deg with inlier ratio {} (runner-up 0.300 at 0.0 deg)\n"
    status, out = report(tmp_path, capsys, [
        ("exact_nosearch", RIGHT), ("a9", nine), ("b10", ten, 0, accepted.format("0.111"), N, 0.0, 0, {"result": "accepted", "score": 0.61234}),
        ("exact_search", cond), ("late", RIGHT, 0, "", N, 0.0095), ("later", RIGHT, 0, "", N, 0.0105), ("edge", RIGHT, 0, "", N, 0.01),
        ("rej", RIGHT, 1, rejected, 0), ("rej3", RIGHT, 3, rejected, 0), ("crash", OFF, 134), ("nanr", nan_ratio, 0, "", 5),
        ("lost", RIGHT, 1, accepted.format("0.512") + "the localization is LOST at frame"), ("diverged", OFF, 1, "the estimate diverged at frame 40"),
        ("crash_lost", RIGHT, 134, "the localization is LOST at frame"), ("exact_void", RIGHT, 134),
    ])
    assert "a9: right 111, between 0, wrong 9, unpaired 0; blind frames 9\n" in out
    assert "b10: right 110, between 0, wrong 10, unpaired 0; blind frames 10 (blind run)" in out
    assert "late: right 120, between 0, wrong 0, unpaired 0" in out
    assert "later: right 0, between 0, wrong 0, unpaired 120" in out
    # Paired up to exactly 0.01 s: the frames whose stamp difference rounds above it are unpaired
    diffs = [abs(float(f"{i / 10 + 0.01:.9f}") - float(f"{i / 10:.9f}")) for i in range(N)]
    unpaired = sum(1 for d in diffs if d > 0.01)
    assert 0.01 in diffs and f"edge: right {N - unpaired}, between 0, wrong 0, unpaired {unpaired};" in out
    assert "rej: outcome rejected, exit 1, search [error] initial pose search" in out
    assert "rej3: outcome rejected, exit 3, search [error] initial pose search" in out
    assert "crash: outcome exit134 (VOID), exit 134" in out and "crash: right" not in out
    assert "diverged: outcome exit1 (VOID), exit 1" in out and "diverged: right" not in out
    assert "crash_lost: outcome exit134 (VOID), exit 134" in out
    assert "exact_void: estimated frames" not in out  # item 3 covers valid runs only
    assert "lost: outcome lost, exit 1, search accepted score 0.512 (replay.log);" in out
    assert "b10: outcome completed, exit 0, search accepted score 0.6123;" in out
    assert "  ratio: pooled 19 of 24 (79.2 %)" in out  # a NaN ratio never flags
    assert "; blind 0.2 to 0.6" in out  # the interquartile range pools every blind frame
    assert "exact_search: estimated frames 120, nan 2, below 0.03: 30 of 120 (25.0 %) of the estimated frames, 30 of 118 (25.4 %)" in out
    assert "residual n=0 nan=120" in out
    assert "CRITERION S: undetermined (1 blind runs < 2; 24 blind frames < 100)" in out and status == 0


def test_state_filters_and_settle(tmp_path, capsys):
    deg_wrong = lambda i: (3.0, 0.0, "DEGRADED", 0.5, 0.01, 0.2)  # noqa: E731
    deg_right = lambda i: (0.0, 0.0, "DEGRADED", 0.1, 0.01, 0.2)  # noqa: E731
    _, out = report(tmp_path, capsys, [("exact_nosearch", RIGHT), ("near_nosearch", RIGHT, 0, "", N, 0.0, 5), ("dw", deg_wrong), ("dr", deg_right)])
    assert "dw: right 0, between 0, wrong 120, unpaired 0; blind frames 0\n" in out
    assert "near_nosearch: outcome completed, exit 0, search none; estimated 115 of 120 rows" in out
    assert "right TRACKING frames 235, blind frames 0, blind runs 0" in out.split("## Secondary")[0]
    assert "zero-flag thresholds: inlier_ratio < 0.9," in out
    # 3 s from the first frames.csv row (a dropped one for near_nosearch): frames 30 to 119 of both runs
    assert "right TRACKING frames 180, blind frames 0" in out.split("first frames.csv row of the run")[1]


def test_map_conditioning_does_not_decide_s(tmp_path, capsys):
    low = lambda dy, yaw: lambda i: (dy, yaw, "TRACKING", 0.95, 0.01, 0.1)  # noqa: E731
    _, out = report(tmp_path, capsys, [("exact_nosearch", RIGHT), ("near_nosearch", RIGHT), ("t4_nosearch", low(3.0, 0.0)), ("yaw180_nosearch", low(0.0, 180.0))])
    assert "  map_conditioning (descriptive): pooled 240 of 240 (100.0 %)" in out and "CRITERION S: does not hold" in out


@pytest.mark.parametrize("exact, extra, gate", [
    (lambda i: (0.045, 0.0, "TRACKING", 0.95, 0.01, 0.2), (), "A1 gate (E): passes: exact_nosearch estimated 120 of 120 tail frames (120 rows; "),
    (lambda i: (0.055, 0.0, "TRACKING", 0.95, 0.01, 0.2), (), "A1 VOID: exact_nosearch estimated 120 of 120 tail frames (120 rows; "),
    (RIGHT, ("--tail-frames", "121"), "A1 VOID: exact_nosearch estimated 120 of 121 tail frames (120 rows; tail from --tail-frames), ATE rmse 0.0000 m"),
    ((RIGHT, 0, "", N, 0.0, 1), (), "A1 VOID: exact_nosearch estimated 119 of 120 tail frames"),
    ((RIGHT, 1, "the estimate diverged"), (), "A1 VOID: exact_nosearch estimated 120 of 120"),
    ((lambda i: (0.05, 0.0, "TRACKING", 0.95, 0.01, 0.2), 0, "", 1), ("--tail-frames", "1"), "A1 VOID: exact_nosearch estimated 1 of 1 tail frames (1 rows; tail from --tail-frames), ATE rmse 0.0500 m"),
    (None, (), "A1 VOID: exact_nosearch is missing"),
])
def test_a1_gate(tmp_path, capsys, exact, extra, gate):
    runs = [("near_nosearch", RIGHT)] + ([] if exact is None else [("exact_nosearch", *(exact if isinstance(exact, tuple) else (exact,)))])
    status, out = report(tmp_path, capsys, runs, extra)
    assert gate in out
    if "passes" in gate:
        assert status == 0 and "CRITERION S: undetermined" in out
    else:  # rule E: nothing of the other runs, only exact_nosearch's line and the gate line
        lines = out.splitlines()
        assert status == 1 and lines[-1].startswith(gate) and len(lines) == (1 if exact is None else 2), out
        assert exact is None or lines[0].startswith("exact_nosearch: outcome ")
        assert not (tmp_path / "plots").exists()


GOLDEN_SHA256 = "bd28137fe23697b7124521c9298c142a311c0aa67fa6b9d30864f4c79e811a73"  # the report of the unextended script (before the tunnel options) on the fixture below


def test_default_report_is_unchanged(tmp_path, capsys):
    # The OS1-128 report must stay byte-reproducible: no new option changes the output without it
    import hashlib
    ten = lambda i: OFF(i) if i < 10 else RIGHT(i)  # noqa: E731
    cond = lambda i: (0.0, 0.0, "TRACKING", 0.95, 0.01, "nan" if i < 2 else 0.02 if i < 32 else 0.5)  # noqa: E731
    near = lambda i: (0.6, 1.0, "TRACKING", 0.9, 0.02, 0.1)  # noqa: E731  between with the default limit
    _, out = report(tmp_path, capsys, [("exact_nosearch", RIGHT), ("near_nosearch", near), ("t4_nosearch", OFF), ("b10", ten),
                                       ("exact_search", cond), ("yaw180_nosearch", FLIP), ("rej", RIGHT, 1, "initial pose search (g) at 1 s rejected the given pose\n", 0)])
    assert hashlib.sha256(out.replace(str(tmp_path), "TMP").encode()).hexdigest() == GOLDEN_SHA256, out
