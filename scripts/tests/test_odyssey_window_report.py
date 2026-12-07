"""odyssey_window_report.py: window frames, moving limit, gate E, criterion A and S on synthetic sweeps."""
import io
import os
import sys
from contextlib import redirect_stdout

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import frame_signals as fs  # noqa: E402
import odyssey_window_report as wr  # noqa: E402

EXACT, NEAR = "exact_nosearch@w", "near_nosearch@w"
LINEAR = lambda i: i / 10  # noqa: E731  1 m/s
STAND = lambda i: i / 10 if i < 40 else 4.0 if i < 60 else 4.0 + (i - 60) / 10  # noqa: E731  standing for frames 41 to 59 (with 0.5 m in 1 s)
GOOD = lambda i: (0.0, "TRACKING", 0.9)  # noqa: E731


def frames(wrong=(), degraded=(), ratio=0.9, dy=3.0):
    """Frame i of a run: wrong (3 m off, TRACKING) or degraded (right, DEGRADED) for the indices given."""
    return lambda i: (dy if i in wrong else 0.0, "DEGRADED" if i in degraded else "TRACKING", ratio)


def write_sweep(root, name, t0, runs, n=220, ref=LINEAR):
    """runs: label -> frame fn, or (frame fn, exit code, log, rows). The reference is x = ref(i) at 10 Hz from t0."""
    sweep = root / name
    (sweep / "align").mkdir(parents=True)
    (sweep / "align" / "traj_gt_map.txt").write_text("".join(f"{t0 + i / 10:.9f} {ref(i)} 0 0 0 0 0 1\n" for i in range(n)))
    tsv = ["label\tdir"]
    for label, spec in runs.items():
        fn, code, log, rows = spec if isinstance(spec, tuple) else (spec, 0, "", n)
        d = sweep / "runs" / label
        d.mkdir(parents=True)
        csv, poses = ["stamp_ns,result,state,inlier_ratio,residual,map_conditioning"], []
        for i in range(rows):
            dy, state, ratio = fn(i)
            t = t0 + i / 10
            csv.append(f"{round(t * 1e9)},estimated,{state},{ratio},0.01,0.2")
            poses.append(f"{t:.9f} {ref(i)} {dy} 0 0 0 0 1")
        for file, text in (("frames.csv", csv), ("traj_localization.txt", poses)):
            (d / file).write_text("\n".join(text) + "\n")
        (d / "exit_code").write_text(f"{code}\n")
        (d / "replay.log").write_text(log)
        tsv.append(f"{label}\truns/{label}")
    (sweep / "runs.tsv").write_text("\n".join(tsv) + "\n")
    return str(sweep), (t0 + 1.0, t0 + (n - 11) / 10)


def report(base, age=None, **over):
    opts = {"right-pos": 1.0, "gate-run": EXACT, "gate-ate": 0.6, "gate-right-share": 0.95, "moving": 0.5, "a-right": 5, "a-bad": 2, "a-ratio": 0.1, **over}
    argv = ["--base", base[0], "--base-window", *map(str, base[1])]
    if age:
        argv += ["--age", age[0], "--age-window", *map(str, age[1])]
    for k, v in opts.items():
        argv += [f"--{k}", str(v)]
    out = io.StringIO()
    with redirect_stdout(out):
        status = wr.main(argv)
    return status, out.getvalue()


def verdict(out, name="CRITERION A"):
    return next(line for line in out.splitlines() if line.startswith(name + ":"))


def a_case(tmp_path, age_fn, near_fn=GOOD, age_exit=0, age_n=220, base_ref=LINEAR):
    base = write_sweep(tmp_path, "base", 5000.0, {EXACT: GOOD, NEAR: near_fn}, ref=base_ref)
    age = write_sweep(tmp_path, "age", 90000.0, {EXACT: (age_fn, age_exit, "", age_n)})
    return report(base, age)


def test_moving_limit_and_window_bounds(tmp_path):
    exact = write_sweep(tmp_path / "e", "b", 5000.0, {EXACT: GOOD}, n=100, ref=lambda i: i / 16)  # 0.625 m in 1 s, exactly
    for limit, moving in ((0.625, 80), (0.626, 0)):  # the limit itself is moving
        assert f"N 80, moving {moving}, standing {80 - moving}" in report(exact, moving=limit)[1]
    base = write_sweep(tmp_path, "s", 5000.0, {EXACT: GOOD}, n=100, ref=STAND)
    assert "N 80, moving 61, standing 19" in report(base)[1]  # frames 10 and 89 (the limits) are in; 40 and 60 are exactly 0.5 m
    assert "N 79," in report((base[0], (base[1][0] + 0.01, base[1][1])))[1] and "N 79," in report((base[0], (base[1][0], base[1][1] - 0.01)))[1]


@pytest.mark.parametrize("name, spec, over, passes", [
    ("good", GOOD, {}, True),
    ("rows stop before TO", (GOOD, 0, "", 80), {}, False),
    ("94 percent right", frames(wrong=range(10, 15)), {"gate-ate": 1.0}, False),
    ("95 percent right", frames(wrong=range(10, 14)), {"gate-ate": 1.0}, True),
    ("ATE at the line", lambda i: (0.5, "TRACKING", 0.9), {"gate-ate": 0.5}, False),
    ("ATE below the line", lambda i: (0.5, "TRACKING", 0.9), {"gate-ate": 0.51}, True),
    ("void exit", (GOOD, 3, "", 100), {}, False),
])
def test_gate_e(tmp_path, name, spec, over, passes):
    base = write_sweep(tmp_path, "b", 5000.0, {EXACT: spec, NEAR: GOOD}, n=100)
    status, out = report(base, **over)
    assert status == (0 if passes else 1) and (f"Gate E: {'passes' if passes else 'VOID'}" in out), out
    assert ("CRITERION S" in out) == passes and ("## Runs" in out) == passes and (passes or NEAR not in out)


def test_one_missing_row_inside_the_window_is_void(tmp_path):
    base = write_sweep(tmp_path, "b", 5000.0, {EXACT: GOOD}, n=100)
    path = os.path.join(base[0], "runs", EXACT, "frames.csv")
    lines = open(path).read().splitlines()
    open(path, "w").write("\n".join(lines[:50] + lines[51:]) + "\n")
    traj = os.path.join(base[0], "runs", EXACT, "traj_localization.txt")
    rows = open(traj).read().splitlines()
    open(traj, "w").write("\n".join(rows[:49] + rows[50:]) + "\n")
    status, out = report(base)
    assert status == 1 and "Gate E: VOID" in out and "rows 79 and estimated 79 of 80" in out


def test_plots_headings_and_labels_of_both_sweeps(tmp_path):
    base = write_sweep(tmp_path, "b", 5000.0, {EXACT: GOOD, NEAR: GOOD})
    age = write_sweep(tmp_path, "a", 90000.0, {EXACT: GOOD}, n=180)  # another reference size
    status, out = report(base, age, **{"plot-dir": tmp_path / "plots"})
    assert status == 0 and sorted(os.listdir(tmp_path / "plots")) == [f"map_conditioning_{n}_{EXACT}.svg" for n in ("age", "base")]
    assert "N 200," in out and "N 160," in out and f"[base] {EXACT}" in out and f"[age] {EXACT}" in out
    assert out.index("## Criterion A") < out.index("right_share") < out.index("CRITERION A:")
    status, out = report(base, **{"gate-run": EXACT, "gate-ate": 0.0})
    assert status == 1 and f"{EXACT}: outcome completed, exit 0, search none" in out


def test_ratio_not_evaluated_and_no_other_line_is_undetermined(tmp_path):
    degraded = frames(degraded=range(220))  # right frames, but none TRACKING: no median ratio
    base = write_sweep(tmp_path, "b", 5000.0, {EXACT: degraded, NEAR: degraded})
    age = write_sweep(tmp_path, "a", 90000.0, {EXACT: degraded})
    assert verdict(report(base, age)[1]).startswith("CRITERION A: undetermined (median ratio not evaluated")


def test_a_duplicated_row_in_the_window_is_void(tmp_path):
    base = write_sweep(tmp_path, "b", 5000.0, {EXACT: GOOD}, n=100)
    for name, k in (("frames.csv", 51), ("traj_localization.txt", 50)):  # every frame is still estimated, but there are N + 1 rows
        path = os.path.join(base[0], "runs", EXACT, name)
        lines = open(path).read().splitlines()
        open(path, "w").write("\n".join(lines[:k] + [lines[k - 1]] + lines[k:]) + "\n")
    status, out = report(base)
    assert status == 1 and "Gate E: VOID" in out and "rows 81 and estimated 80 of 80" in out, out


@pytest.mark.parametrize("age_fn, expected", [
    (frames(wrong=range(10, 20)), "does not hold"),  # 10 of 200 frames: exactly 5.0 points
    (frames(wrong=range(10, 21)), "holds (by right_share)"),
    (frames(degraded=range(10, 14)), "does not hold"),  # 4 frames: exactly 2.0 points
    (frames(degraded=range(10, 15)), "holds (by bad_share)"),
    (frames(ratio=0.8), "does not hold"),  # exactly 0.10 lower
    (frames(ratio=0.79), "holds (by ratio_med)"),
    (frames(wrong=range(10, 12), degraded=range(20, 22), ratio=0.85), "does not hold"),
])
def test_criterion_a_lines_are_strict(tmp_path, age_fn, expected):
    status, out = a_case(tmp_path, age_fn)
    assert status == 0 and verdict(out) == f"CRITERION A: {expected}", out


def test_a_uses_the_reference_frame_count_not_the_estimated_one(tmp_path):
    status, out = a_case(tmp_path, GOOD, age_n=110)  # the age run's rows stop at frame 109: 100 of the 200 window frames are missing
    assert verdict(out).startswith("CRITERION A: holds (by right_share, bad_share") and "0.5000" in out, out


def test_a_guard_and_void_runs(tmp_path):
    status, out = a_case(tmp_path, frames(wrong=range(10, 30)), near_fn=frames(wrong=range(10, 21)))  # near is 5.5 points off exact
    assert verdict(out).startswith("CRITERION A: undetermined (guard") and "right_share" in verdict(out), out
    assert verdict(a_case(tmp_path / "x", frames(wrong=range(10, 30)), near_fn=frames(degraded=range(10, 15)))[1]).startswith("CRITERION A: undetermined (guard")
    assert verdict(a_case(tmp_path / "y", frames(wrong=range(10, 30)), near_fn=frames(ratio=0.79))[1]).startswith("CRITERION A: undetermined (guard")
    assert verdict(a_case(tmp_path / "z", frames(wrong=range(10, 30)), age_exit=3)[1]) == f"CRITERION A: undetermined (void run: {EXACT})"


def test_standing_frames_change_the_descriptive_table_not_the_verdict(tmp_path):
    base = write_sweep(tmp_path / "1", "b", 5000.0, {EXACT: GOOD, NEAR: GOOD}, n=740, ref=lambda i: min(i, 240) / 10)
    clean = write_sweep(tmp_path / "1", "a", 90000.0, {EXACT: GOOD}, n=740, ref=lambda i: min(i, 240) / 10)
    dirty = write_sweep(tmp_path / "2", "a", 90000.0, {EXACT: frames(wrong=range(300, 700), degraded=range(300, 700))}, n=740, ref=lambda i: min(i, 240) / 10)
    window = (5001.0, 5072.9)
    (_, a), (_, b) = report((base[0], window), (clean[0], (90001.0, 90072.9))), report((base[0], window), (dirty[0], (90001.0, 90072.9)))
    assert verdict(a) == verdict(b) == "CRITERION A: does not hold"
    assert a != b and a.split("(descriptive)")[1] != b.split("(descriptive)")[1]


def test_s_runs_on_moving_frames(tmp_path):
    runs = {EXACT: GOOD, NEAR: frames(wrong=range(10, 30))}
    base = write_sweep(tmp_path, "b", 5000.0, runs, n=100, ref=STAND)
    status, out = report(base)
    expected = io.StringIO()
    moving = [i for i in range(10, 90) if not 41 <= i <= 59]  # by hand
    cut = []
    for label in sorted(runs):
        ref = fs.read_tum(os.path.join(base[0], "align", "traj_gt_map.txt"))
        run = fs.load_run(label, os.path.join(base[0], "runs", label), ref, [p[0] for p in ref])
        cut.append(dict(run, frames=[run["frames"][i] for i in moving]))
    with redirect_stdout(expected):
        result = fs.section("Rule classes, moving window frames", cut, verdict=True, right_pos=1.0, iqr=False, pcts=fs.PCTS_TUNNEL)
    assert expected.getvalue() in out and verdict(out, "CRITERION S") == f"CRITERION S: {result}"


def test_bad_arguments_exit_2(tmp_path):
    base = write_sweep(tmp_path, "b", 5000.0, {EXACT: GOOD}, n=100)
    os.remove(os.path.join(base[0], "runs.tsv"))
    with pytest.raises(SystemExit) as exit_info:
        report(base)
    assert exit_info.value.code == 2
    base = write_sweep(tmp_path, "c", 5000.0, {EXACT: GOOD}, n=100)
    for call in (lambda: report((base[0], (1.0, 2.0))), lambda: report(base, **{"gate-run": "exact_search@w"}),
                 lambda: wr.main(["--base", base[0]])):
        with pytest.raises(SystemExit) as exit_info:
            call()
        assert exit_info.value.code == 2
    with pytest.raises(SystemExit) as exit_info:  # --age without --age-window
        wr.main(["--base", base[0], "--base-window", "5001", "5008", "--age", base[0]] + [x for k in ("right-pos 1 gate-run exact_nosearch@w gate-ate 1 gate-right-share .9 moving .5 a-right 5 a-bad 2 a-ratio .1".split()) for x in [k]])
    assert exit_info.value.code == 2
