"""Tests of sim/scripts/rotation_readings.py with synthetic runs: the phase table, the burst and recovery bounds, the first
break, the two sources of "silent", attribution, and the runs without a verdict."""
import importlib.util
import json
import math
import os
import sys

import pytest

REPO = os.path.join(os.path.dirname(__file__), "..", "..")
sys.path.insert(0, os.path.join(REPO, "sim", "scripts"))
import rotation_readings as rr  # noqa: E402

END_S = 105.0
STAMPS = [i / 10 for i in range(int(END_S * 10) + 1)]


def true_yaw(t):
    return 3.0 * t  # turns all the time, so a wrong yaw interpolation shows


def gt_rows():
    rows = []
    for i in range(int(END_S * 100) + 1):
        t = i / 100
        rows.append([t, t, 4.0, 1.0] + quat(math.degrees(true_yaw(t))))
    return rows


def quat(yaw_deg):
    h = math.radians(yaw_deg) / 2
    return [0.0, 0.0, math.sin(h), math.cos(h)]


def est_rows(e=lambda t: 0.0, yaw=lambda t: 0.0, keep=lambda t: True, stamps=STAMPS):
    """Poses off by e(t) m sideways and yaw(t) deg."""
    return [[t, t, 4.0 + e(t), 1.0] + quat(math.degrees(true_yaw(t)) + yaw(t)) for t in stamps if keep(t)]


def window(k, kind):
    return rr.STEPS[k - 1][("spin", "hold", "shake", "cruise").index(kind) + 1]


def at(k, kind, frac=0.5):
    w = window(k, kind)
    return w[0] + frac * (w[1] - w[0])


def near(t, t0):
    return abs(t - t0) < 0.05


def read(est, scans=STAMPS, state=None, exact=None):
    """exact(t): (e, eyaw) set on that pose after matching (a bound exactly, past the float round trip), or None."""
    truth = rr.Truth(gt_rows())
    posed = {round(r[0] * 1000) for r in est}
    rows = rr.pose_errors(est, truth)
    for r in rows:
        if exact and exact(r["t"]) is not None:
            r["e"], r["eyaw"] = exact(r["t"])
    return rr.ladder(rows, scans, lambda t: round(t * 1000) in posed, state)


def step(res, k):
    return res["steps"][k - 1]


def write_tum(path, rows):
    with open(path, "w") as handle:
        handle.write("# t x y z qx qy qz qw\n")
        handle.writelines(" ".join(f"{v:.9f}" for v in r) + "\n" for r in rows)


def write_replay(out, est, state=lambda t: "TRACKING"):
    os.makedirs(os.path.join(out, "run"))
    write_tum(os.path.join(out, "traj_gt.txt"), gt_rows())
    write_tum(os.path.join(out, "run", "traj_localization.txt"), est)
    with open(os.path.join(out, "run", "frames.csv"), "w") as handle:
        handle.write("stamp_ns,state\n")
        handle.writelines(f"{round(t * 1e9)},{state(t)}\n" for t in STAMPS)


def write_bench_run(run_dir, est):
    """est None: a run that did not finish (poses, no resources.json)."""
    os.makedirs(run_dir)
    finished, est = est is not None, est if est is not None else est_rows()
    if finished:
        open(os.path.join(run_dir, "resources.json"), "w").write("{}")
    write_tum(os.path.join(run_dir, "traj.txt"), est)
    with open(os.path.join(run_dir, "clouds.csv"), "w") as handle:
        handle.write("stamp_ns,recv_ns\n")
        handle.writelines(f"{round(t * 1e9)},0\n" for t in STAMPS)


def test_the_steps_are_the_phase_table_of_the_world_test():
    spec = importlib.util.spec_from_file_location("test_sim_world", os.path.join(os.path.dirname(__file__), "test_sim_world.py"))
    world = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(world)
    ph = world.spin_phases(world.motion(world.SPIN)[1])
    assert [s[0] for s in rr.STEPS] == list(world.SPIN_RATES)
    for k, (_, *windows) in enumerate(rr.STEPS, 1):
        for kind, w in zip(("spin", "hold", "shake", "cruise"), windows):
            assert w == pytest.approx(ph[f"{kind}{k}"], abs=1e-4)


def test_the_truth_interpolates_the_wrapped_yaw():
    truth = rr.Truth([[0.0, 0, 0, 0] + quat(179.0), [1.0, 0, 0, 0] + quat(-179.0)])
    assert math.degrees(truth.at(0.5)[3]) == pytest.approx(180.0, abs=1e-6) or \
        math.degrees(truth.at(0.5)[3]) == pytest.approx(-180.0, abs=1e-6)
    assert truth.at(1.5) is None


def test_errors_are_the_3d_distance_and_the_wrapped_yaw():
    rows = rr.pose_errors([[0.05, 0.05 + 0.03, 4.04, 1.0] + quat(math.degrees(true_yaw(0.05)) - 359.0)], rr.Truth(gt_rows()))
    assert rows[0]["e"] == pytest.approx(0.05) and rows[0]["eyaw"] == pytest.approx(1.0, abs=1e-6)


def test_an_exact_run_holds_every_step_and_is_attributed():
    res = read(est_rows())
    assert res["first_break"] is None and all(s["holds"] and s["silent"] is None for s in res["steps"])
    assert step(res, 4)["posed_share"] == 1.0


@pytest.mark.parametrize("kind", ["spin", "shake"])
@pytest.mark.parametrize("e, yaw, holds", [(0.299, 2.99, True), (0.3, 0.0, False), (0.0, 3.0, False)])
def test_the_burst_bound_is_below_0p3_m_and_3_deg_in_spin_and_shake(kind, e, yaw, holds):
    t0 = at(3, kind)
    res = read(est_rows(), exact=lambda t: (e, yaw) if near(t, t0) else None)
    assert step(res, 3)["holds_burst"] is holds and step(res, 2)["holds"] and step(res, 4)["holds"]
    assert res["first_break"] == (None if holds else 2.0)


def test_errors_outside_the_burst_and_the_recovery_windows_do_not_count():
    t0 = at(2, "hold", 0.25)  # the first half of the hold is not read
    assert read(est_rows(e=lambda t: 5.0 if near(t, t0) or t < 7 else 0.0))["first_break"] is None


@pytest.mark.parametrize("missing, holds", [(0.05, True), (0.06, False)])
def test_the_burst_needs_95_percent_of_its_scans_posed(missing, holds):
    burst = [t for t in STAMPS if rr.inside(t, window(1, "spin")) or rr.inside(t, window(1, "shake"))]
    drop = set(burst[:math.floor(missing * len(burst) + 1e-9)])
    res = read(est_rows(keep=lambda t: t not in drop))
    assert step(res, 1)["holds_burst"] is holds and res["first_break"] == (None if holds else 0.5)


def test_the_posed_bound_is_inclusive_at_exactly_95_percent():
    shake = [t for t in STAMPS if rr.inside(t, window(1, "shake"))]  # 20 scans, the only scans of the burst here
    assert len(shake) == 20
    assert step(read(est_rows(keep=lambda t: t != shake[0]), scans=shake), 1)["posed_share"] == 0.95
    assert step(read(est_rows(keep=lambda t: t != shake[0]), scans=shake), 1)["holds_burst"]
    assert not step(read(est_rows(keep=lambda t: t not in shake[:2]), scans=shake), 1)["holds_burst"]


@pytest.mark.parametrize("kind", ["hold", "cruise"])
@pytest.mark.parametrize("e, yaw, recovers", [(0.099, 0.99, True), (0.1, 0.0, False), (0.0, 1.0, False)])
def test_recovery_is_below_0p1_m_and_1_deg_in_the_last_2_s_of_hold_and_cruise(kind, e, yaw, recovers):
    t0 = window(4, kind)[1] - 1.95
    res = read(est_rows(), exact=lambda t: (e, yaw) if near(t, t0) else None)
    assert step(res, 4)["recovers"] is recovers and step(res, 4)["holds_burst"]


def test_the_recovery_window_starts_at_exactly_2_s_before_the_end():
    t0 = window(4, "cruise")[1] - 2.05
    assert step(read(est_rows(e=lambda t: 1.0 if near(t, t0) else 0.0)), 4)["recovers"]


@pytest.mark.parametrize("kind", ["hold", "cruise"])
def test_no_pose_in_a_recovery_window_is_not_a_recovery(kind):
    w = (window(2, kind)[1] - 2.0, window(2, kind)[1])
    res = read(est_rows(keep=lambda t: not rr.inside(t, w)))
    assert not step(res, 2)["recovers"] and res["first_break"] == 1.0


def test_the_first_break_is_the_lowest_failing_rate_and_later_steps_are_marked():
    res = read(est_rows(e=lambda t: 1.0 if rr.inside(t, window(2, "shake")) or rr.inside(t, window(4, "spin")) else 0.0))
    assert res["first_break"] == 1.0
    assert [s["holds"] for s in res["steps"]] == [True, False, True, False]
    assert [s["after_break"] for s in res["steps"]] == [False, False, True, True]


@pytest.mark.parametrize("lost, silent", [(0, True), (1, True), (2, False)])
def test_replay_silent_is_95_percent_tracking_of_the_burst_poses_beyond_the_bounds(lost, silent):
    bad = [t for t in STAMPS if rr.inside(t, window(3, "shake"))][:20]
    state = {t: "TRACKING" for t in STAMPS}
    state.update({t: "DEGRADED" for t in bad[:lost]})
    res = read(est_rows(e=lambda t: 1.0 if t in bad else 0.0), state=state.get)
    assert step(res, 3)["silent"] is silent and step(res, 2)["silent"] is None


def test_replay_a_burst_broken_by_missing_poses_only_is_not_silent():
    res = read(est_rows(keep=lambda t: not rr.inside(t, window(1, "shake"))), state=lambda t: "TRACKING")
    assert not step(res, 1)["holds_burst"] and step(res, 1)["silent"] is False


def test_bench_silent_is_the_posed_share_of_the_burst_scans():
    shake = [t for t in STAMPS if rr.inside(t, window(4, "shake"))]
    res = read(est_rows(e=lambda t: 1.0 if t in shake else 0.0))
    assert step(res, 4)["silent"] is True
    res = read(est_rows(e=lambda t: 1.0 if t in shake else 0.0, keep=lambda t: t not in shake[:5]))
    assert step(res, 4)["silent"] is False


def test_replay_reads_frames_and_attributes_with_step_1(tmp_path):
    out = str(tmp_path / "spin")
    write_replay(out, est_rows())
    report = rr.replay(type("A", (), {"out": out, "run": "run"}))
    assert report["runs"]["replay"]["attributed"] and report["runs"]["replay"]["first_break"] is None
    out = str(tmp_path / "broken")
    write_replay(out, est_rows(e=lambda t: 1.0 if rr.inside(t, window(1, "spin")) else 0.0),
                 state=lambda t: "DEGRADED" if rr.inside(t, window(1, "spin")) else "TRACKING")
    run = rr.replay(type("A", (), {"out": out, "run": "run"}))["runs"]["replay"]
    assert not run["attributed"] and run["first_break"] == 0.5 and step(run, 1)["silent"] is False


def bench_dir(tmp_path, runs, outcomes=None):
    b = tmp_path / "bench"
    for (m, r), est in runs.items():
        write_bench_run(str(b / m / r), est)
    if outcomes is not None:
        (b / "benchmark.json").write_text(json.dumps({"methods": {m: {"runs": {r: {"outcome": o} for (mm, r), o in outcomes.items()
                                                                               if mm == m}} for m, _ in outcomes}}))
    write_tum(str(tmp_path / "traj_gt.txt"), gt_rows())
    return type("A", (), {"bench": str(b), "gt": str(tmp_path / "traj_gt.txt")})


def test_bench_attributes_only_when_step_1_holds_in_3_of_3_runs(tmp_path):
    broken = est_rows(e=lambda t: 1.0 if rr.inside(t, window(1, "spin")) else 0.0)
    runs = {("a", f"run{i}"): est_rows() for i in (1, 2, 3)}
    runs.update({("b", "run1"): est_rows(), ("b", "run2"): broken, ("b", "run3"): est_rows()})
    runs.update({("c", "run1"): est_rows(), ("c", "run2"): est_rows()})
    report = rr.bench(bench_dir(tmp_path, runs))
    assert [report["methods"][m]["attributed"] for m in "abc"] == [True, False, False]
    assert report["methods"]["b"]["runs"]["run2"]["first_break"] == 0.5


def test_bench_lists_unfinished_and_compare_error_runs_as_error_and_copies_outcomes(tmp_path):
    runs = {("a", "run1"): est_rows(), ("a", "run2"): None, ("a", "run3"): est_rows()}
    args = bench_dir(tmp_path, runs, {("a", "run1"): "pass", ("a", "run2"): "pass", ("a", "run3"): "error"})
    report = rr.bench(args)["methods"]["a"]
    assert report["runs"]["run1"]["first_break"] is None and report["runs"]["run1"]["outcome"] == "pass"
    assert report["runs"]["run2"]["first_break"] == "error" and "resources.json" in report["runs"]["run2"]["error"]
    assert report["runs"]["run3"]["first_break"] == "error" and not report["attributed"]


def test_bench_an_unreadable_run_is_an_error_and_the_cli_prints_it(tmp_path, capsys):
    args = bench_dir(tmp_path, {("a", "run1"): est_rows(), ("a", "run2"): est_rows()})
    os.remove(os.path.join(args.bench, "a", "run2", "clouds.csv"))
    out = str(tmp_path / "r.json")
    assert rr.main(["bench", args.bench, "--gt", args.gt, "--json", out]) == 0
    assert json.load(open(out))["methods"]["a"]["runs"]["run2"]["first_break"] == "error"
    assert "| a/run2 | error:" in capsys.readouterr().out
    assert rr.main(["replay", str(tmp_path / "none")]) == 2


@pytest.mark.parametrize("rows", [[], "short"])
def test_a_ground_truth_that_does_not_cover_the_ladder_is_an_error(tmp_path, capsys, rows):
    out = str(tmp_path / "spin")
    write_replay(out, est_rows())
    gt = [] if rows == [] else [r for r in gt_rows() if r[0] <= 99.0]
    write_tum(os.path.join(out, "traj_gt.txt"), gt)
    assert rr.main(["replay", out]) == 2
    assert "does not cover" in capsys.readouterr().err
    args = bench_dir(tmp_path, {("a", "run1"): est_rows()})
    write_tum(args.gt, [r for r in gt_rows() if r[0] >= 8.01])
    assert rr.main(["bench", args.bench, "--gt", args.gt]) == 2
