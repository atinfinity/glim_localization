"""Tests of sim/scripts/corridor_readings.py with synthetic runs: the phases, the rule v1 verdicts and their bounds, the two
sources of "silent", attribution from the control, and the supplementary readings kept beside the rule."""
import importlib.util
import json
import math
import os
import sys

import pytest

REPO = os.path.join(os.path.dirname(__file__), "..", "..")
sys.path.insert(0, os.path.join(REPO, "sim", "scripts"))
import corridor_readings as cr  # noqa: E402

END_S = 124.0


def truth_x(t):
    return 5.0 + 2.0 * t  # B from 33.7 s to 87.45 s, C from 87.45 s; the last 5 s are in C


def gt_rows():
    return [[i / 10, truth_x(i / 10), 0.0, 1.0, 0.0, 0.0, 0.0, 1.0] for i in range(int(END_S * 10) + 1)]


def quat(yaw_deg):
    h = math.radians(yaw_deg) / 2
    return [0.0, 0.0, math.sin(h), math.cos(h)]


def est_rows(ex=lambda t: 0.0, ey=lambda t: 0.0, yaw=lambda t: 0.0, keep=lambda t: True):
    return [[t, truth_x(t) + ex(t), ey(t), 1.0] + quat(yaw(t)) for t in (i / 10 for i in range(int(END_S * 10) + 1)) if keep(t)]


def in_b(t):
    return cr.phase(truth_x(t)) == "B"


def read(est):
    truth = cr.Truth(gt_rows())
    rows = cr.pose_errors(est, truth)
    return rows, cr.phase_table(rows), truth


def verdict(est, share=1.0):
    rows, phases, truth = read(est)
    return cr.rule(rows, phases, truth.end, share)


def write_tum(path, rows):
    with open(path, "w") as handle:
        handle.write("# t x y z qx qy qz qw\n")
        handle.writelines(" ".join(f"{v:.9f}" for v in r) + "\n" for r in rows)


def write_replay(out, est, state=lambda t: "TRACKING"):
    os.makedirs(os.path.join(out, "run"))
    write_tum(os.path.join(out, "traj_gt.txt"), gt_rows())
    write_tum(os.path.join(out, "run", "traj_localization.txt"), est)
    with open(os.path.join(out, "run", "frames.csv"), "w") as handle:
        handle.write("stamp_ns,result,state,inlier_ratio,num_tiles\n")
        handle.writelines(f"{round(r[0] * 1e9)},estimated,{state(r[0])},0.9,{2 if in_b(r[0]) else 4}\n" for r in est)


def write_bench_run(run_dir, est, clouds=None):
    os.makedirs(run_dir)
    open(os.path.join(run_dir, "resources.json"), "w").write("{}")
    write_tum(os.path.join(run_dir, "traj.txt"), est)
    with open(os.path.join(run_dir, "clouds.csv"), "w") as handle:
        handle.write("stamp_ns,recv_ns\n")
        handle.writelines(f"{round(i * 1e8)},{i}\n" for i in (clouds or range(int(END_S * 10) + 1)))


def test_phase_b_is_the_one_of_the_world_test():
    spec = importlib.util.spec_from_file_location("test_sim_world", os.path.join(os.path.dirname(__file__), "test_sim_world.py"))
    world = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(world)
    assert cr.PHASE_B == world.PHASE_B


@pytest.mark.parametrize("x,ph", [(72.4, "A"), (72.41, "B"), (179.89, "B"), (179.9, "C"), (-1.0, "A")])
def test_phases_by_the_truth_x_with_b_open_and_c_from_its_bound(x, ph):
    assert cr.phase(x) == ph


def test_e_x_is_estimate_minus_truth_and_poses_without_truth_are_left_out():
    rows, phases, _ = read([[10.0, truth_x(10.0) + 0.3, -0.02, 1.05] + quat(0.5), [200.0, 0, 0, 0] + quat(0)])
    assert len(rows) == 1
    assert rows[0]["ex"] == pytest.approx(0.3) and rows[0]["ey"] == pytest.approx(-0.02) and rows[0]["ez"] == pytest.approx(0.05)
    assert rows[0]["eyaw"] == pytest.approx(0.5)
    assert phases["B"] == {"n": 0}


def test_the_truth_is_interpolated_between_samples():
    truth = cr.Truth([[0.0, 0.0, 0.0, 0.0] + quat(0), [1.0, 2.0, 4.0, 0.0] + quat(10)])
    assert truth.at(0.25)[:3] == pytest.approx((0.5, 1.0, 0.0))
    assert truth.at(1.5) is None


def test_drifts_at_0p5_m_in_b_with_small_cross_errors():
    r = verdict(est_rows(ex=lambda t: 0.5 if in_b(t) else 0.0, ey=lambda t: 0.099, yaw=lambda t: 0.99))
    assert r["verdict"] == "drifts" and r["max_abs_ex_B"] == pytest.approx(0.5)


def test_the_drift_bound_is_inclusive_at_exactly_0p5_m():
    rows, phases, truth = read(est_rows())
    phases["B"]["max_abs_ex"] = 0.5
    assert cr.rule(rows, phases, truth.end, 1.0)["verdict"] == "drifts"
    phases["B"]["max_abs_ex"] = 0.4999
    assert cr.rule(rows, phases, truth.end, 1.0)["verdict"] == "holds"


def test_holds_below_0p5_m_in_b_even_with_large_errors_outside_b():
    r = verdict(est_rows(ex=lambda t: 0.49 if in_b(t) else 30.0))
    assert r["verdict"] == "holds" and r["silent"] is None


@pytest.mark.parametrize("ey,yaw", [(0.1, 0.0), (0.0, 1.0 + 1e-6)])
def test_a_drift_with_cross_error_or_yaw_at_the_limit_fails_otherwise(ey, yaw):
    r = verdict(est_rows(ex=lambda t: 2.0, ey=lambda t: ey, yaw=lambda t: yaw))
    assert r["verdict"] == "fails_otherwise"


def test_silent_from_95_percent_and_only_for_a_drift():
    drift = est_rows(ex=lambda t: 1.0)
    assert verdict(drift, 0.95)["silent"] is True
    assert verdict(drift, 0.9499)["silent"] is False
    assert verdict(drift, None)["silent"] is None


def test_recovers_only_when_every_pose_of_the_last_5_s_is_below_0p1_m():
    assert verdict(est_rows(ex=lambda t: 0.0 if t >= END_S - 5 else 3.0))["recovers_C"] is True
    r = verdict(est_rows(ex=lambda t: 0.1 + 1e-9 if t == 121.0 else (0.0 if t >= END_S - 5 else 3.0)))
    assert r["recovers_C"] is False and r["max_abs_ex_last5"] == pytest.approx(0.1, abs=1e-6)
    assert verdict(est_rows(ex=lambda t: 0.0 if t >= END_S - 5 else (3.0 if t < END_S - 5.05 else 0.2)))["recovers_C"] is True
    # no pose in the window is not a recovery
    assert verdict(est_rows(ex=lambda t: 0.0, keep=lambda t: t < END_S - 5))["recovers_C"] is False


def test_end_of_b_and_the_dip_change_from_the_nearest_poses():
    r = verdict(est_rows(ex=lambda t: 0.01 * truth_x(t)))
    b_last = max(t for t in (i / 10 for i in range(1241)) if in_b(t))
    assert r["ex_end_B"] == pytest.approx(0.01 * truth_x(b_last))
    assert r["dip_change"] == pytest.approx(0.01 * (132.0 - 110.0))


def test_replay_reads_the_tracking_share_of_b_poses_and_attributes_with_the_control(tmp_path):
    b_times = [t for t in (i / 10 for i in range(1241)) if in_b(t)]
    lost = set(b_times[:len(b_times) // 10])  # 10 % of the B poses not TRACKING
    write_replay(str(tmp_path / "corr"), est_rows(ex=lambda t: 1.0 if in_b(t) else 0.0),
                 state=lambda t: "DEGRADED" if t in lost else "TRACKING")
    write_replay(str(tmp_path / "feat"), est_rows(ex=lambda t: 0.099 if t >= 3 else 0.5))
    report = cr.replay(type("A", (), {"corridor": str(tmp_path / "corr"), "control": str(tmp_path / "feat"), "run": "run"}))
    r = report["corridor"]["rule"]
    assert r["verdict"] == "drifts" and r["silent"] is False
    assert r["silent_share_B"] == pytest.approx(1 - len(lost) / len(b_times))
    assert report["control_within_0p1_1deg_from_3s"] is True and r["attributed"] is True
    sup = report["corridor"]["supplementary_after_first_look"]
    assert sup["onset_t_x"][1] > cr.PHASE_B[0] and sup["num_tiles_share"]["B"] == {"2": 1.0}
    # the rule is not touched by the supplementary readings
    assert set(r) >= {"verdict", "silent", "recovers_C", "attributed"} and "onset_t_x" not in r


def test_replay_control_outside_0p1_m_from_3_s_is_not_attributed(tmp_path):
    write_replay(str(tmp_path / "corr"), est_rows(ex=lambda t: 1.0))
    write_replay(str(tmp_path / "feat"), est_rows(ex=lambda t: 0.1 + 1e-9 if t == 3.0 else 0.0))
    report = cr.replay(type("A", (), {"corridor": str(tmp_path / "corr"), "control": str(tmp_path / "feat"), "run": "run"}))
    assert report["control_within_0p1_1deg_from_3s"] is False and report["corridor"]["rule"]["attributed"] is False


def bench_tree(tmp_path, outcomes, est, clouds=None):
    corr, feat = tmp_path / "corr", tmp_path / "feat"
    for run in ("run1", "run2", "run3"):
        write_bench_run(str(corr / "glim" / run), est, clouds)
    os.makedirs(feat)
    (feat / "benchmark.json").write_text(json.dumps({"methods": {"glim": {"runs": {f"run{i + 1}": {"outcome": o}
                                                                                     for i, o in enumerate(outcomes)}}}}))
    write_tum(str(tmp_path / "gt.txt"), gt_rows())
    return type("A", (), {"corridor": str(corr), "control": str(feat), "gt": str(tmp_path / "gt.txt")})


def test_bench_silent_is_the_share_of_b_clouds_with_a_pose(tmp_path):
    b_times = [t for t in (i / 10 for i in range(1241)) if in_b(t)]
    dropped = set(b_times[:len(b_times) // 20 + 1])  # just over 5 % of the B clouds without a pose
    args = bench_tree(tmp_path, ["pass"] * 3, est_rows(ex=lambda t: 1.0, keep=lambda t: t not in dropped))
    r = cr.bench(args)["methods"]["glim"]["runs"]["run1"]["rule"]
    assert r["silent_share_B"] == pytest.approx(1 - len(dropped) / len(b_times)) and r["silent"] is False
    assert r["attributed"] is True


@pytest.mark.parametrize("outcomes", [["pass", "pass", "inaccurate"], ["pass", "pass"], ["pass"] * 4, []])
def test_bench_attributes_only_with_the_control_pass_3_of_3(tmp_path, outcomes):
    report = cr.bench(bench_tree(tmp_path, outcomes, est_rows(ex=lambda t: 1.0)))
    m = report["methods"]["glim"]
    assert m["control_pass"] is False and m["runs"]["run1"]["rule"]["attributed"] is False


def test_bench_a_run_that_holds_has_no_attribution(tmp_path):
    report = cr.bench(bench_tree(tmp_path, ["pass"] * 3, est_rows()))
    r = report["methods"]["glim"]["runs"]["run2"]["rule"]
    assert r["verdict"] == "holds" and r["attributed"] is None and r["silent"] is None


def test_the_cli_writes_json_and_tables_and_exits_2_on_a_missing_run(tmp_path, capsys):
    write_replay(str(tmp_path / "corr"), est_rows(ex=lambda t: 1.0))
    write_replay(str(tmp_path / "feat"), est_rows())
    out = str(tmp_path / "r.json")
    assert cr.main(["replay", str(tmp_path / "corr"), str(tmp_path / "feat"), "--json", out]) == 0
    assert json.load(open(out))["corridor"]["rule"]["verdict"] == "drifts"
    text = capsys.readouterr().out
    assert "| corridor | B | " in text and "| corridor | drifts | True (1.000) | False |" in text
    assert cr.main(["replay", str(tmp_path / "corr"), str(tmp_path / "none")]) == 2


def row(t, ex=0.0, ey=0.0, ez=0.0, eyaw=0.0, x=None):
    x = truth_x(t) if x is None else x
    return {"t": t, "x": x, "phase": cr.phase(x), "ex": ex, "ey": ey, "ez": ez, "eyaw": eyaw}


def rule_of(rows):
    return cr.rule(rows, cr.phase_table(rows), END_S, 1.0)


def test_recovery_needs_below_0p1_m_and_the_window_starts_at_exactly_5_s_before_the_end():
    base = [row(t, ex=2.0) for t in (40.0, 60.0)]
    assert rule_of(base + [row(END_S - 5, ex=0.0), row(END_S, ex=0.0999)])["recovers_C"] is True
    assert rule_of(base + [row(END_S - 5, ex=0.0), row(END_S, ex=0.1)])["recovers_C"] is False
    r = rule_of(base + [row(END_S - 5, ex=0.1), row(END_S, ex=0.0)])  # the pose at the start of the window counts
    assert r["recovers_C"] is False and r["max_abs_ex_last5"] == 0.1
    assert rule_of(base + [row(END_S - 5.001, ex=0.1), row(END_S, ex=0.0)])["recovers_C"] is True


def test_the_control_needs_below_0p1_m_and_1_deg_from_exactly_3_s():
    assert cr.within_from([row(2.99, ex=5.0), row(3.0, ex=0.0999, eyaw=0.999)], 0.0, 0.1, 1.0) is True
    assert cr.within_from([row(3.0, ex=0.1)], 0.0, 0.1, 1.0) is False
    assert cr.within_from([row(3.0, ey=0.06, ez=0.08)], 0.0, 0.1, 1.0) is False  # 3D: 0.1 m
    assert cr.within_from([row(3.0, eyaw=1.0)], 0.0, 0.1, 1.0) is False
    assert cr.within_from([row(2.0)], 0.0, 0.1, 1.0) is False  # no pose from 3 s on


def test_e_z_does_not_enter_drifts():
    r = rule_of([row(t, ex=1.0, ez=5.0) for t in (40.0, 60.0, 80.0)])
    assert r["verdict"] == "drifts" and r["max_abs_ez_B"] == 5.0


def test_bench_lists_unfinished_and_compare_error_runs_as_error(tmp_path):
    args = bench_tree(tmp_path, ["pass"] * 3, est_rows(ex=lambda t: 1.0))
    os.remove(os.path.join(args.corridor, "glim", "run1", "resources.json"))
    with open(os.path.join(args.corridor, "benchmark.json"), "w") as handle:
        json.dump({"methods": {"glim": {"runs": {"run2": {"outcome": "error"}, "run3": {"outcome": "diverged"}}}}}, handle)
    runs = cr.bench(args)["methods"]["glim"]["runs"]
    assert runs["run1"]["rule"]["verdict"] == "error" and "resources.json" in runs["run1"]["error"]
    assert runs["run2"]["rule"]["verdict"] == "error" and runs["run2"]["rule"]["attributed"] is None
    assert runs["run3"]["rule"]["verdict"] == "drifts"


@pytest.mark.parametrize("missing", ["clouds.csv", "traj.txt"])
def test_bench_a_missing_file_marks_that_run_and_the_others_are_read(tmp_path, capsys, missing):
    args = bench_tree(tmp_path, ["pass"] * 3, est_rows(ex=lambda t: 1.0))
    os.remove(os.path.join(args.corridor, "glim", "run2", missing))
    runs = cr.bench(args)["methods"]["glim"]["runs"]
    assert runs["run2"]["rule"]["verdict"] == "error" and missing in runs["run2"]["error"]
    assert runs["run1"]["rule"]["verdict"] == runs["run3"]["rule"]["verdict"] == "drifts"
    assert cr.main(["bench", args.corridor, args.control, "--gt", args.gt]) == 0
    assert "| glim/run2 | error:" in capsys.readouterr().out
