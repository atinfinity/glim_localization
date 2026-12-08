import json
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import stage_breakdown as sb  # noqa: E402

MS = 1000000
N = 60  # scans at 10 Hz, 6 s: the window (from 2 s) holds scans 20..59
# stages in ms of the default scan: S1 2, S2 1, S3 3, S4a 4, S4b 1, S5 20, S6 1, S7 2 (latency 34), after-pose 3
DEFAULT = dict(s1=2, s2=1, s3=3, s4a=4, s4b=1, s5=20, s6=1, s7=2)


def write_run(path, mod=None, trace=True, resources=True, offset_ms=0.0, stamp_shift_ns=0):
    """mod(k, row dict of ms) may change a scan's stages (return None to drop its row); offset_ms is added to S5."""
    os.makedirs(path)
    clouds, poses, rows = [], [], []
    base = 5000 * MS  # the monotonic clock at the first cloud
    for k in range(N):
        stamp = 100 * 1000000000 + k * 100 * MS
        t0 = base + k * 100 * MS
        d = dict(DEFAULT)
        d["s5"] += offset_ms
        if mod:
            d = mod(k, d)
        clouds.append((stamp, t0))
        if d is None:
            poses.append((stamp, t0 + 34 * MS))
            continue
        t1 = t0 + d["s1"] * MS
        t2 = t1 + d["s2"] * MS
        t3 = t2 + d["s3"] * MS
        t5 = t3 + d["s4a"] * MS
        t6 = t3 + (d["s4a"] + d["s4b"]) * MS
        t8 = t6 + d["s5"] * MS
        t9 = t8 + d["s6"] * MS
        t10 = t9 + d["s7"] * MS
        poses.append((stamp, int(t10)))
        rows.append((stamp + stamp_shift_ns, t1, t2, t3, t5, t8, t9, t9 + 3 * MS, d["s5"] * 1e-3))
    with open(os.path.join(path, "clouds.csv"), "w") as h:
        h.write("stamp_ns,recv_ns\n" + "".join(f"{s},{r}\n" for s, r in clouds))
    with open(os.path.join(path, "poses.csv"), "w") as h:
        h.write("stamp_ns,recv_ns,x,y,z,qx,qy,qz,qw\n" + "".join(f"{s},{r},0,0,0,0,0,0,1\n" for s, r in poses))
    if resources:
        with open(os.path.join(path, "resources.json"), "w") as h:
            json.dump({}, h)
    if trace:
        with open(os.path.join(path, "stages.csv"), "w") as h:
            h.write("stamp,scan_end,t1_in_ns,t2_convert_ns,t3_pre_ns,t5_imu_ns,t8_status_ns,t9_pose_ns,t11_last_ns,processing_time_s\n")
            for s, *m, pt in rows:
                h.write(f"{s // 10**9}.{s % 10**9:09d},0.0," + ",".join(str(int(x)) for x in m) + f",{pt:.9f}\n")
    return str(path)


def run(tmp_path, name, **kw):
    return sb.analyse_run(write_run(tmp_path / name, **kw), kw.get("trace", True))


def test_complete_run(tmp_path):
    r = run(tmp_path, "a")
    assert r["void"] == [] and r["window_poses"] == 40 and r["counted"] == 40 and r["coverage"] == 1.0
    st = r["stages"]
    assert abs(st["S5"]["mean_ms"] - 20) < 1e-6 and abs(st["S1"]["mean_ms"] - 2) < 1e-6
    assert abs(st["S4a"]["mean_ms"] - 4) < 1e-6 and abs(st["S4b"]["mean_ms"] - 1) < 1e-6
    assert abs(st["after"]["mean_ms"] - 3) < 1e-6
    assert abs(r["counted_mean_latency_ms"] - 34) < 1e-6
    assert abs(st["S5"]["share"] - 20 / 34) < 1e-9  # mean of the stage over mean latency
    assert abs(sum(st[k]["share"] for k in sb.SUM_STAGES) - 1) < 1e-9
    assert r["closure_failures"] == 0 and r["resolved"] and abs(r["bound_share"] - 5 / 34) < 1e-9


def test_median_and_p95_of_a_varying_stage(tmp_path):
    r = run(tmp_path, "a", mod=lambda k, d: dict(d, s5=d["s5"] + (k - 20) * 0.1))  # 0 .. 3.9 ms on top of 20
    assert abs(r["stages"]["S5"]["median_ms"] - 21.95) < 1e-6
    assert abs(r["stages"]["S5"]["p95_ms"] - 23.705) < 1e-6


def test_window_starts_2s_after_the_first_cloud(tmp_path):
    r = run(tmp_path, "a")
    assert r["window_poses"] == 40  # scans 0..19 are before it; scan 20 (exactly 2 s) is in


def test_missing_row_lowers_coverage_and_voids(tmp_path):
    r = run(tmp_path, "a", mod=lambda k, d: None if k == 30 else d)
    assert r["counted"] == 39 and abs(r["coverage"] - 39 / 40) < 1e-9
    assert any("coverage" in x for x in r["void"])
    assert abs(r["stages"]["S5"]["mean_ms"] - 20) < 1e-6  # the other scans are all counted


def test_non_monotone_row_is_not_counted(tmp_path):
    r = run(tmp_path, "a", mod=lambda k, d: dict(d, s3=-1) if k == 25 else d)  # t3 < t2
    assert r["counted"] == 39 and any("coverage" in x for x in r["void"])


def test_t5_before_t3_is_clamped(tmp_path):
    r = run(tmp_path, "a", mod=lambda k, d: dict(d, s4a=-2, s4b=3))
    # S4 = S4a + S4b = 1 ms in the data (t6 = t3 + 1), t5 = t3 - 2: S4a = 0, S4b = 1
    assert abs(r["stages"]["S4a"]["mean_ms"]) < 1e-6 and abs(r["stages"]["S4b"]["mean_ms"] - 1) < 1e-6
    assert r["closure_failures"] == 0


def test_t5_after_t6_is_clamped_to_s4(tmp_path):
    # t3 = 3 ms, t6 = 15 - 10 = 5 ms, t5 = 9 ms: S4 = 2 ms and S4a is clamped to it
    assert sb.stages_of(0, 40 * MS, dict(t1_in_ns=MS, t2_convert_ns=2 * MS, t3_pre_ns=3 * MS, t5_imu_ns=9 * MS,
                                         t8_status_ns=15 * MS, t9_pose_ns=16 * MS, t11_last_ns=None,
                                         pt_ns=10 * MS))["S4a"] == 2 * MS


def test_stamp_join_tolerance(tmp_path):
    ok = run(tmp_path, "a", stamp_shift_ns=900000)  # 0.9 ms: joined
    assert ok["counted"] == 40
    bad = run(tmp_path, "b", stamp_shift_ns=1100000)  # 1.1 ms: not joined
    assert bad["counted"] == 0 and bad["coverage"] == 0


def test_stamp_text_is_exact():
    assert sb.stamp_ns("123.456000001") == 123456000001
    assert sb.stamp_ns("5.1") == 5100000000


def test_unresolved_names_the_stage(tmp_path):
    r = run(tmp_path, "a", mod=lambda k, d: dict(d, s1=12, s7=10))  # (12 + 1 + 10) / 55 = 42 %
    assert r["resolved"] is False
    assert r["not_accounted"].startswith("not accounted for: 23.00 ms in S1 + S4b + S7 (largest: S1)")
    v = sb.session_verdict([r])
    assert v["resolved"] is False and v["accounted_for"] is False


def test_session_accounted_for(tmp_path):
    runs = [run(tmp_path, "t1"), run(tmp_path, "t2"), run(tmp_path, "n1", trace=False), run(tmp_path, "n2", trace=False)]
    v = sb.session_verdict(runs)
    assert v["accounted_for"] is True and v["undisturbed"] is True and v["void"] == []


def test_perturbed_session(tmp_path):
    runs = [run(tmp_path, "t1", offset_ms=2), run(tmp_path, "n1", trace=False)]  # 36 vs 34 ms: limit max(1, 1.02) ms
    v = sb.session_verdict(runs)
    assert v["undisturbed"] is False and v["perturbed"] is True and v["accounted_for"] is False
    assert "perturbed" in sb.markdown(runs, v)


def test_disturbance_within_the_limit(tmp_path):
    runs = [run(tmp_path, "t1", offset_ms=1.0), run(tmp_path, "n1", trace=False)]  # 1.0 ms <= max(1, 3 % of 34 = 1.02)
    assert sb.session_verdict(runs)["undisturbed"] is True


def test_no_baseline_is_not_checked(tmp_path):
    v = sb.session_verdict([run(tmp_path, "t1")])
    assert v["undisturbed"] is None and v["accounted_for"] is False


def test_run_without_resources_is_void(tmp_path):
    r = run(tmp_path, "a", resources=False)
    assert any("resources.json" in x for x in r["void"])


def test_main_writes_markdown_and_json(tmp_path, capsys):
    t, n = write_run(tmp_path / "t"), write_run(tmp_path / "n", trace=False)
    out = str(tmp_path / "report")
    assert sb.main(["--trace", t, "--no-trace", n, "--out", out]) == 0
    text = open(out + ".md").read()
    assert "S5 odometry" in text and "Accounted for: yes" in text and "issues/272#issuecomment-7474070114" in text
    assert json.load(open(out + ".json"))["session"]["accounted_for"] is True


def test_share_is_mean_over_mean_not_median(tmp_path):
    r = run(tmp_path, "a", mod=lambda k, d: dict(d, s5=d["s5"] + (40 if k >= 55 else 0)))  # 5 slow scans of 40
    mean_lat = 34 + 40 * 5 / 40
    assert abs(r["counted_mean_latency_ms"] - mean_lat) < 1e-6
    assert abs(r["stages"]["S5"]["share"] - (20 + 5) / mean_lat) < 1e-9
    assert abs(r["stages"]["S5"]["median_ms"] - 20) < 1e-6


def test_empty_t5_row_is_complete_and_all_s4_is_s4b(tmp_path):
    path = write_run(tmp_path / "a")
    lines = open(path + "/stages.csv").read().splitlines()
    for i in (3, 4):  # empty the t5 field (6th) of two rows
        f = lines[i].split(",")
        f[5] = ""
        lines[i] = ",".join(f)
    open(path + "/stages.csv", "w").write("\n".join(lines) + "\n")
    r = sb.analyse_run(path, True)
    assert r["counted"] == 40 and r["coverage"] == 1.0 and r["scans_without_t5"] == 0  # rows 3 and 4 are before the window
    for i in (25, 26):
        f = lines[i].split(",")
        f[5] = ""
        lines[i] = ",".join(f)
    open(path + "/stages.csv", "w").write("\n".join(lines) + "\n")
    r = sb.analyse_run(path, True)
    assert r["counted"] == 40 and r["scans_without_t5"] == 2 and r["closure_failures"] == 0
    assert abs(r["stages"]["S4b"]["mean_ms"] - (1 * 38 + 5 * 2) / 40) < 1e-6
    assert abs(r["stages"]["S4a"]["mean_ms"] - 4 * 38 / 40) < 1e-6
    assert "scans without t5 (all of S4 in S4b): 2" in sb.markdown([r], sb.session_verdict([r]))


def test_no_trace_run_with_stages_csv_is_void(tmp_path):
    r = sb.analyse_run(write_run(tmp_path / "n", trace=True), False)
    assert r["void"] == ["no-trace run was traced (GLIM_LOCALIZATION_STAGE_TRACE set?)"]
    assert sb.session_verdict([r])["void"]


def test_zero_coverage_traced_run_fails_check_1_and_the_session(tmp_path):
    runs = [run(tmp_path, "t1"), run(tmp_path, "t2", stamp_shift_ns=2 * MS), run(tmp_path, "n1", trace=False)]
    v = sb.session_verdict(runs)
    assert v["coverage"] is False and v["accounted_for"] is False
    assert "Accounted for: yes" not in sb.markdown(runs, v)


def test_trace_run_without_stages_csv_fails_the_checks(tmp_path):
    runs = [run(tmp_path, "t1"), sb.analyse_run(write_run(tmp_path / "t2", trace=False), True), run(tmp_path, "n1", trace=False)]
    v = sb.session_verdict(runs)
    assert v["coverage"] is False and v["closure"] is False and v["resolved"] is False and v["accounted_for"] is False
    assert any("no stages.csv" in x for x in v["void"])
    assert "Accounted for: yes" not in sb.markdown(runs, v)


def test_void_session_is_never_accounted_for(tmp_path):
    runs = [run(tmp_path, "t1"), run(tmp_path, "n1", trace=False, resources=False)]
    v = sb.session_verdict(runs)
    assert v["void"] and v["accounted_for"] is False and "Accounted for: no" in sb.markdown(runs, v)


def test_benchmark_latency_median_uses_all_answered_scans(tmp_path):
    # latency 134 ms before the window (20 scans), 34 ms and 54 ms in it (20 each)
    r = run(tmp_path, "a", mod=lambda k, d: dict(d, s5=d["s5"] + (100 if k < 20 else 20 if k >= 40 else 0)))
    assert abs(r["benchmark_latency_median_ms"] - 54) < 1e-6 and abs(r["latency_median_ms"] - 44) < 1e-6
    assert r["window_poses"] == 40
    clouds, poses = sb.read_recorder(str(tmp_path / "a"))
    assert len(sb.scans_with_pose(clouds, poses, windowed=False)) == N
    assert "benchmark latency_median_ms (all answered scans; not used in any check)" in sb.markdown([r], sb.session_verdict([r]))


def test_benchmark_latency_median_agrees_with_compare_methods(tmp_path):
    np = pytest.importorskip("numpy")
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "sim", "scripts"))
    import compare_methods as cm  # a broken dependency must fail here, not skip
    r = run(tmp_path, "a", mod=lambda k, d: dict(d, s5=d["s5"] + (k % 7)))
    clouds, poses = sb.read_recorder(str(tmp_path / "a"))
    lat, _, _ = cm.latency(clouds, poses, 1 * MS)
    assert abs(r["benchmark_latency_median_ms"] - float(np.median(lat))) < 1e-9


def test_cell_is_median_of_runs_with_range(tmp_path):
    runs = [run(tmp_path, f"t{i}", offset_ms=x) for i, x in enumerate((0, 2, 10))]  # S5 20, 22, 30
    c = sb.session_verdict(runs)["cell"]["S5"]
    assert abs(c["mean_ms"]["median"] - 22) < 1e-6 and abs(c["mean_ms"]["min"] - 20) < 1e-6 and abs(c["mean_ms"]["max"] - 30) < 1e-6
    assert abs(c["share"]["median"] - 22 / 36) < 1e-9 and abs(c["share"]["max"] - 30 / 44) < 1e-9
    assert "| S5 | 22.00 (20.00..30.00) |" in sb.markdown(runs, sb.session_verdict(runs))


def test_two_poses_for_one_cloud_first_counts_and_far_pose_is_ignored(tmp_path):
    path = write_run(tmp_path / "a", trace=False)
    with open(path + "/poses.csv", "a") as h:
        h.write(f"{100 * 10**9 + 30 * 100 * MS},1,0,0,0,0,0,0,1\n")  # a second, much earlier pose for scan 30
        h.write(f"{100 * 10**9 + 30 * 100 * MS + 5 * MS},2,0,0,0,0,0,0,1\n")  # 5 ms from every cloud
    clouds, poses = sb.read_recorder(path)
    scans = {s: (t0, t10) for s, t0, t10 in sb.scans_with_pose(clouds, poses)}
    s30 = 100 * 10**9 + 30 * 100 * MS
    assert scans[s30][1] == 5000 * MS + 30 * 100 * MS + 34 * MS and len(scans) == 40  # the first pose


def test_bound_share_absent_prints_na(tmp_path):
    r = run(tmp_path, "a", stamp_shift_ns=2 * MS)
    assert r["counted"] == 0 and "bound_share" not in r
    assert "S1 + S4b + S7 = n/a of the mean" in sb.markdown([r], sb.session_verdict([r]))
    r["stages"], r["bound_share"] = {"S1": None}, None  # the report of a run that has a table but no share
    assert "S1 + S4b + S7 = n/a of the mean" in sb.markdown([r], sb.session_verdict([r]))


def test_different_cloud_stamps_with_the_same_count_are_void(tmp_path):
    a = run(tmp_path, "t1")
    b = run(tmp_path, "t2")
    b["clouds_sha"] = "other"
    assert "runs have different clouds" in sb.session_verdict([a, b])["void"]


def test_mixed_methods_are_refused(tmp_path, capsys):
    a = write_run(tmp_path / "glim" / "run1")
    b = write_run(tmp_path / "glim_gpu" / "run1")
    assert sb.main(["--trace", a, b]) == 2 and "mix methods" in capsys.readouterr().err


def with_finish_time(run_dir, status_ms=2.0, finish=None):
    """Rewrite stages.csv as the trace with finish_time_s writes it: of the old S5 (t8 - processing_time), the last
    status_ms are the status evaluation, so processing_time shrinks by it and finish_time is the old processing_time.
    finish(k, finish_s, processing_s) may change finish_time_s of row k."""
    path = os.path.join(run_dir, "stages.csv")
    with open(path) as h:
        header, *lines = h.read().splitlines()
    out = [header + ",finish_time_s"]
    for k, line in enumerate(lines):
        *head, pt = line.split(",")
        ft, new_pt = float(pt), float(pt) - status_ms * 1e-3
        if finish:
            ft = finish(k, ft, new_pt)
        out.append(",".join(head + [f"{new_pt:.9f}", f"{ft:.9f}"]))
    with open(path, "w") as h:
        h.write("\n".join(out) + "\n")
    return run_dir


def test_finish_time_moves_the_status_evaluation_from_s4b_to_s5b(tmp_path):
    # Without the column a 2 ms status evaluation looks like pickup: S4b 3, S5 18. With it: S4b 1, S5 20 = 18 + 2
    old = run(tmp_path, "old", mod=lambda k, d: dict(d, s4b=3, s5=18))
    new = sb.analyse_run(with_finish_time(write_run(tmp_path / "new")), True)
    o, n = old["stages"], new["stages"]
    assert abs(o["S4b"]["mean_ms"] - 3) < 1e-6 and "S5a" not in o and "S5b" not in o
    assert abs(n["S4b"]["mean_ms"] - 1) < 1e-6 and abs(n["S5"]["mean_ms"] - 20) < 1e-6
    assert abs(n["S5a"]["mean_ms"] - 18) < 1e-6 and abs(n["S5b"]["mean_ms"] - 2) < 1e-6
    assert abs(n["S4b"]["mean_ms"] + n["S5b"]["mean_ms"] - o["S4b"]["mean_ms"]) < 1e-6
    assert new["closure_failures"] == 0 and new["void"] == []
    assert abs(sum(n[k]["share"] for k in sb.SUM_STAGES) - 1) < 1e-9  # S5a and S5b are not added twice
    v = sb.session_verdict([new])
    assert abs(v["cell"]["S5b"]["mean_ms"]["median"] - 2) < 1e-6
    md = sb.markdown([new], v)
    assert "| - S5b status evaluation | 2.00 |" in md
    assert "S5a" not in sb.markdown([old], sb.session_verdict([old]))


def test_a_finish_time_below_the_processing_time_is_not_counted(tmp_path):
    r = sb.analyse_run(with_finish_time(write_run(tmp_path / "a"), finish=lambda k, ft, pt: pt - 1e-6 if k == 30 else ft), True)
    assert r["counted"] == 39 and any("coverage" in x for x in r["void"])


def test_a_session_that_mixes_traces_with_and_without_finish_time_is_void(tmp_path):
    old = run(tmp_path, "old")
    new = sb.analyse_run(with_finish_time(write_run(tmp_path / "new")), True)
    assert old["finish_time"] is False and new["finish_time"] is True
    v = sb.session_verdict([old, new])
    assert MIX in v["void"] and not v["accounted_for"]
    assert sb.session_verdict([new, new])["same_trace_columns"]


MIX = "traced runs mix kinds of stages.csv (without finish_time_s, with it, with t7_state_ns)"


def with_state(run_dir, inlier_ms=0.5, eval_ms=2.0, pose_ms=0.3, change=None):
    """Rewrite stages.csv as the trace with the state of the frame (#325) writes it, for the same latency: the odometry
    spends processing_time, then inlier_ms on the state (t7), then eval_ms on the rest of the status (t8). The pose goes
    out pose_ms after t7, so t9 stays where it was: of the old S5 + S6 (t9 - t6), S5 is processing_time + inlier_ms and
    S6 is pose_ms. change(k, row) may change the fields of row k (a dict of the columns)."""
    path = os.path.join(run_dir, "stages.csv")
    with open(path) as h:
        header, *lines = h.read().splitlines()
    names = header.split(",") + ["finish_time_s", "t7_state_ns", "state_time_s"]
    out = [",".join(names)]
    for k, line in enumerate(lines):
        row = dict(zip(names, line.split(",")))
        t8, t9, old_pt = int(row["t8_status_ns"]), int(row["t9_pose_ns"]), float(row["processing_time_s"])
        t6 = t8 - round(old_pt * 1e9)
        t7 = t9 - round(pose_ms * MS)
        st = (t7 - t6) * 1e-9
        pt = st - inlier_ms * 1e-3
        row.update(processing_time_s=f"{pt:.9f}", state_time_s=f"{st:.9f}", finish_time_s=f"{st + eval_ms * 1e-3:.9f}",
                   t7_state_ns=str(t7), t8_status_ns=str(t7 + round(eval_ms * MS)))
        if change:
            change(k, row)
        out.append(",".join(row[c] for c in names))
    with open(path, "w") as h:
        h.write("\n".join(out) + "\n")
    return run_dir


def test_state_trace_ends_s5_at_the_state_and_puts_the_status_evaluation_beside(tmp_path):
    r = sb.analyse_run(with_state(write_run(tmp_path / "a")), True)
    st = r["stages"]
    assert r["trace_kind"] == "state" and r["void"] == [] and r["closure_failures"] == 0 and r["counted"] == 40
    # S5 + S6 = 21 ms as before: the pose leaves 0.3 ms after the state, so S5 = 20.7 = 20.2 estimate + 0.5 state
    assert abs(st["S4b"]["mean_ms"] - 1) < 1e-6
    assert abs(st["S5"]["mean_ms"] - 20.7) < 1e-6 and abs(st["S6"]["mean_ms"] - 0.3) < 1e-6
    assert abs(st["S5a"]["mean_ms"] - 20.2) < 1e-6 and abs(st["S5b"]["mean_ms"] - 0.5) < 1e-6
    assert abs(st["after_eval"]["mean_ms"] - 2) < 1e-6 and st["after_eval"]["share"] is None
    assert abs(sum(st[k]["share"] for k in sb.SUM_STAGES) - 1) < 1e-9
    v = sb.session_verdict([r])
    assert v["same_trace_columns"] and abs(v["cell"]["after_eval"]["mean_ms"]["median"] - 2) < 1e-6
    md = sb.markdown([r], v)
    assert "| S5 odometry up to the state | 20.70 |" in md and "| - S5b state (inlier ratio) | 0.50 |" in md
    assert "| status evaluation after the pose (beside, not in the latency) | 2.00 |" in md


def test_a_state_row_out_of_order_or_without_t7_is_not_counted(tmp_path):
    def change(k, row):
        if k == 25:
            row["t7_state_ns"] = ""  # no state
        elif k == 30:
            row["state_time_s"] = f"{float(row['processing_time_s']) - 1e-6:.9f}"  # state before the estimate
        elif k == 35:
            row["finish_time_s"] = f"{float(row['state_time_s']) - 1e-6:.9f}"  # status before the state
        elif k == 40:
            row["t9_pose_ns"] = str(int(row["t7_state_ns"]) - 1)  # pose before the state
    r = sb.analyse_run(with_state(write_run(tmp_path / "a"), change=change), True)
    assert r["trace_kind"] == "state" and r["counted"] == 36 and any("coverage" in x for x in r["void"])


def test_a_session_that_mixes_state_and_older_traces_is_void(tmp_path):
    state = sb.analyse_run(with_state(write_run(tmp_path / "state")), True)
    finish = sb.analyse_run(with_finish_time(write_run(tmp_path / "finish")), True)
    plain = run(tmp_path, "plain")
    assert (plain["trace_kind"], finish["trace_kind"]) == ("plain", "finish_time")
    for runs in ([state, finish], [state, plain]):
        v = sb.session_verdict(runs)
        assert MIX in v["void"] and not v["accounted_for"]
    assert sb.session_verdict([state, state])["same_trace_columns"]


def test_old_traces_have_no_state_stages(tmp_path):
    for r in (run(tmp_path, "plain"), sb.analyse_run(with_finish_time(write_run(tmp_path / "finish")), True)):
        assert "after_eval" not in r["stages"]
        assert "status evaluation after the pose" not in sb.markdown([r], sb.session_verdict([r]))


def with_steps(run_dir, steps_ms=(0.2, 1.5, 0.8), change=None):
    """Append the columns of the preprocessing steps (#324) to stages.csv: t3a, t3b, t3c at steps_ms after t2, one after
    the other, so of the default S3 (3 ms) S3d is the rest. change(k, row) may change the fields of row k."""
    path = os.path.join(run_dir, "stages.csv")
    with open(path) as h:
        header, *lines = h.read().splitlines()
    names = header.split(",") + list(sb.PRE_STEPS)
    out = [",".join(names)]
    for k, line in enumerate(lines):
        row = dict(zip(names, line.split(",")))
        t = int(row["t2_convert_ns"])
        for name, ms in zip(sb.PRE_STEPS, steps_ms):
            t += round(ms * MS)
            row[name] = str(t)
        if change:
            change(k, row)
        out.append(",".join(row[c] for c in names))
    with open(path, "w") as h:
        h.write("\n".join(out) + "\n")
    return run_dir


def test_preprocess_steps_split_s3_and_keep_the_closure(tmp_path):
    for traced in (with_steps(write_run(tmp_path / "plain")), with_steps(with_state(write_run(tmp_path / "state")))):
        r = sb.analyse_run(traced, True)
        st = r["stages"]
        assert r["preprocess_steps"] and r["void"] == [] and r["counted"] == 40 and r["closure_failures"] == 0
        for name, ms in zip(sb.PRE_STAGES, (0.2, 1.5, 0.8, 0.5)):
            assert abs(st[name]["mean_ms"] - ms) < 1e-6, name
            assert abs(st[name]["share"] - ms / 34) < 1e-9, name
        assert abs(sum(st[k]["mean_ms"] for k in sb.PRE_STAGES) - st["S3"]["mean_ms"]) < 1e-9
        assert abs(sum(st[k]["share"] for k in sb.SUM_STAGES) - 1) < 1e-9  # the split is not added twice
        v = sb.session_verdict([r])
        assert v["same_trace_columns"] and abs(v["cell"]["S3b"]["mean_ms"]["median"] - 1.5) < 1e-6
        md = sb.markdown([r], v)
        assert "| S3 preprocess | 3.00 |" in md and "| - S3b downsampling | 1.50 |" in md
        assert "| - S3d copy-out and kNN | 0.50 |" in md
        assert md.index("| - S3a copy-in |") < md.index("| S4 queue wait |")


def test_a_row_with_steps_out_of_order_or_unset_is_not_counted(tmp_path):
    def change(k, row):
        t2, t3 = int(row["t2_convert_ns"]), int(row["t3_pre_ns"])
        if k == 22:
            row["t3a_begin_ns"] = str(t2 - 1)  # before t2
        elif k == 25:
            row["t3b_downsampled_ns"] = str(int(row["t3c_filtered_ns"]) + 1)  # after t3c
        elif k == 30:
            row["t3c_filtered_ns"] = str(t3 + 1)  # after t3
        elif k == 35:
            row["t3b_downsampled_ns"] = ""  # a callback that did not fire
    r = sb.analyse_run(with_steps(write_run(tmp_path / "a"), change=change), True)
    assert r["preprocess_steps"] and r["counted"] == 36 and any("coverage" in x for x in r["void"])


def test_columns_of_the_steps_without_any_step_are_not_an_old_trace(tmp_path):
    r = sb.analyse_run(with_steps(write_run(tmp_path / "a"), change=lambda k, row: row.update(
        {c: "" for c in sb.PRE_STEPS})), True)
    assert r["preprocess_steps"] and r["counted"] == 0 and "S3a" not in r.get("stages", {})


def test_a_session_that_mixes_traces_with_and_without_the_steps_is_void(tmp_path):
    steps = sb.analyse_run(with_steps(with_state(write_run(tmp_path / "steps"))), True)
    state = sb.analyse_run(with_state(write_run(tmp_path / "state")), True)
    assert steps["trace_kind"] == state["trace_kind"] == "state" and not state["preprocess_steps"]
    v = sb.session_verdict([steps, state])
    assert "traced runs mix stages.csv with and without the preprocessing steps (t3a_begin_ns)" in v["void"]
    assert not v["same_trace_columns"] and not v["accounted_for"]
    assert MIX not in v["void"]
    assert sb.session_verdict([steps, steps])["same_trace_columns"]


def test_old_traces_are_not_split(tmp_path):
    for r in (run(tmp_path, "plain"), sb.analyse_run(with_state(write_run(tmp_path / "state")), True)):
        assert r["preprocess_steps"] is False and r["counted"] == 40 and r["void"] == []
        assert not any(k in r["stages"] for k in sb.PRE_STAGES)
        assert "S3a" not in sb.markdown([r], sb.session_verdict([r]))
