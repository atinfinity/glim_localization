"""r2_queue_verdict.py: void runs, guards, the fallback, P1 to P4 at their boundaries, the judged statuses, on
synthetic run directories."""
import csv
import json
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import r2_queue_verdict as rv  # noqa: E402

N = 302
T0 = 100.0
CLOCK_END = 1000.0  # every default clock_seen (0.1 * i) is far below CLOCK_END - 1: all rows judged
DEFAULT = {  # per cell: status age, final drops
    "U1": dict(age=0.05, drops=0), "B1": dict(age=0.05, drops=0), "UL": dict(age=10.0, drops=0),
    "UL8": dict(age=10.0, drops=0), "BL": dict(age=1.0, drops=80), "BL8": dict(age=2.0, drops=120)}
RATE = {"U1": 1.0, "B1": 1.0, "UL": 4.0, "BL": 4.0, "UL8": 8.0, "BL8": 8.0}


def write_run(root, cell, idx, attempt=1, off=(0.0, 0.0, 0), age=None, drops=None, played=N, received=N,
              with_pose=None, final="TRACKING", active=True, lost_at=None, summary=None, stamp_shift=0.0,
              age_fn=None, qscale=1.0, qsign=1, skip_pose=0, no_status=False, no_pose=False,
              reset_at=(), wait_at=(), no_cols=False, source="stopping_line", extra=None, drop_keys=(),
              clock_fn=None, no_clock_col=False):
    d = root / f"{cell}_{idx}_{attempt}"
    d.mkdir()
    base = DEFAULT[cell]
    age = base["age"] if age is None else age
    drops = base["drops"] if drops is None else drops
    with open(d / "status.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["stamp", "state", "pose_age", "input_backlog_drops", "processing_time"]
                   + ([] if no_cols else ["reset_count", "first_pose_wait_drops"])
                   + ([] if no_clock_col else ["clock_seen"]))
        for i in range(0 if no_status else N):
            a = age_fn(i) if age_fn else age
            w.writerow([T0 + 0.1 * i, "LOST" if i == lost_at else "TRACKING", a, drops if i == N - 1 else 0, 0.05]
                       + ([] if no_cols else [sum(i >= r for r in reset_at), 2 if i in wait_at else 0])
                       + ([] if no_clock_col else [clock_fn(i) if clock_fn else 0.1 * i]))
    dx, yaw, from_i, to_i = (tuple(off) + (N,))[:4] if len(off) == 3 else off
    with open(d / "pose.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["stamp", "x", "y", "z", "qx", "qy", "qz", "qw"])
        for i in range(skip_pose, 0 if no_pose else N):
            on = from_i <= i < to_i
            h = math.radians(yaw if on else 0.0) / 2
            w.writerow([T0 + 0.1 * i + stamp_shift, 0.1 * i + (dx if on else 0.0), 0, 0, 0, 0, qsign * qscale * math.sin(h), qsign * qscale * math.cos(h)])
    meta = dict(cell=cell, rate=RATE[cell], bound=rv.CELLS[cell][0], run_index=idx, attempt=attempt,
                   scans_played=played, scans_received=received,
                   scans_with_pose=received if with_pose is None else with_pose, final_state=final,
                   active_before_play=active, stopping_summary_status_count=N if summary is None else summary,
                   pose_age_max=age, load1=1.0, scans_received_source=source, clock_end=CLOCK_END,
                   stopping_summary=dict(imu=3000, clouds=received, without_gyro=0, unpaired=0, stale=0,
                                         backlog=0, tf_failures=0))
    meta.update(extra or {})
    for k in drop_keys:
        del meta[k]
    json.dump(meta, open(d / "run.json", "w"))


def build(root, ov=None, skip=()):
    """All valid runs of the four cells (UL8, BL8 not unless asked); ov[(cell, idx, attempt)] overrides."""
    ov = ov or {}
    keys = {(c, i, 1) for c in ("U1", "B1", "UL", "BL") for i in (1, 2, 3)} | set(ov)
    for c, i, a in sorted(keys):
        if c not in skip:
            write_run(root, c, i, a, **ov.get((c, i, a), {}))


def verdict(root):
    return rv.build_verdict([rv.load_run(os.path.dirname(p)) for p in sorted(root.glob("*/run.json"))])


def test_all_good_passes(tmp_path):
    build(tmp_path)
    v = verdict(tmp_path)
    assert v["overall"] == "pass" and v["undetermined_reasons"] == []
    assert all(v["lines"][k]["pass"] for k in ("P1", "P2", "P3"))
    assert v["bl_cell"] == "BL"


def test_cli_exit_codes_and_json(tmp_path, monkeypatch, capsys):
    (tmp_path / "x").mkdir()
    build(tmp_path / "x")
    out = tmp_path / "v.json"
    monkeypatch.setattr(sys, "argv", ["r", str(tmp_path / "x"), "--out", str(out)])
    assert rv.main() == 0 and json.load(open(out))["overall"] == "pass"
    (tmp_path / "y").mkdir()
    build(tmp_path / "y", {("B1", 1, 1): dict(drops=1)})
    monkeypatch.setattr(sys, "argv", ["r", str(tmp_path / "y")])
    assert rv.main() == 1
    (tmp_path / "z").mkdir()
    monkeypatch.setattr(sys, "argv", ["r", str(tmp_path / "z")])
    assert rv.main() == 2


# ---- pose lines at their boundary, both sides -------------------------------------------------------
@pytest.mark.parametrize("cell,line,off,expect", [
    ("B1", "P1", (0.0499, 0, 0), True), ("B1", "P1", (0.0501, 0, 0), False),
    ("B1", "P1", (0, 0.49, 0), True), ("B1", "P1", (0, 0.51, 0), False),
    ("BL", "P3", (0.0999, 0, 0), True), ("BL", "P3", (0.1001, 0, 0), False),
    ("BL", "P3", (0, 0.99, 0), True), ("BL", "P3", (0, 1.01, 0), False),
    ("B1", "P1", (0.3, 0, 0, 30), True), ("B1", "P1", (0.3, 0, 0, 31), False),  # compared from 3 s: index 30 counts
])
def test_pose_boundaries(tmp_path, cell, line, off, expect):
    build(tmp_path, {(cell, 2, 1): dict(off=off)})
    assert verdict(tmp_path)["lines"][line]["pass"] is expect


@pytest.mark.parametrize("off,expect", [((0.0499, 0, 0), True), ((0.0501, 0, 0), False),
                                        ((0, 0.49, 0), True), ((0, 0.51, 0), False)])
def test_g_noise_boundary(tmp_path, off, expect):
    build(tmp_path, {("U1", 3, 1): dict(off=off)})
    v = verdict(tmp_path)
    assert v["guards"]["g_noise"]["pass"] is expect
    assert (v["overall"] == "pass") is expect
    assert v["overall"] == ("pass" if expect else "undetermined")


def test_g_noise_failure_is_undetermined_even_if_a_line_fails(tmp_path):
    build(tmp_path, {("U1", 2, 1): dict(off=(0.2, 0, 0)), ("B1", 1, 1): dict(drops=3)})
    v = verdict(tmp_path)
    assert v["lines"]["P1"]["pass"] is False and v["overall"] == "undetermined"
    assert "g_noise_failed" in v["undetermined_reasons"]


def test_unequal_stamps_have_no_common_poses(tmp_path):
    build(tmp_path, {("B1", 1, 1): dict(stamp_shift=0.01)})
    v = verdict(tmp_path)
    assert v["lines"]["P1"]["runs"][1]["checks"]["pose_within"] is False and v["overall"] == "fail"


# ---- P1 ---------------------------------------------------------------------------------------------
@pytest.mark.parametrize("kw,expect", [
    (dict(drops=0), True), (dict(drops=1), False),
    (dict(final="LOST"), False), (dict(final="INITIALIZING"), False), (dict(lost_at=100), False),
    (dict(received=300, with_pose=299), True), (dict(received=300, with_pose=298), False),
])
def test_p1(tmp_path, kw, expect):
    build(tmp_path, {("B1", 3, 1): kw})
    assert verdict(tmp_path)["lines"]["P1"]["pass"] is expect


# ---- P2 and P3 --------------------------------------------------------------------------------------
@pytest.mark.parametrize("kw,expect", [
    (dict(drops=1), True), (dict(drops=0), False),
    (dict(age=2.0), True), (dict(age=2.01), False),
    (dict(summary=N), True), (dict(summary=N - 1), False), (dict(extra=dict(stopping_summary_status_count=None)), False),
    (dict(no_cols=True), False),
    (dict(age_fn=lambda i: 9.0 if i == 29 else 1.0), True),    # before 3 s: not judged
    (dict(age_fn=lambda i: 9.0 if i == 30 else 1.0), False),   # at 3 s: judged
])
def test_p2(tmp_path, kw, expect):
    build(tmp_path, {("BL", 1, 1): kw})
    assert verdict(tmp_path)["lines"]["P2"]["pass"] is expect


@pytest.mark.parametrize("kw,expect", [
    (dict(), True), (dict(final="LOST"), False), (dict(lost_at=5), False), (dict(final="DEGRADED"), False)])
def test_p3_state(tmp_path, kw, expect):
    build(tmp_path, {("BL", 2, 1): kw})
    assert verdict(tmp_path)["lines"]["P3"]["pass"] is expect


def test_one_failing_run_fails_the_cell(tmp_path):
    build(tmp_path, {("BL", 3, 1): dict(drops=0)})
    v = verdict(tmp_path)
    assert [i for i, r in v["lines"]["P2"]["runs"].items() if not r["pass"]] == [3] and v["overall"] == "fail"


# ---- void runs and reruns ---------------------------------------------------------------------------
@pytest.mark.parametrize("kw,void", [
    (dict(active=False), True), (dict(played=301, received=301), True), (dict(played=N), False),
    (dict(played=350, received=343), False), (dict(played=350, received=342), True),   # 2 % exactly is valid
])
def test_void_conditions(tmp_path, kw, void):
    write_run(tmp_path, "U1", 1, **kw)
    assert bool(rv.void_reasons(rv.load_run(str(tmp_path / "U1_1_1")))) is void


def test_rerun_replaces_a_void_run_and_both_are_listed(tmp_path):
    build(tmp_path, {("B1", 2, 1): dict(active=False), ("B1", 2, 2): {}})
    v = verdict(tmp_path)
    assert v["overall"] == "pass" and v["cells"]["B1"]["valid"] == [1, 2, 3]
    assert sorted((r["run_index"], r["attempt"], bool(r["void"])) for r in v["cells"]["B1"]["runs"]
                  if r["run_index"] == 2) == [(2, 1, True), (2, 2, False)]


def test_void_run_never_counts_even_if_its_numbers_fail(tmp_path):
    build(tmp_path, {("B1", 2, 1): dict(active=False, drops=9), ("B1", 2, 2): {}})
    assert verdict(tmp_path)["lines"]["P1"]["pass"] is True


def test_two_void_attempts_make_the_cell_undetermined(tmp_path):
    build(tmp_path, {("BL", 2, 1): dict(played=100, received=100), ("BL", 2, 2): dict(active=False)})
    v = verdict(tmp_path)
    assert v["overall"] == "undetermined" and "cell_BL_without_3_valid_runs" in v["undetermined_reasons"]
    assert "P2" not in v["lines"]


def test_second_rerun_is_not_allowed(tmp_path):
    build(tmp_path, {("BL", 2, 1): dict(active=False), ("BL", 2, 2): dict(active=False), ("BL", 2, 3): {}})
    assert verdict(tmp_path)["overall"] == "undetermined"


def test_void_reference_run_makes_it_undetermined(tmp_path):
    build(tmp_path, {("U1", 1, 1): dict(active=False)})
    assert verdict(tmp_path)["overall"] == "undetermined"
    build_dir = tmp_path / "ok"
    build_dir.mkdir()
    build(build_dir, {("U1", 1, 1): dict(active=False), ("U1", 1, 2): {}})
    assert verdict(build_dir)["overall"] == "pass"


# ---- G-load and the fallback ------------------------------------------------------------------------
@pytest.mark.parametrize("age,fallback", [(2.0, False), (1.99, True)])
def test_g_load_boundary(tmp_path, age, fallback):
    build(tmp_path, {("UL", 3, 1): dict(age=age)})
    v = verdict(tmp_path)
    assert v["guards"]["g_load"].get("fallback", False) is fallback
    assert v["overall"] == ("undetermined" if fallback else "pass")


def test_ul_lost_is_undetermined_without_a_fallback(tmp_path):
    build(tmp_path, {("UL", 2, 1): dict(lost_at=50, age=1.0)})
    write_run(tmp_path, "UL8", 1)
    v = verdict(tmp_path)
    assert v["overall"] == "undetermined" and "g_load_ul_lost" in v["undetermined_reasons"]
    assert v["bl_cell"] == "BL" and "fallback" not in v["guards"]["g_load"]


def test_ul_final_state_lost_counts_as_lost(tmp_path):
    build(tmp_path, {("UL", 2, 1): dict(final="LOST")})
    v = verdict(tmp_path)
    assert v["guards"]["g_load"]["lost"] is True and v["overall"] == "undetermined"


def fallback_ov(extra=None, bl8=None, ul8=None):
    ov = {("UL", 1, 1): dict(age=1.0), ("UL", 2, 1): dict(age=1.0), ("UL", 3, 1): dict(age=1.0)}
    for i in (1, 2, 3):
        ov[("UL8", i, 1)] = ul8 or {}
        ov[("BL8", i, 1)] = bl8 or {}
    ov.update(extra or {})
    return ov


def test_fallback_is_decided_from_ul_alone_and_replaces_bl(tmp_path):
    build(tmp_path, fallback_ov(), skip=("BL",))     # BL (4x) has no runs at all
    v = verdict(tmp_path)
    assert v["overall"] == "pass" and v["bl_cell"] == "BL8" and v["guards"]["g_load"]["fallback"] is True
    assert v["lines"]["P2"]["age_limit_s"] == 2 * rv.P2_AGE_MAX_S


def test_fallback_ignores_a_broken_bl(tmp_path):
    ov = fallback_ov({("BL", i, 1): dict(drops=0, final="LOST") for i in (1, 2, 3)})
    build(tmp_path, ov)
    assert verdict(tmp_path)["overall"] == "pass"


def test_fallback_without_runs_is_undetermined(tmp_path):
    build(tmp_path, {("UL", 1, 1): dict(age=1.0)})
    v = verdict(tmp_path)
    assert v["overall"] == "undetermined" and "cell_UL8_without_3_valid_runs" in v["undetermined_reasons"]


@pytest.mark.parametrize("ul8,reason", [(dict(age=1.9), "g_load_failed_at_fallback"),
                                        (dict(lost_at=9), "g_load_failed_at_fallback")])
def test_fallback_g_load_failing_is_final(tmp_path, ul8, reason):
    build(tmp_path, fallback_ov(ul8=ul8))
    v = verdict(tmp_path)
    assert v["overall"] == "undetermined" and reason in v["undetermined_reasons"]


@pytest.mark.parametrize("age,expect", [(4.0, True), (4.01, False)])
def test_fallback_p2_limit_scales_with_the_rate(tmp_path, age, expect):
    build(tmp_path, fallback_ov(bl8=dict(age=age)))
    assert verdict(tmp_path)["lines"]["P2"]["pass"] is expect


def test_fallback_p3_uses_the_bl8_runs(tmp_path):
    build(tmp_path, fallback_ov(bl8=dict(off=(0.2, 0, 0))))
    v = verdict(tmp_path)
    assert v["lines"]["P3"]["pass"] is False and v["overall"] == "fail"


# ---- reported only ----------------------------------------------------------------------------------
def test_reported_figures_do_not_change_the_verdict(tmp_path):
    build(tmp_path, {("BL", 1, 1): dict(drops=100, received=300, with_pose=200, age=1.1)})
    v = verdict(tmp_path)
    r = v["reported"]["BL"][1]
    assert r["processed_share"] == pytest.approx(200 / 300) and r["dropped_share"] == pytest.approx(100 / 300)
    assert r["prediction_ok"] is True and v["overall"] == "pass"
    assert v["reported"]["UL"][1]["prediction_ok"] is True and v["reported"]["B1"][1]["prediction_ok"] is True


@pytest.mark.parametrize("t,r,expect", [(0.05, 0.5, True), (0.0500001, 0.5, False), (0.05, 0.5000001, False),
                                        (0.0, 0.0, True)])
def test_within_is_inclusive_at_the_line(t, r, expect):
    assert rv.within({"trans_m": t, "rot_deg": r}, rv.NOISE_TRANS_M, rv.NOISE_ROT_DEG) is expect
    assert rv.within(None, 1.0, 1.0) is False


# ---- NaN ages, empty outputs, window start, pose maths, attempt order -------------------------------
nan = float("nan")


def test_nan_age_first_in_the_window_does_not_fail_p2(tmp_path):
    build(tmp_path, {("BL", 1, 1): dict(age_fn=lambda i: nan if i in (30, 31, 100) else 1.0)})
    assert verdict(tmp_path)["lines"]["P2"]["pass"] is True


def test_nan_does_not_hide_a_high_age(tmp_path):
    build(tmp_path, {("BL", 1, 1): dict(age_fn=lambda i: nan if i == 30 else (5.0 if i == 200 else 1.0))})
    assert verdict(tmp_path)["lines"]["P2"]["pass"] is False


def test_p2_without_a_finite_age_fails(tmp_path):
    build(tmp_path, {("BL", 1, 1): dict(age=nan)})
    assert verdict(tmp_path)["lines"]["P2"]["pass"] is False


def test_g_load_without_a_finite_age_fails(tmp_path):
    build(tmp_path, {("UL", 1, 1): dict(age=nan)})
    assert verdict(tmp_path)["guards"]["g_load"]["fallback"] is True


def test_reported_ages_ignore_nan(tmp_path):
    build(tmp_path, {("BL", 1, 1): dict(age_fn=lambda i: nan if i == N - 1 else 1.0, drops=100)})
    r = verdict(tmp_path)["reported"]["BL"][1]
    assert r["age_max"] == 1.0 and r["age_final"] == 1.0


@pytest.mark.parametrize("cell,line", [("B1", "P1"), ("BL", "P2"), ("BL", "P3")])
@pytest.mark.parametrize("kw", [dict(no_status=True), dict(no_pose=True), dict(no_status=True, no_pose=True)])
def test_empty_outputs_fail_the_lines_and_are_not_void(tmp_path, cell, line, kw):
    build(tmp_path, {(cell, 2, 1): kw})
    v = verdict(tmp_path)
    assert v["overall"] == "fail" and v["lines"][line]["pass"] is False
    assert not rv.void_reasons(rv.load_run(str(tmp_path / f"{cell}_2_1")))


def test_p2_window_starts_at_the_first_pose_not_the_first_status(tmp_path):
    # poses start 40 statuses late (index 40): a high age at index 69 is before first pose + 3 s (index 70)
    build(tmp_path, {("BL", 1, 1): dict(skip_pose=40, age_fn=lambda i: 9.0 if i == 69 else 1.0)})
    assert verdict(tmp_path)["lines"]["P2"]["pass"] is True
    d = tmp_path / "b"
    d.mkdir()
    build(d, {("BL", 1, 1): dict(skip_pose=40, age_fn=lambda i: 9.0 if i == 70 else 1.0)})
    assert verdict(d)["lines"]["P2"]["pass"] is False


def test_quaternion_sign_and_norm_do_not_matter(tmp_path):
    build(tmp_path, {("B1", 1, 1): dict(qsign=-1), ("B1", 2, 1): dict(qscale=3.0), ("BL", 1, 1): dict(qsign=-1, qscale=0.5)})
    v = verdict(tmp_path)
    assert v["overall"] == "pass"
    assert v["lines"]["P1"]["runs"][1]["error"]["rot_deg"] < 1e-3


def test_non_unit_quaternion_rotation_is_measured_correctly(tmp_path):
    build(tmp_path, {("B1", 2, 1): dict(qscale=3.0, off=(0, 0.51, 0))})
    assert verdict(tmp_path)["lines"]["P1"]["pass"] is False


def test_late_starting_run_is_compared_from_its_own_start(tmp_path):
    # the run starts at index 50; the error lies at indices 60 to 79 (before its own start + 3 s = index 80)
    build(tmp_path, {("B1", 1, 1): dict(skip_pose=50, off=(0.5, 0, 60, 80))})
    assert verdict(tmp_path)["lines"]["P1"]["runs"][1]["pass"] is True
    d = tmp_path / "b"
    d.mkdir()
    build(d, {("B1", 1, 1): dict(skip_pose=50, off=(0.5, 0, 60, 81))})
    assert verdict(d)["lines"]["P1"]["runs"][1]["pass"] is False


def test_first_valid_attempt_is_used_when_both_are_valid(tmp_path):
    build(tmp_path, {("B1", 2, 1): {}, ("B1", 2, 2): dict(drops=5)})
    assert verdict(tmp_path)["lines"]["P1"]["pass"] is True


def test_output_is_strict_json_without_a_finite_age(tmp_path, monkeypatch, capsys):
    def no_const(name):
        raise AssertionError(f"non-finite constant {name} in the output")

    (tmp_path / "x").mkdir()
    build(tmp_path / "x", {("UL", 1, 1): dict(age=nan), ("BL", 1, 1): dict(age=nan, drops=100)})
    out = tmp_path / "v.json"
    monkeypatch.setattr(sys, "argv", ["r", str(tmp_path / "x"), "--out", str(out)])
    rv.main()
    for text in (out.read_text(), capsys.readouterr().out):
        v = json.loads(text, parse_constant=no_const)
        assert v["guards"]["g_load"]["ages"]["1"] is None
        assert v["reported"]["BL"]["1"]["age_max"] is None


def test_strict_replaces_nested_non_finite_numbers():
    assert rv.strict({"a": [float("inf"), 1.0, {"b": float("nan")}], "c": -math.inf}) == \
        {"a": [None, 1.0, {"b": None}], "c": None}


# ---- frame status count, unknown scans_received, harness failures -----------------------------------
def test_frame_count_skips_reset_rows_and_keeps_wait_rows(tmp_path):
    # 302 rows, two resets (rows 100 and 200) and two wait-drop rows (5 and 6): 300 frame statuses
    build(tmp_path, {("BL", 1, 1): dict(reset_at=(100, 200), wait_at=(5, 6), summary=N - 2)})
    run = rv.load_run(str(tmp_path / "BL_1_1"))
    assert rv.frame_status_count(run) == N - 2
    assert verdict(tmp_path)["lines"]["P2"]["runs"][1]["checks"]["status_count_matches"] is True


@pytest.mark.parametrize("kw", [dict(reset_at=(100,), summary=N), dict(wait_at=(5,), summary=N - 1),
                                dict(reset_at=(100,), wait_at=(5,), summary=N - 2),
                                dict(reset_at=(100,), wait_at=(5,), summary=N)])
def test_frame_count_mismatch_fails(tmp_path, kw):
    build(tmp_path, {("BL", 1, 1): kw})
    assert verdict(tmp_path)["lines"]["P2"]["runs"][1]["checks"]["status_count_matches"] is False


def test_a_row_that_is_both_reset_and_wait_is_a_reset_row(tmp_path):
    build(tmp_path, {("BL", 1, 1): dict(reset_at=(5,), wait_at=(5,), summary=N - 1)})
    assert verdict(tmp_path)["lines"]["P2"]["runs"][1]["checks"]["status_count_matches"] is True


def test_wait_row_stays_in_the_count(tmp_path):
    build(tmp_path, {("BL", 1, 1): dict(wait_at=(5,), reset_at=(50,), summary=N - 1)})
    assert verdict(tmp_path)["lines"]["P2"]["runs"][1]["checks"]["status_count_matches"] is True


def test_missing_columns_fail_the_check_but_are_not_void(tmp_path):
    build(tmp_path, {("BL", 1, 1): dict(no_cols=True)})
    v = verdict(tmp_path)
    assert v["lines"]["P2"]["pass"] is False and v["cells"]["BL"]["valid"] == [1, 2, 3]


@pytest.mark.parametrize("kw,reason", [
    (dict(source="none", received=0), "scans_received_unknown"),
    (dict(extra=dict(scans_received=None)), "scans_received_unknown"),
    (dict(extra=dict(harness_failed=True)), "harness_failed"),
    (dict(extra=dict(harness_failed=True, scans_played=0, active_before_play=False)), "harness_failed"),
])
def test_new_void_reasons(tmp_path, kw, reason):
    write_run(tmp_path, "U1", 1, **kw)
    assert reason in rv.void_reasons(rv.load_run(str(tmp_path / "U1_1_1")))


def test_source_diagnostics_and_a_missing_source_are_not_void(tmp_path):
    write_run(tmp_path, "U1", 1, source="diagnostics")
    write_run(tmp_path, "U1", 2, drop_keys=("scans_received_source",))
    assert not rv.void_reasons(rv.load_run(str(tmp_path / "U1_1_1")))
    assert not rv.void_reasons(rv.load_run(str(tmp_path / "U1_2_1")))


def test_a_failed_run_without_keys_never_raises(tmp_path):
    d = tmp_path / "f"
    d.mkdir()
    (d / "status.csv").write_text("stamp,state,pose_age,input_backlog_drops,processing_time\n")
    (d / "pose.csv").write_text("stamp,x,y,z,qx,qy,qz,qw\n")
    json.dump({"cell": "U1", "run_index": 1, "attempt": 1, "harness_failed": True}, open(d / "run.json", "w"))
    run = rv.load_run(str(d))
    assert rv.void_reasons(run) == ["harness_failed", "node_not_active_before_play", "fewer_scans_played",
                                    "scans_received_unknown"]
    assert verdict(tmp_path)["overall"] == "undetermined"


def test_harness_failed_run_is_replaced_by_its_rerun(tmp_path):
    build(tmp_path, {("B1", 2, 1): dict(extra=dict(harness_failed=True)), ("B1", 2, 2): {}})
    assert verdict(tmp_path)["lines"]["P1"]["pass"] is True


# ---- clock guard: a pose_age outside [0, AGE_CLOCK_MAX_S] means two time bases ------------------------
def guarded(tmp_path, age_fn, cell="BL"):
    build(tmp_path, {(cell, 2, 1): dict(age_fn=age_fn)})
    return verdict(tmp_path)


@pytest.mark.parametrize("bad", [1.66e9, -1.66e9, 1e6 + 1, -1e-6])
def test_clock_guard_is_undetermined_before_any_line(tmp_path, bad):
    v = guarded(tmp_path, lambda i: bad if i == 7 else 1.0)
    assert v["overall"] == "undetermined"
    assert v["undetermined_reasons"] == ["clock_mismatch"]  # no other reason: the guard came first
    assert v["lines"] == {} and v["guards"] == {}  # P2 and G-load read no age


@pytest.mark.parametrize("cell", ["U1", "UL"])
def test_clock_guard_reads_every_cell(tmp_path, cell):
    v = guarded(tmp_path, lambda i: -1.66e9 if i == 7 else 1.0, cell=cell)
    assert v["undetermined_reasons"] == ["clock_mismatch"] and v["lines"] == {}


@pytest.mark.parametrize("edge", [0.0, 1e6])
def test_clock_guard_limits_are_inclusive(tmp_path, edge):
    v = guarded(tmp_path, lambda i: edge if i == 7 else 1.0)
    assert "clock_mismatch" not in v["undetermined_reasons"]


def test_clock_guard_ignores_nan(tmp_path):
    v = guarded(tmp_path, lambda i: math.nan if i % 2 else 1.0)
    assert "clock_mismatch" not in v["undetermined_reasons"] and v["overall"] == "pass"


def test_clock_guard_of_the_260_shape_is_not_a_fail(tmp_path):
    # a bag with sensor-time stamps: the age is the node clock minus a stamp, about -1.66e9 s in every row
    ov = {(c, i, 1): dict(age=-1.66e9) for c in ("U1", "B1", "UL", "BL") for i in (1, 2, 3)}
    build(tmp_path, ov)
    v = verdict(tmp_path)
    assert v["overall"] == "undetermined" and v["undetermined_reasons"] == ["clock_mismatch"]
    assert v["overall"] != "fail"


def test_clock_guard_reads_valid_runs_only(tmp_path):
    # a void attempt with a bad age does not trigger it; the valid rerun does not either
    build(tmp_path, {("BL", 2, 1): dict(played=10, age=-1.66e9), ("BL", 2, 2): {}})
    assert verdict(tmp_path)["overall"] == "pass"


# ---- judged statuses: clock_seen <= clock_end - 1.0 ---------------------------------------------------
def unjudged_from(first):
    """clock_seen of the rows from `first` on is past the cut (the player had ended); earlier rows are judged."""
    return lambda i: CLOCK_END - 0.5 if i >= first else 0.1 * i


def only_at(index, value):
    """clock_seen is `value` at one row and judged everywhere else."""
    return lambda i: value if i == index else 0.1 * i


CUT = CLOCK_END - 1.0


@pytest.mark.parametrize("seen,is_judged", [(CUT, True), (CUT - 0.001, True), (CLOCK_END - 0.999, False),
                                            (CLOCK_END, False), (math.nan, False)])
def test_the_cut_is_clock_end_minus_one_second_inclusive(tmp_path, seen, is_judged):
    write_run(tmp_path, "U1", 1, clock_fn=only_at(100, seen))
    run = rv.load_run(str(tmp_path / "U1_1_1"))
    assert rv.judged(run, run["status"][100]) is is_judged
    assert rv.judged(run, run["status"][99]) is True


@pytest.mark.parametrize("seen,is_judged", [(CUT, True), (CLOCK_END - 0.999, False), (math.nan, False)])
def test_g_load_reads_a_row_only_if_it_is_judged(tmp_path, seen, is_judged):
    build(tmp_path, {("UL", 1, 1): dict(age_fn=lambda i: 2.0 if i == 100 else 0.1, clock_fn=only_at(100, seen))})
    g = verdict(tmp_path)["guards"]["g_load"]
    assert g.get("fallback", False) is (not is_judged)


@pytest.mark.parametrize("seen,fails", [(CUT, True), (CLOCK_END - 0.999, False), (math.nan, False)])
def test_p2_reads_a_row_only_if_it_is_judged(tmp_path, seen, fails):
    build(tmp_path, {("BL", 1, 1): dict(age_fn=lambda i: 9.0 if i == 200 else 1.0, clock_fn=only_at(200, seen))})
    assert verdict(tmp_path)["lines"]["P2"]["pass"] is (not fails)


def test_g_load_is_the_maximum_not_the_last_or_the_median(tmp_path):
    build(tmp_path, {("UL", 1, 1): dict(age_fn=lambda i: 2.5 if i == 100 else 0.1)})
    v = verdict(tmp_path)
    assert v["guards"]["g_load"]["ages"][1] == 2.5 and v["overall"] == "pass"


def test_an_age_of_20_s_in_an_unjudged_row_does_not_pass_g_load(tmp_path):
    build(tmp_path, {("UL", 1, 1): dict(age_fn=lambda i: 20.0 if i >= 250 else 0.1, clock_fn=unjudged_from(250))})
    g = verdict(tmp_path)["guards"]["g_load"]
    assert g["ages"][1] == 0.1 and g["fallback"] is True


def test_g_load_without_a_judged_finite_age_fails(tmp_path):
    build(tmp_path, {("UL", 1, 1): dict(clock_fn=unjudged_from(0))})
    g = verdict(tmp_path)["guards"]["g_load"]
    assert g["ages"][1] == -math.inf and g["fallback"] is True


def test_g_load_ignores_nan_ages(tmp_path):
    build(tmp_path, {("UL", 1, 1): dict(age_fn=lambda i: nan if i % 2 else 3.0)})
    assert verdict(tmp_path)["guards"]["g_load"]["ages"][1] == 3.0


def test_g_load_of_the_fallback_cell_is_judged_the_same_way(tmp_path):
    build(tmp_path, fallback_ov(ul8=dict(age_fn=lambda i: 20.0 if i >= 250 else 0.1, clock_fn=unjudged_from(250))))
    v = verdict(tmp_path)
    assert "g_load_failed_at_fallback" in v["undetermined_reasons"]


def test_p2_does_not_fail_on_an_unjudged_age_but_does_on_the_last_judged_row(tmp_path):
    build(tmp_path, {("BL", 1, 1): dict(age_fn=lambda i: 9.0 if i >= 250 else 1.0, clock_fn=unjudged_from(250))})
    assert verdict(tmp_path)["lines"]["P2"]["pass"] is True
    d = tmp_path / "b"
    d.mkdir()
    build(d, {("BL", 1, 1): dict(age_fn=lambda i: 9.0 if i == 249 else 1.0, clock_fn=unjudged_from(250))})
    assert verdict(d)["lines"]["P2"]["pass"] is False


@pytest.mark.parametrize("judged_rows,expect", [(80, True), (79, False)])
def test_p2_needs_fifty_judged_finite_ages_in_the_window(tmp_path, judged_rows, expect):
    # the window starts at row 30: rows 30 to judged_rows - 1 are in it, so 50 ages need 80 judged rows
    build(tmp_path, {("BL", 1, 1): dict(clock_fn=unjudged_from(judged_rows))})
    r = verdict(tmp_path)["lines"]["P2"]["runs"][1]["checks"]
    assert r["ages_enough"] is expect and verdict(tmp_path)["lines"]["P2"]["pass"] is expect


def test_ages_before_the_window_do_not_count_towards_the_fifty(tmp_path):
    build(tmp_path, {("BL", 1, 1): dict(clock_fn=unjudged_from(60))})  # 60 judged, 30 of them in the window
    assert verdict(tmp_path)["lines"]["P2"]["runs"][1]["checks"]["ages_enough"] is False


def test_nan_ages_do_not_count_towards_the_fifty(tmp_path):
    build(tmp_path, {("BL", 1, 1): dict(age_fn=lambda i: nan if 40 <= i < 51 else 1.0, clock_fn=unjudged_from(90))})
    assert verdict(tmp_path)["lines"]["P2"]["runs"][1]["checks"]["ages_enough"] is False  # 60 in the window, 11 NaN


def test_p1_p3_and_the_p2_counts_read_the_whole_run(tmp_path):
    # no row after 100 is judged: the final drop count, the final state and the status count still decide
    unj = dict(clock_fn=unjudged_from(100))
    build(tmp_path, {("B1", 1, 1): dict(drops=1, **unj), ("BL", 1, 1): dict(final="LOST", **unj),
                     ("BL", 2, 1): dict(summary=N - 1, **unj)})
    v = verdict(tmp_path)
    assert v["lines"]["P1"]["pass"] is False and v["lines"]["P3"]["pass"] is False
    assert v["lines"]["P2"]["runs"][2]["checks"]["status_count_matches"] is False
    assert v["lines"]["P2"]["runs"][3]["checks"]["status_count_matches"] is True
    assert v["lines"]["P2"]["runs"][3]["checks"]["drops_above_zero"] is True


# ---- a valid run without the clock observation ------------------------------------------------------
@pytest.mark.parametrize("cell", ["U1", "B1", "UL", "BL"])
@pytest.mark.parametrize("kw", [dict(no_clock_col=True), dict(extra=dict(clock_end=None)),
                                dict(drop_keys=("clock_end",))])
def test_a_missing_clock_observation_is_undetermined(tmp_path, cell, kw):
    build(tmp_path, {(cell, 2, 1): kw})
    v = verdict(tmp_path)
    assert v["overall"] == "undetermined" and v["undetermined_reasons"] == ["clock_unobserved"]
    assert v["lines"] == {} and v["guards"] == {}


def test_clock_mismatch_is_decided_before_clock_unobserved(tmp_path):
    build(tmp_path, {("BL", 2, 1): dict(no_clock_col=True), ("UL", 1, 1): dict(age_fn=lambda i: -1.66e9 if i == 7 else 1.0)})
    assert verdict(tmp_path)["undetermined_reasons"] == ["clock_mismatch"]


def test_a_void_run_without_the_clock_observation_is_not_read(tmp_path):
    build(tmp_path, {("BL", 2, 1): dict(played=10, no_clock_col=True), ("BL", 2, 2): {}})
    assert verdict(tmp_path)["overall"] == "pass"


# ---- P4: no pose lost for lack of a gyro --------------------------------------------------------------
def test_p4_passes_with_zero_frames_without_gyro_and_is_reported_next_to_the_starting_value(tmp_path):
    build(tmp_path)
    v = verdict(tmp_path)
    assert v["p4"]["pass"] is True and "P4" not in v["lines"]
    assert v["statements"] == {"starting_value_5_is_sound": "pass", "gyro_horizon_keeps_the_poses": "pass"}
    assert v["reported"]["UL"][1]["without_gyro"] == 0


@pytest.mark.parametrize("cell", ["U1", "B1", "UL", "BL"])
@pytest.mark.parametrize("summary", [
    dict(imu=3000, clouds=N, without_gyro=1, unpaired=0, stale=0, backlog=0, tf_failures=0),
    None, dict(imu=3000, clouds=N)])
def test_p4_fails_for_a_frame_without_gyro_or_a_missing_summary_in_any_cell(tmp_path, cell, summary):
    build(tmp_path, {(cell, 3, 1): dict(extra=dict(stopping_summary=summary))})
    v = verdict(tmp_path)
    assert v["p4"]["pass"] is False and v["p4"]["runs"][cell][3] is False
    assert v["statements"]["gyro_horizon_keeps_the_poses"] == "fail"
    # it does not void the run, and "5 is a sound starting value" (P1, P2, P3) does not read it
    assert v["cells"][cell]["valid"] == [1, 2, 3] and v["overall"] == "pass"
    assert v["statements"]["starting_value_5_is_sound"] == "pass"


def test_p4_reads_the_whole_run_and_every_valid_run(tmp_path):
    build(tmp_path, {("UL", 1, 1): dict(clock_fn=unjudged_from(0), extra=dict(
        stopping_summary=dict(imu=1, clouds=N, without_gyro=201, unpaired=0, stale=0, backlog=0, tf_failures=0)))})
    assert verdict(tmp_path)["p4"]["runs"]["UL"] == {1: False, 2: True, 3: True}


def test_p4_ignores_a_void_attempt(tmp_path):
    bad = dict(imu=1, clouds=N, without_gyro=5, unpaired=0, stale=0, backlog=0, tf_failures=0)
    build(tmp_path, {("B1", 2, 1): dict(played=10, extra=dict(stopping_summary=bad)), ("B1", 2, 2): {}})
    assert verdict(tmp_path)["p4"]["pass"] is True


def test_p4_does_not_change_the_exit_code(tmp_path, monkeypatch):
    build(tmp_path, {("B1", 1, 1): dict(extra=dict(stopping_summary=None))})
    monkeypatch.setattr(sys, "argv", ["r", str(tmp_path)])
    assert rv.main() == 0


# ---- the predictions that use the judged ages ---------------------------------------------------------
def test_bl_prediction_needs_a_hundred_judged_ages_in_the_window(tmp_path):
    build(tmp_path, {("BL", 1, 1): dict(clock_fn=unjudged_from(130), drops=100, age=1.0),
                     ("BL", 2, 1): dict(clock_fn=unjudged_from(129), drops=100, age=1.0)})
    rep = verdict(tmp_path)["reported"]["BL"]
    assert rep[1]["prediction_ok"] is True and rep[2]["prediction_ok"] is False


def test_ul_prediction_reads_the_judged_maximum_gyro_and_poses(tmp_path):
    build(tmp_path, {("UL", 1, 1): dict(age_fn=lambda i: 30.0 if i >= 250 else 6.0, clock_fn=unjudged_from(250)),
                     ("UL", 2, 1): dict(age=4.9), ("UL", 3, 1): dict(with_pose=N - 3)})
    rep = verdict(tmp_path)["reported"]["UL"]
    assert rep[1]["age_max"] == 6.0 and rep[1]["prediction_ok"] is True
    assert rep[2]["prediction_ok"] is False and rep[3]["prediction_ok"] is False


# ---- the 40x check of the clock (a committed synthetic fixture) --------------------------------------
def test_the_40x_clock_check_judges_no_status_after_the_player_exit():
    path = os.path.join(os.path.dirname(__file__), "data", "clock_check_40x_status.csv")
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    run = {"clock_end": 29.92040168}  # the last /clock value of the check
    status = [dict(age=float(r["pose_age"]), clock_seen=float(r["clock_seen"]), after=r["after_exit"] == "1")
              for r in rows]
    after = [s for s in status if s["after"]]
    assert len(status) == 302 and len(after) == 175
    assert not any(rv.judged(run, s) for s in after)
    judged = [s["age"] for s in status if rv.judged(run, s) and math.isfinite(s["age"])]
    assert 19.0 < max(judged) <= 20.0
    # the unjudged tail is what the old reading took: ages of 17.4 s falling to 0
    unjudged_after = [s["age"] for s in after if math.isfinite(s["age"])]
    assert max(unjudged_after) == pytest.approx(17.4, abs=0.01) and min(unjudged_after) == 0.0


# ---- P4 next to an undetermined verdict -------------------------------------------------------------
@pytest.mark.parametrize("skip", [("U1",), ("BL",), ("UL",), ("B1",)])
def test_p4_is_undetermined_when_a_cell_lacks_its_valid_runs(tmp_path, skip):
    build(tmp_path, skip=skip)
    v = verdict(tmp_path)
    assert v["overall"] == "undetermined"
    assert v["statements"]["gyro_horizon_keeps_the_poses"] == "undetermined"
    assert v["statements"]["starting_value_5_is_sound"] == "undetermined"


def test_p4_is_undetermined_with_a_cell_incomplete_even_if_a_run_failed(tmp_path):
    bad = dict(imu=1, clouds=N, without_gyro=1, unpaired=0, stale=0, backlog=0, tf_failures=0)
    build(tmp_path, {("UL", 1, 1): dict(extra=dict(stopping_summary=bad))}, skip=("BL",))
    assert verdict(tmp_path)["statements"]["gyro_horizon_keeps_the_poses"] == "undetermined"


@pytest.mark.parametrize("kw", [dict(no_clock_col=True), dict(age_fn=lambda i: -1.66e9 if i == 7 else 1.0)])
def test_p4_is_still_reported_when_the_clock_makes_the_verdict_undetermined(tmp_path, kw):
    bad = dict(imu=1, clouds=N, without_gyro=1, unpaired=0, stale=0, backlog=0, tf_failures=0)
    build(tmp_path, {("BL", 2, 1): kw, ("UL", 1, 1): dict(extra=dict(stopping_summary=bad))})
    v = verdict(tmp_path)
    assert v["overall"] == "undetermined" and v["undetermined_reasons"][0].startswith("clock_")
    assert v["p4"]["runs"]["UL"][1] is False and v["p4"]["pass"] is False
    assert v["statements"] == {"starting_value_5_is_sound": "undetermined", "gyro_horizon_keeps_the_poses": "fail"}


@pytest.mark.parametrize("gyro,expect", [(0, "pass"), (1, "fail")])
def test_p4_is_decided_when_only_a_guard_makes_the_verdict_undetermined(tmp_path, gyro, expect):
    # G-noise fails but every cell is complete: P4 reads the runs and is not undetermined with the verdict
    summary = dict(imu=3000, clouds=N, without_gyro=gyro, unpaired=0, stale=0, backlog=0, tf_failures=0)
    build(tmp_path, {("U1", 2, 1): dict(off=(0.2, 0, 0)), ("BL", 1, 1): dict(extra=dict(stopping_summary=summary))})
    v = verdict(tmp_path)
    assert v["overall"] == "undetermined" and v["undetermined_reasons"] == ["g_noise_failed"]
    assert v["statements"]["gyro_horizon_keeps_the_poses"] == expect
