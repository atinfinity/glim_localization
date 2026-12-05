"""r2_queue_verdict.py: void runs, guards, the fallback, P1 to P3 at their boundaries, on synthetic run directories."""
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
DEFAULT = {  # per cell: status age, final drops
    "U1": dict(age=0.05, drops=0), "B1": dict(age=0.05, drops=0), "UL": dict(age=10.0, drops=0),
    "UL8": dict(age=10.0, drops=0), "BL": dict(age=1.0, drops=80), "BL8": dict(age=2.0, drops=120)}
RATE = {"U1": 1.0, "B1": 1.0, "UL": 4.0, "BL": 4.0, "UL8": 8.0, "BL8": 8.0}


def write_run(root, cell, idx, attempt=1, off=(0.0, 0.0, 0), age=None, drops=None, played=N, received=N,
              with_pose=None, final="TRACKING", active=True, lost_at=None, summary=None, stamp_shift=0.0,
              age_fn=None):
    d = root / f"{cell}_{idx}_{attempt}"
    d.mkdir()
    base = DEFAULT[cell]
    age = base["age"] if age is None else age
    drops = base["drops"] if drops is None else drops
    with open(d / "status.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["stamp", "state", "pose_age", "input_backlog_drops", "processing_time"])
        for i in range(N):
            a = age_fn(i) if age_fn else age
            w.writerow([T0 + 0.1 * i, "LOST" if i == lost_at else "TRACKING", a, drops if i == N - 1 else 0, 0.05])
    dx, yaw, from_i, to_i = (tuple(off) + (N,))[:4] if len(off) == 3 else off
    with open(d / "pose.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["stamp", "x", "y", "z", "qx", "qy", "qz", "qw"])
        for i in range(N):
            on = from_i <= i < to_i
            h = math.radians(yaw if on else 0.0) / 2
            w.writerow([T0 + 0.1 * i + stamp_shift, 0.1 * i + (dx if on else 0.0), 0, 0, 0, 0, math.sin(h), math.cos(h)])
    json.dump(dict(cell=cell, rate=RATE[cell], bound=rv.CELLS[cell][0], run_index=idx, attempt=attempt,
                   scans_played=played, scans_received=received,
                   scans_with_pose=received if with_pose is None else with_pose, final_state=final,
                   active_before_play=active, stopping_summary_status_count=N if summary is None else summary,
                   pose_age_max=age, load1=1.0), open(d / "run.json", "w"))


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
    (dict(summary=N), True), (dict(summary=N - 1), False),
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


def test_g_load_uses_the_median_of_the_last_ten(tmp_path):
    high_last = lambda i: 3.0 if i >= N - 6 else (1.0 if i >= N - 10 else 0.1)    # 6 of 10 high: median 3.0
    low_last = lambda i: 3.0 if i >= N - 4 else (1.0 if i >= N - 10 else 9.0)     # 4 of 10 high: median 1.0
    build(tmp_path, {("UL", 1, 1): dict(age_fn=high_last)})
    assert verdict(tmp_path)["overall"] == "pass"
    d = tmp_path / "b"
    d.mkdir()
    build(d, {("UL", 1, 1): dict(age_fn=low_last)})
    assert verdict(d)["guards"]["g_load"]["fallback"] is True


def test_ul_lost_is_undetermined_without_a_fallback(tmp_path):
    build(tmp_path, {("UL", 2, 1): dict(lost_at=50, age=1.0)})
    write_run(tmp_path, "UL8", 1)
    v = verdict(tmp_path)
    assert v["overall"] == "undetermined" and "g_load_ul_lost" in v["undetermined_reasons"]
    assert v["bl_cell"] == "BL" and "fallback" not in v["guards"]["g_load"]


def test_ul_final_state_lost_alone_is_not_a_guard_failure(tmp_path):
    build(tmp_path, {("UL", 2, 1): dict(final="LOST")})   # only a LOST status counts
    assert verdict(tmp_path)["guards"]["g_load"]["lost"] is False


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
