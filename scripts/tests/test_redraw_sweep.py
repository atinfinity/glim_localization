"""Tests of sim/scripts/redraw_sweep.py with tiny generated datasets and synthetic runs: the drop scheme of S1', the datasets
that make writes, and the K reading (rule v1 through corridor_readings), its spread and its median times."""
import importlib.util
import json
import os
import sys
from decimal import Decimal

import pytest

HERE = os.path.dirname(__file__)
sys.path.insert(0, os.path.join(HERE, "..", "..", "sim", "scripts"))
import redraw_sweep as rs  # noqa: E402

_spec = importlib.util.spec_from_file_location("test_replay_drop", os.path.join(HERE, "test_replay_drop.py"))
td = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(td)  # make_dataset: 30 frames every 0.1 s from 5 s

END_S = 124.0


# --- make ------------------------------------------------------------------------------------------------------------

def test_the_default_plan_is_the_s1p_sets():
    sets = rs.plan(10, 11, Decimal("1.0"), Decimal("0.4"))
    assert [name for name, _ in sets] == [f"k{k}" for k in range(11, 21)]
    assert sets[0][1] == ["1.0", "1.4", "1.8", "2.2", "2.6", "3.0", "3.4", "3.8", "4.2", "4.6", "5.0"]
    assert len(sets[-1][1]) == 20 and sets[-1][1][-1] == "8.6"


def test_drop_times_are_exact_decimals():
    assert rs.drop_times(4, Decimal("0.1"), Decimal("0.1")) == ["0.1", "0.2", "0.3", "0.4"]


@pytest.mark.parametrize("count,first,start,step", [(0, 1, "1", "1"), (1, 0, "1", "1"), (1, 1, "-1", "1"), (1, 1, "1", "0")])
def test_a_bad_plan_is_refused(count, first, start, step):
    with pytest.raises(rs.SweepError):
        rs.plan(count, first, Decimal(start), Decimal(step))


def removed_seconds(root):
    meta = json.loads((root / "meta.json").read_text())
    return [round((s - td.BASE) / 1e9, 3) for s in meta["drop"]["removed_frame_stamps_ns"]], meta["num_frames"]


def test_make_writes_one_dataset_per_set_with_the_planned_drops(tmp_path):
    src = td.make_dataset(tmp_path / "src")
    out = tmp_path / "sweep"
    assert rs.main(["make", str(src), "--out", str(out), "--count", "3", "--first-k", "2", "--start", "0.5",
                    "--step", "0.3"]) == 0
    assert removed_seconds(out / "k2") == ([0.5, 0.8], td.NUM_FRAMES - 2)
    assert removed_seconds(out / "k3") == ([0.5, 0.8, 1.1], td.NUM_FRAMES - 3)
    assert removed_seconds(out / "k4") == ([0.5, 0.8, 1.1, 1.4], td.NUM_FRAMES - 4)
    manifest = json.loads((out / "sweep.json").read_text())
    assert [s["name"] for s in manifest["sets"]] == ["k2", "k3", "k4"]
    assert manifest["sets"][2]["drop_times_s"] == ["0.5", "0.8", "1.1", "1.4"]
    assert (out / "k4" / "traj_gt.txt").read_text() == (src / "traj_gt.txt").read_text()


def test_make_is_deterministic(tmp_path):
    src = td.make_dataset(tmp_path / "src")
    for name in ("a", "b"):
        assert rs.main(["make", str(src), "--out", str(tmp_path / name), "--count", "2", "--first-k", "1"]) == 0
    for k in ("k1", "k2"):
        assert (tmp_path / "a" / k / "meta.json").read_text() == (tmp_path / "b" / k / "meta.json").read_text()


def test_make_refuses_an_existing_output_and_a_drop_past_the_end(tmp_path, capsys):
    src = td.make_dataset(tmp_path / "src")
    (tmp_path / "exists").mkdir()
    assert rs.main(["make", str(src), "--out", str(tmp_path / "exists")]) == 2
    assert "already exists" in capsys.readouterr().err
    assert rs.main(["make", str(src), "--out", str(tmp_path / "late"), "--count", "1", "--first-k", "1",
                    "--start", "10"]) == 2
    assert "replay_drop.py failed for k1" in capsys.readouterr().err
    assert rs.main(["make", str(src), "--out", str(tmp_path / "bad"), "--step", "x"]) == 2


# --- read ------------------------------------------------------------------------------------------------------------

def truth_x(t):
    return 5.0 + 2.0 * t  # as test_corridor_readings: B from 33.7 s to 87.45 s, C from 87.45 s


def write_tum(path, rows):
    path.write_text("# t x y z qx qy qz qw\n" + "".join(" ".join(f"{v:.9f}" for v in r) + "\n" for r in rows))


def stamps():
    return [i / 10 for i in range(int(END_S * 10) + 1)]


def write_gt(path):
    write_tum(path, [[t, truth_x(t), 0.0, 1.0, 0.0, 0.0, 0.0, 1.0] for t in stamps()])
    return path


def write_run(root, ex, pre=2.0, odo=8.0):
    """A replay output with e_x = ex(t); frames.csv with one skipped frame (huge times, never counted)."""
    root.mkdir()
    write_tum(root / "traj_localization.txt", [[t, truth_x(t) + ex(t), 0.0, 1.0, 0.0, 0.0, 0.0, 1.0] for t in stamps()])
    rows = ["stamp_ns,result,state,t_preprocess_ms,t_odometry_ms", "0,skipped_no_imu,INITIALIZING,999,999"]
    rows += [f"{round(t * 1e9)},estimated,TRACKING,{pre},{odo}" for t in stamps()[1:]]
    (root / "frames.csv").write_text("\n".join(rows) + "\n")
    return root


def phase_of(t):
    return rs.cr.phase(truth_x(t))


def test_read_counts_k_and_k_b_and_the_spread_at_the_end_of_a(tmp_path):
    gt = write_gt(tmp_path / "gt.txt")
    good = write_run(tmp_path / "good", lambda t: 0.01, pre=2.0, odo=8.0)
    wide = write_run(tmp_path / "wide", lambda t: 0.6 if phase_of(t) == "B" else 0.04, pre=10.0, odo=30.0)
    lost = write_run(tmp_path / "lost", lambda t: 0.02 if phase_of(t) == "A" else 2.0, pre=3.0, odo=9.0)
    out = tmp_path / "r.json"
    assert rs.main(["read", "--gt", str(gt), str(good), str(wide), str(lost), str(tmp_path / "missing"),
                    "--json", str(out)]) == 0
    report = json.loads(out.read_text())
    runs = {r["run"]: r for r in report["runs"]}
    assert runs["good"]["recovers_C"] and runs["good"]["counts_B"]
    assert runs["wide"]["recovers_C"] and not runs["wide"]["counts_B"]
    assert not runs["lost"]["recovers_C"] and runs["lost"]["max_abs_ex_B"] == pytest.approx(2.0)
    assert "error" in runs["missing"]
    s = report["summary"]
    assert (s["n"], s["errors"], s["K"], s["K_B"]) == (4, 1, 2, 1)
    assert s["worst_max_abs_ex_B"] == pytest.approx(2.0)
    assert (s["ex_end_A_min"], s["ex_end_A_max"]) == (pytest.approx(0.01), pytest.approx(0.04))
    assert s["ex_end_A_spread"] == pytest.approx(0.03)
    n = len(stamps()) - 1
    assert s["frames"] == 3 * n  # the skipped frames and the missing run are not counted
    assert (s["median_preprocess_ms"], s["median_odometry_ms"], s["median_sum_ms"]) == (3.0, 9.0, 12.0)


def test_the_b_limit_is_inclusive(tmp_path, monkeypatch):
    gt = rs.cr.Truth(rs.cr.read_tum(write_gt(tmp_path / "gt.txt")))
    run = write_run(tmp_path / "run", lambda t: 0.0)
    for value, counts in ((0.5, True), (0.5000001, False)):
        monkeypatch.setattr(rs.cr, "rule", lambda *a, v=value: {"max_abs_ex_B": v, "recovers_C": True})
        assert rs.read_run(str(run), gt)[0]["counts_B"] is counts


def test_k_b_needs_the_recovery_in_c(tmp_path):
    gt = rs.cr.Truth(rs.cr.read_tum(write_gt(tmp_path / "gt.txt")))
    run = write_run(tmp_path / "run", lambda t: 0.15 if phase_of(t) == "C" else 0.0)
    r = rs.read_run(str(run), gt)[0]
    assert r["max_abs_ex_B"] == pytest.approx(0.0, abs=1e-6) and not r["recovers_C"] and not r["counts_B"]


def test_a_run_without_a_pose_in_b_is_an_error(tmp_path):
    gt = write_gt(tmp_path / "gt.txt")
    run = write_run(tmp_path / "short", lambda t: 0.0)
    lines = (run / "traj_localization.txt").read_text().splitlines()
    (run / "traj_localization.txt").write_text("\n".join(lines[:100]) + "\n")  # up to 9.9 s, phase A only
    report = rs.read(type("A", (), {"gt": str(gt), "runs": [str(run)]}))
    assert report["runs"][0]["error"] == "no pose in B" and report["summary"]["K"] == 0


def test_the_table_shows_the_set_reading(tmp_path, capsys):
    gt = write_gt(tmp_path / "gt.txt")
    runs = [str(write_run(tmp_path / f"k{k}", lambda t, k=k: 0.001 * k if t > 30 else 0.5)) for k in (11, 12)]
    assert rs.main(["read", "--gt", str(gt), *runs]) == 0
    text = capsys.readouterr().out
    assert "| k11 | 1241 | +0.011 | 0.01 | yes | yes |" in text
    assert "| 2 | 2 of 2 | 2 of 2 | 0.01 | +0.011 .. +0.012 | 0.001 | 10.00 (2.00 + 8.00) | 2480 |" in text


def test_a_missing_ground_truth_is_exit_2(tmp_path):
    assert rs.main(["read", "--gt", str(tmp_path / "none.txt"), str(tmp_path)]) == 2
