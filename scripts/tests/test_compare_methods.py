import json
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import compare_methods  # noqa: E402

MS = 1000000  # ns


def test_latency_pairs_by_stamp():
    clouds = [(100 * MS, 1000 * MS), (200 * MS, 1100 * MS), (300 * MS, 1200 * MS)]
    # The pose of 200 ms is missing; one pose stamp is 0.4 ms off (within the tolerance), one matches no cloud.
    poses = [(100 * MS, 1020 * MS), (300 * MS + 400000, 1250 * MS), (450 * MS, 1300 * MS)]
    latencies, missing, unmatched = compare_methods.latency(clouds, poses, stamp_tol_ns=MS)
    assert latencies == pytest.approx([20.0, 50.0])
    assert missing == 1
    assert unmatched == 1


def test_latency_counts_a_second_pose_of_one_cloud_as_unmatched():
    clouds = [(100 * MS, 1000 * MS)]
    poses = [(100 * MS, 1010 * MS), (100 * MS, 1030 * MS)]
    latencies, missing, unmatched = compare_methods.latency(clouds, poses, stamp_tol_ns=MS)
    assert latencies == pytest.approx([10.0])  # the first received
    assert (missing, unmatched) == (0, 1)


def test_latency_without_poses():
    latencies, missing, unmatched = compare_methods.latency([(1, 2), (3, 4)], [], stamp_tol_ns=MS)
    assert (latencies, missing, unmatched) == ([], 2, 0)


def test_cpu_usage():
    # 1.5 s of CPU (150 ticks at 100 Hz) over 10 s between the first and the last of 101 clouds
    resources = {"clk_tck": 100, "cpu_first": [0, 1000], "cpu_last": [10 * 1000 * MS, 1150]}
    per_scan, percent = compare_methods.cpu_usage(resources, 101)
    assert per_scan == pytest.approx(15.0)
    assert percent == pytest.approx(15.0)
    assert compare_methods.cpu_usage({"clk_tck": 100, "cpu_first": None, "cpu_last": None}, 10) == (None, None)


def test_summarize_and_table():
    runs = [{"latency_median_ms": v, "pose_fraction": 1.0, "ate_trans_rmse_mm": None, "num_clouds": 601}
            for v in (12.0, 10.0, 11.0)]
    summary = compare_methods.summarize(runs)
    assert summary["latency_median_ms"] == {"median": 11.0, "min": 10.0, "max": 12.0, "valid": 3, "runs": 3}
    assert summary["ate_trans_rmse_mm"] == {"valid": 0, "runs": 3}  # no value in any run
    table = compare_methods.format_table({"glim": summary}, {"glim": 3})
    lines = table.splitlines()
    assert lines[0].startswith("| Method | Runs | Outcomes | Tracked share | ATE trans RMSE [mm] |")
    cells = [c.strip() for c in lines[2].strip("|").split("|")]
    header = [c.strip() for c in lines[0].strip("|").split("|")]
    row = dict(zip(header, cells))
    assert row["Method"] == "glim_localization"
    assert row["Runs"] == "3"
    assert row["Latency median [ms]"] == "11.0 (10.0 to 12.0)"
    assert row["Scans with a pose"] == "1.000"  # no range when all runs agree
    assert row["ATE trans RMSE [mm]"] == "n/a [0 of 3 runs]"


def test_summarize_shows_a_failed_run():
    # Run 2 produced no pose, so it has no accuracy; the other two still give a median, and the cell says
    # that one run is missing instead of hiding it.
    runs = [{"ate_trans_rmse_mm": 3.0, "accuracy_error": None},
            {"ate_trans_rmse_mm": None, "accuracy_error": "no poses"},
            {"ate_trans_rmse_mm": 5.0, "accuracy_error": None}]
    summary = compare_methods.summarize(runs)
    assert summary["ate_trans_rmse_mm"] == {"median": 4.0, "min": 3.0, "max": 5.0, "valid": 2, "runs": 3}
    assert "accuracy_error" not in summary  # text, not a metric
    row = compare_methods.format_table({"glim": summary}, {"glim": 3}).splitlines()[2]
    assert "| 4.0 (3.0 to 5.0) [2 of 3 runs] |" in row
    assert compare_methods.cell(None, "{:.1f}") == "n/a"


def write_run(run_dir, offset_m, latency_ms, skip=()):
    """A 10 s straight line at 1 m/s, 10 Hz clouds; poses offset in x by offset_m, some skipped."""
    os.makedirs(run_dir)
    with open(run_dir / "clouds.csv", "w") as clouds, open(run_dir / "poses.csv", "w") as poses, \
            open(run_dir / "traj.txt", "w") as traj:
        clouds.write("stamp_ns,recv_ns\n")
        poses.write("stamp_ns,recv_ns,x,y,z,qx,qy,qz,qw\n")
        for i in range(101):
            stamp = i * 100 * MS
            recv = 5000 * MS + stamp
            clouds.write(f"{stamp},{recv}\n")
            if i in skip:
                continue
            x = 0.1 * i + offset_m
            poses.write(f"{stamp},{recv + int(latency_ms * MS)},{x},0,1,0,0,0,1\n")
            traj.write(f"{stamp * 1e-9:.9f} {x:.9f} 0 1 0 0 0 1\n")
    resources = {"clk_tck": 100, "cpu_first": [5000 * MS, 0], "cpu_last": [15000 * MS, 200],
                 "vm_hwm_kb": 2048, "rss_kb": [[0, 1024], [1, 2000]]}
    with open(run_dir / "resources.json", "w") as handle:
        json.dump(resources, handle)


def test_main_end_to_end(tmp_path):
    with open(tmp_path / "gt.txt", "w") as gt:
        for i in range(1001):  # 100 Hz
            gt.write(f"{i * 0.01:.9f} {0.01 * i:.9f} 0 1 0 0 0 1\n")
    bench = tmp_path / "bench"
    write_run(bench / "glim" / "run1", 0.002, 20.0)
    write_run(bench / "glim" / "run2", 0.004, 30.0)
    write_run(bench / "lidarloc" / "run1", 0.010, 5.0, skip=(50, 51))
    write_run(bench / "lidarloc" / "run2", 0.010, 5.0)
    os.makedirs(bench / "bag")  # not a method
    assert compare_methods.main(["--bench", str(bench), "--gt", str(tmp_path / "gt.txt"), "--settle", "2"]) == 0

    report = json.load(open(bench / "benchmark.json"))
    assert list(report["methods"]) == ["glim", "lidarloc"]
    glim = report["methods"]["glim"]
    run1 = glim["runs"]["run1"]
    assert run1["ate_trans_rmse_mm"] == pytest.approx(2.0, abs=1e-3)
    assert run1["num_evaluated"] == 81  # 2 s settle from the first cloud: stamps 2.0 to 10.0 s
    assert run1["rpe_trans_rmse_mm"] == pytest.approx(0.0, abs=1e-3)
    assert run1["latency_median_ms"] == pytest.approx(20.0)
    assert run1["cpu_ms_per_scan"] == pytest.approx(20.0)  # 2 s of CPU over 100 scan periods
    assert run1["cpu_percent"] == pytest.approx(20.0)
    assert run1["peak_rss_mib"] == pytest.approx(2.0)
    assert glim["summary"]["latency_median_ms"] == {"median": 25.0, "min": 20.0, "max": 30.0,
                                                    "valid": 2, "runs": 2}
    lidarloc = report["methods"]["lidarloc"]["runs"]["run1"]
    assert lidarloc["missing_poses"] == 2
    assert lidarloc["pose_fraction"] == pytest.approx(99 / 101)
    assert lidarloc["ate_rot_rmse_deg"] == pytest.approx(0.0, abs=1e-6)
    table = open(bench / "benchmark.md").read()
    assert "| glim_localization | 2 | 2 pass | 1.000 | 3.0 (2.0 to 4.0) |" in table
    assert "lidar_localization_ros2 NDT (IMU, default) | 2 |" in table
    assert not math.isnan(lidarloc["ate_trans_rmse_mm"])
    assert lidarloc["outcome"] == "pass" and run1["outcome"] == "pass"
    assert lidarloc["tracked_share"] == pytest.approx(79 / 81)  # 2 of the 81 clouds of the window have no pose


def test_svg(tmp_path):
    summary = {"latency_median_ms": {"median": 10.0, "min": 9.0, "max": 11.0},
               "latency_p95_ms": {"median": 12.0, "min": 12.0, "max": 12.0},
               "ate_trans_rmse_mm": {"median": 3.0, "min": 3.0, "max": 3.5}}
    path = tmp_path / "chart.svg"
    compare_methods.plot_svg({"glim": summary, "lidarloc": summary}, str(path))
    text = path.read_text()
    assert text.startswith("<svg ") and text.rstrip().endswith("</svg>")
    assert "10.0 (p95 12.0)" in text and "glim_localization" in text


# ---- outcomes (synthetic runs: 1 m/s on x, 10 Hz clouds, ground truth at 100 Hz) ----

def write_gt(path, seconds):
    with open(path, "w") as gt:
        for i in range(int(seconds * 100) + 1):
            gt.write(f"{i * 0.01:.9f} {0.01 * i:.9f} 0 1 0 0 0 1\n")


def make_run(run_dir, pose=lambda i: (0.1 * i, 0, 1, 0, 0, 0, 1), n=101, raw_poses=None, node_exited=False,
             map_ref=None, hwm=2048):
    """pose(i) -> 7 numbers or None (no pose for cloud i); raw_poses: extra (stamp_ns, 7 numbers) published
    after the others. Like the recorder, poses.csv and traj.txt hold the same poses."""
    os.makedirs(run_dir, exist_ok=True)
    rows = []
    with open(run_dir / "clouds.csv", "w") as clouds:
        clouds.write("stamp_ns,recv_ns\n")
        for i in range(n):
            stamp = i * 100 * MS
            clouds.write(f"{stamp},{5000 * MS + stamp}\n")
            if pose(i) is not None:
                rows.append((stamp, pose(i)))
    rows += list(raw_poses or [])
    with open(run_dir / "poses.csv", "w") as poses, open(run_dir / "traj.txt", "w") as traj:
        poses.write("stamp_ns,recv_ns,x,y,z,qx,qy,qz,qw\n")
        for stamp, p in rows:
            poses.write(f"{stamp},{5000 * MS + stamp + 10 * MS}," + ",".join(repr(float(v)) for v in p) + "\n")
            traj.write(f"{stamp * 1e-9:.9f} " + " ".join(f"{float(v):.9f}" for v in p) + "\n")
    with open(run_dir / "resources.json", "w") as handle:
        json.dump({"clk_tck": 100, "cpu_first": [5000 * MS, 0], "cpu_last": [5000 * MS + n * 100 * MS, 100],
                   "vm_hwm_kb": hwm, "node_exited": node_exited}, handle)
    if map_ref is not None:
        with open(run_dir / "map_ref.json", "w") as handle:
            json.dump(map_ref, handle)


def outcome_of(tmp_path, **kwargs):
    gt = compare_methods.evaluate.read_tum(str(tmp_path / "gt.txt"), "gt") if (tmp_path / "gt.txt").exists() else None
    if gt is None:
        write_gt(tmp_path / "gt.txt", 70)
        gt = compare_methods.evaluate.read_tum(str(tmp_path / "gt.txt"), "gt")
    run_dir = tmp_path / f"run_{len(os.listdir(tmp_path))}"
    make_run(run_dir, **kwargs)
    return compare_methods.run_metrics(str(run_dir), gt, 2.0, MS)


def test_outcome_pass_and_inaccurate(tmp_path):
    assert outcome_of(tmp_path)["outcome"] == "pass"
    run = outcome_of(tmp_path, pose=lambda i: (0.1 * i + 0.003, 0, 1, 0, 0, 0, 1))
    assert (run["outcome"], run["tracked_share"]) == ("pass", 1.0)
    run = outcome_of(tmp_path, pose=lambda i: (0.1 * i + (0.3 if i > 50 else 0), 0, 1, 0, 0, 0, 1))
    assert run["outcome"] == "inaccurate"  # beyond 0.1 m, within 1.0 m
    assert run["tracked_share"] == pytest.approx(31 / 81)  # clouds 20..50 are tracked
    rot = math.radians(2.0) / 2
    run = outcome_of(tmp_path, pose=lambda i: (0.1 * i, 0, 1, 0, 0, math.sin(rot), math.cos(rot)))
    assert (run["outcome"], run["tracked_share"]) == ("inaccurate", 0.0)  # 2 deg


def test_outcome_diverged(tmp_path):
    run = outcome_of(tmp_path, pose=lambda i: (0.1 * i + (1.5 if i >= 60 else 0), 0, 1, 0, 0, 0, 1))
    assert run["outcome"] == "diverged"
    assert run["time_to_failure_s"] == pytest.approx(6.0)
    rot = math.radians(12.0) / 2
    assert outcome_of(tmp_path, pose=lambda i: (0.1 * i, 0, 1, 0, 0, math.sin(rot), math.cos(rot)))["outcome"] == "diverged"
    assert outcome_of(tmp_path, pose=lambda i: (0.1 * i + 0.99, 0, 1, 0, 0, 0, 1))["outcome"] == "inaccurate"
    assert outcome_of(tmp_path, pose=lambda i: (0.1 * i + 1.01, 0, 1, 0, 0, 0, 1))["outcome"] == "diverged"


def test_outcome_non_finite_pose_diverges(tmp_path):
    for bad in (float("nan"), float("inf")):
        run = outcome_of(tmp_path, pose=lambda i: (bad if i == 70 else 0.1 * i, 0, 1, 0, 0, 0, 1))
        assert run["outcome"] == "diverged"
    zero_quat = outcome_of(tmp_path, pose=lambda i: (0.1 * i, 0, 1, 0, 0, 0, 0 if i == 70 else 1))
    assert zero_quat["outcome"] == "diverged"


def test_outcome_stopped_and_tracked_share(tmp_path):
    # perfect poses that end at 30 s of a 60 s bag
    run = outcome_of(tmp_path, n=601, pose=lambda i: (0.1 * i, 0, 1, 0, 0, 0, 1) if i <= 300 else None)
    assert run["outcome"] == "stopped"
    assert run["time_to_failure_s"] == pytest.approx(30.0)
    assert run["tracked_share"] == pytest.approx(281 / 581)  # about 0.5: poses of 20..300 over clouds 20..600
    # the node exited during the run, although the poses reach the end
    assert outcome_of(tmp_path, node_exited=True)["outcome"] == "stopped"
    # a gap at the end of exactly 1.0 s is not "stopped"
    ends = lambda last: dict(n=601, pose=lambda i: (0.1 * i, 0, 1, 0, 0, 0, 1) if i <= last else None)
    assert outcome_of(tmp_path, **ends(590))["outcome"] == "pass"
    assert outcome_of(tmp_path, **ends(589))["outcome"] == "stopped"


def test_outcome_diverged_before_stopped(tmp_path):
    run = outcome_of(tmp_path, pose=lambda i: (0.1 * i + 2.0, 0, 1, 0, 0, 0, 1) if i <= 50 else None)
    assert run["outcome"] == "diverged"


def test_outcome_incomplete_and_denominator(tmp_path):
    run = outcome_of(tmp_path, pose=lambda i: (0.1 * i, 0, 1, 0, 0, 0, 1) if i % 2 == 0 else None)
    assert run["outcome"] == "incomplete"
    assert run["tracked_share"] == pytest.approx(41 / 81)  # over all clouds of the window, not over the poses
    # 90 percent answered is the limit: 81 clouds, 73 poses = 0.901 pass; 72 poses = 0.889 incomplete
    assert outcome_of(tmp_path, pose=lambda i: None if 20 <= i < 28 else (0.1 * i, 0, 1, 0, 0, 0, 1))["outcome"] == "pass"
    assert outcome_of(tmp_path, pose=lambda i: None if 20 <= i < 29 else (0.1 * i, 0, 1, 0, 0, 0, 1))["outcome"] == "incomplete"


def test_outcome_no_pose_cases(tmp_path):
    assert outcome_of(tmp_path, pose=lambda i: None)["outcome"] == "no_pose"  # empty poses.csv
    one = outcome_of(tmp_path, pose=lambda i: (0.1 * i, 0, 1, 0, 0, 0, 1) if i == 50 else None)
    assert one["outcome"] == "no_pose"
    # poses only before the settle window
    assert outcome_of(tmp_path, pose=lambda i: (0.1 * i, 0, 1, 0, 0, 0, 1) if i < 20 else None)["outcome"] == "no_pose"
    # poses whose stamp matches no cloud
    off = [(i * 100 * MS + 5 * MS, (0.1 * i, 0, 1, 0, 0, 0, 1)) for i in range(21, 100)]
    assert outcome_of(tmp_path, pose=lambda i: None, raw_poses=off)["outcome"] == "no_pose"


def test_outcome_ignores_poses_before_the_window(tmp_path):
    # a wrong pose at 1 s (before the 2 s settle) does not diverge the run
    run = outcome_of(tmp_path, pose=lambda i: (50.0 if i == 10 else 0.1 * i, 0, 1, 0, 0, 0, 1))
    assert run["outcome"] == "pass"


def test_every_published_pose_in_the_window_is_judged(tmp_path):
    # a second, wrong pose for the cloud of 5 s, and poses that match no cloud: still "a pose" of the method
    # (the share counts one pose per cloud, so it stays 1.0)
    dup = outcome_of(tmp_path, raw_poses=[(50 * 100 * MS, (99, 0, 1, 0, 0, 0, 1))])
    assert dup["outcome"] == "diverged" and dup["tracked_share"] == 1.0 and dup["unmatched_poses"] == 1
    off = outcome_of(tmp_path, raw_poses=[(i * 100 * MS + 50 * MS, (0.1 * i + 50, 0, 1, 0, 0, 0, 1)) for i in range(30, 90)])
    assert off["outcome"] == "diverged"
    near = outcome_of(tmp_path, raw_poses=[(50 * 100 * MS, (5.0 + 0.3, 0, 1, 0, 0, 0, 1))])
    assert near["outcome"] == "inaccurate" and near["tracked_share"] == 1.0


def test_pose_without_ground_truth_is_an_error_only_inside_the_window(tmp_path):
    write_gt(tmp_path / "gt.txt", 70)
    gt = compare_methods.evaluate.read_tum(str(tmp_path / "gt.txt"), "gt")
    gt.timestamps[:] = gt.timestamps + 5.0  # the ground truth starts at 5 s
    early = tmp_path / "early"
    make_run(early, pose=lambda i: (0.1 * i, 0, 1, 0, 0, 0, 1))
    assert compare_methods.run_metrics(str(early), gt, 2.0, MS)["outcome"] == "error"
    gt.timestamps[:] = gt.timestamps - 5.0
    shifted = (gt.timestamps + 1.0, gt.positions_xyz, gt.orientations_quat_wxyz[:, [1, 2, 3, 0]])  # starts at 1 s
    rows = [{"stamp_ns": str(i * 100 * MS), "x": "0", "y": "0", "z": "1", "qx": "0", "qy": "0", "qz": "0", "qw": "1"} for i in range(101)]
    # ground truth starting at 1 s: the poses before 2 s have none, which is fine; the later ones do
    late = (shifted[0][shifted[0] >= 1.0], shifted[1][shifted[0] >= 1.0], shifted[2][shifted[0] >= 1.0])
    assert compare_methods.classify([i * 100 * MS for i in range(101)], rows, late, 2.0, MS)["outcome"] != "error"


def test_a_bad_pose_before_the_window_does_not_spoil_the_accuracy(tmp_path):
    for bad in (float("nan"), float("inf")):
        run = outcome_of(tmp_path, pose=lambda i: (bad if i == 5 else 0.1 * i + 0.003, 0, 1, 0, 0, 0, 1))
        assert run["outcome"] == "pass" and run["ate_trans_rmse_mm"] == pytest.approx(3.0, abs=1e-3)
        assert run["num_evaluated"] == 81
    # inside the window it is a divergence, without an ATE that leaves the pose out
    run = outcome_of(tmp_path, pose=lambda i: (float("nan") if i == 50 else 0.1 * i, 0, 1, 0, 0, 0, 1))
    assert run["outcome"] == "diverged" and run["ate_trans_rmse_mm"] is None


def test_a_pose_past_the_ground_truth_that_matches_no_cloud_is_counted(tmp_path):
    write_gt(tmp_path / "gt.txt", 10)  # the clouds end at 10 s
    late = [(10030 * MS, (float("nan"), 0, 1, 0, 0, 0, 1)), (10050 * MS, (99.0, 0, 1, 0, 0, 0, 1))]
    run = outcome_of(tmp_path, raw_poses=late)
    assert run["outcome"] == "pass" and run["poses_without_gt"] == 2
    assert run["ate_trans_rmse_mm"] == pytest.approx(0.0, abs=1e-3) and run["num_evaluated"] == 81


def test_broken_poses_csv_is_an_error_not_a_divergence(tmp_path):
    gt = compare_methods.evaluate.read_tum(str(write_gt(tmp_path / "gt.txt", 70) or tmp_path / "gt.txt"), "gt")
    run = tmp_path / "run"
    make_run(run)
    text = (run / "poses.csv").read_text()
    for broken in (text.replace(",x,y,z,", ",px,py,pz,", 1),
                   text.replace(text.splitlines()[50], ",".join(text.splitlines()[50].split(",")[:4])),
                   text.replace(text.splitlines()[50].split(",")[2], "abc", 1)):
        (run / "poses.csv").write_text(broken)
        assert compare_methods.safe_run(str(run), gt, 2.0, MS)["outcome"] == "error"


def test_traj_must_agree_with_poses_csv(tmp_path):
    gt = compare_methods.evaluate.read_tum(str(write_gt(tmp_path / "gt.txt", 70) or tmp_path / "gt.txt"), "gt")
    run = tmp_path / "run"
    make_run(run)
    traj = (run / "traj.txt").read_text()
    for text in (None, "".join(traj.splitlines(True)[:40]), traj.replace("5.100000000 ", "5.100000000 9", 1)):
        if text is None:
            os.remove(run / "traj.txt")
        else:
            (run / "traj.txt").write_text(text)
        assert compare_methods.safe_run(str(run), gt, 2.0, MS)["outcome"] == "error"


def test_node_gone_at_the_end_is_stopped(tmp_path):
    assert outcome_of(tmp_path, hwm=None)["outcome"] == "stopped"  # the recorder found no VmHWM


def test_outcome_error_without_clouds(tmp_path):
    run = outcome_of(tmp_path, n=0)
    assert run["outcome"] == "error"


def test_mixed_cell_prints_counts_not_ate(tmp_path):
    good = outcome_of(tmp_path)
    bad = outcome_of(tmp_path, pose=lambda i: (0.1 * i + (2.0 if i > 50 else 0), 0, 1, 0, 0, 0, 1))
    summary = compare_methods.summarize([good, bad, good])
    assert summary["outcomes"] == {"pass": 2, "diverged": 1}
    row = compare_methods.format_table({"glim": summary}, {"glim": 3}).splitlines()[2]
    assert "2 pass, 1 diverged" in row
    assert "ATE" not in row and "mm" not in row
    assert row.count("2 pass, 1 diverged") == 5  # outcomes and the four gated columns
    only_good = compare_methods.format_table({"glim": compare_methods.summarize([good, good])}, {"glim": 2}).splitlines()[2]
    assert "2 pass" in only_good and only_good.count("2 pass") == 1


# ---- maps mode ----

MAP_JSON = {"variant": "same", "export_sha256": "e" * 64, "map_tree_sha256": "t" * 64}


def make_maps(tmp_path, runs=("run1", "run2"), methods=("glim", "lidarloc"), variants=("same", "walls"), bad=None):
    """bad: {(variant, method, run): kwargs for make_run}"""
    write_gt(tmp_path / "gt.txt", 12)
    for v in variants:
        ref = dict(MAP_JSON, variant=v)
        os.makedirs(tmp_path / "bench" / "maps" / v, exist_ok=True)
        with open(tmp_path / "bench" / "maps" / v / "map.json", "w") as handle:
            json.dump(ref, handle)
        for m in methods:
            for r in runs:
                make_run(tmp_path / "bench" / "maps" / v / m / r, map_ref=ref, **(bad or {}).get((v, m, r), {}))
    return ["--maps", "--bench", str(tmp_path / "bench"), "--gt", str(tmp_path / "gt.txt")]


def report_of(tmp_path):
    return json.load(open(tmp_path / "bench" / "benchmark_maps.json"))


def test_maps_all_pass(tmp_path, capsys):
    args = make_maps(tmp_path)
    assert compare_methods.main(args) == 0
    out = capsys.readouterr().out
    assert "Session: valid" in out and "Shifted control (glim, same): ok" in out
    report = report_of(tmp_path)
    assert report["variants"] == ["same", "walls"] and report["shifted_control"]["outcome_shift_0.5m"] == "inaccurate"
    assert "| walls | glim_localization | 2 | 2 pass | 1.000 |" in out


def test_maps_failure_on_a_changed_map_is_counted(tmp_path, capsys):
    args = make_maps(tmp_path, bad={("walls", "lidarloc", "run2"): {"pose": lambda i: (0.1 * i, 0, 1, 0, 0, 0, 1) if i < 40 else None}})
    assert compare_methods.main(args) == 0  # session is valid: the failure is a result
    out = capsys.readouterr().out
    row = [l for l in out.splitlines() if l.startswith("| walls | lidar")][0]
    assert "1 pass, 1 stopped" in row
    assert "| 0.2" in row or "| 0.1" in row or "| 0.3" in row  # tracked share is the minimum, a low number


def test_maps_invalid_session_when_same_fails(tmp_path, capsys):
    args = make_maps(tmp_path, bad={("same", "lidarloc", "run1"): {"pose": lambda i: (0.1 * i, 0, 1, 0, 0, 0, 1) if i % 2 else None}})
    assert compare_methods.main(args) == 3
    assert "INVALID" in capsys.readouterr().out
    assert report_of(tmp_path)["session_valid"] is False


def test_maps_session_needs_95_percent_answered(tmp_path):
    # 81 window clouds, pass requires >= 73; 95 percent is 77 poses: 4 missing is a pass run but an invalid session
    args = make_maps(tmp_path, bad={("same", "glim", "run1"): {"pose": lambda i: None if 30 <= i < 34 else (0.1 * i, 0, 1, 0, 0, 0, 1)}})
    assert compare_methods.main(args) == 0  # 77/81 = 0.950: valid
    args = make_maps(tmp_path, bad={("same", "glim", "run1"): {"pose": lambda i: None if 30 <= i < 35 else (0.1 * i, 0, 1, 0, 0, 0, 1)}})
    assert compare_methods.main(args) == 3  # 76/81 = 0.938: invalid


def test_maps_missing_run_or_method_is_an_error(tmp_path, capsys):
    args = make_maps(tmp_path)
    import shutil
    shutil.rmtree(tmp_path / "bench" / "maps" / "walls" / "glim" / "run2")
    assert compare_methods.main(args) == 1
    assert report_of(tmp_path)["cells"]["walls/glim"]["summary"]["outcomes"] == {"pass": 1, "error": 1}
    shutil.rmtree(tmp_path / "bench" / "maps" / "walls" / "lidarloc")
    assert compare_methods.main(args) == 1
    assert report_of(tmp_path)["cells"]["walls/lidarloc"]["summary"]["outcomes"] == {"error": 2}


def test_maps_variant_without_any_run_is_an_error(tmp_path):
    args = make_maps(tmp_path)
    os.makedirs(tmp_path / "bench" / "maps" / "added")
    json.dump(dict(MAP_JSON, variant="added"), open(tmp_path / "bench" / "maps" / "added" / "map.json", "w"))
    assert compare_methods.main(args) == 1
    assert report_of(tmp_path)["cells"]["added/glim"]["summary"]["outcomes"] == {"error": 2}


def test_maps_map_ref_mismatch_is_an_error(tmp_path):
    args = make_maps(tmp_path)
    ref = tmp_path / "bench" / "maps" / "walls" / "glim" / "run1" / "map_ref.json"
    json.dump(dict(MAP_JSON, variant="walls", export_sha256="x" * 64), open(ref, "w"))
    assert compare_methods.main(args) == 1
    run = report_of(tmp_path)["cells"]["walls/glim"]["runs"]["run1"]
    assert run["outcome"] == "error" and "export_sha256" in run["error"]
    os.remove(ref)  # no map_ref.json at all
    assert compare_methods.main(args) == 1


def test_maps_missing_map_json_is_an_error(tmp_path):
    args = make_maps(tmp_path)
    os.remove(tmp_path / "bench" / "maps" / "walls" / "map.json")
    assert compare_methods.main(args) == 1


def test_maps_failed_shifted_control_is_exit_1(tmp_path, monkeypatch):
    args = make_maps(tmp_path)
    monkeypatch.setattr(compare_methods, "shifted_control", lambda *a: {"ok": False})
    assert compare_methods.main(args) == 1


def test_shifted_control_outcomes(tmp_path):
    args = make_maps(tmp_path)
    gt = compare_methods.evaluate.read_tum(args[-1], "gt")
    got = compare_methods.shifted_control(str(tmp_path / "bench/maps/same/glim/run1"), gt, 2.0, MS)
    assert got == {"ok": True, "outcome_shift_0.5m": "inaccurate", "outcome_shift_2m": "diverged"}


def test_maps_glim_failing_on_same_is_an_invalid_session_not_a_failed_control(tmp_path, capsys):
    off = {"pose": lambda i: (0.1 * i + 1.2, 0, 1, 0, 0, 0, 1)}
    args = make_maps(tmp_path, bad={("same", "glim", "run1"): off})
    assert compare_methods.main(args) == 3
    assert "not evaluated" in capsys.readouterr().out
    assert report_of(tmp_path)["shifted_control"]["ok"] is None


def test_maps_without_glim_is_an_invalid_session(tmp_path):
    args = make_maps(tmp_path, methods=("lidarloc",))
    assert compare_methods.main(args) == 3


def test_maps_map_directory_is_not_a_method(tmp_path):
    args = make_maps(tmp_path)
    os.makedirs(tmp_path / "bench/maps/walls/map")
    assert compare_methods.main(args) == 0


def test_plain_mode_ignores_the_maps_directory(tmp_path):
    write_gt(tmp_path / "gt.txt", 12)
    make_run(tmp_path / "bench" / "glim" / "run1")
    os.makedirs(tmp_path / "bench" / "maps" / "same")
    assert compare_methods.main(["--bench", str(tmp_path / "bench"), "--gt", str(tmp_path / "gt.txt")]) == 0
    assert list(json.load(open(tmp_path / "bench" / "benchmark.json"))["methods"]) == ["glim"]


# ---- gates, expected runs, stale files ----

def test_svg_and_json_do_not_show_ate_of_a_failed_cell(tmp_path):
    write_gt(tmp_path / "gt.txt", 70)
    bench = tmp_path / "bench"
    make_run(bench / "glim" / "run1", n=601, pose=lambda i: (0.1 * i, 0, 1, 0, 0, 0, 1) if i <= 300 else None)
    make_run(bench / "lidarloc" / "run1", n=601, pose=lambda i: (0.1 * i + 0.013, 0, 1, 0, 0, 0, 1))
    svg = tmp_path / "chart.svg"
    assert compare_methods.main(["--bench", str(bench), "--gt", str(tmp_path / "gt.txt"), "--svg", str(svg)]) == 0
    text = svg.read_text()
    assert "1 stopped" in text and "glim_localization: 0.00" not in text
    assert "<title>glim_localization" not in text.split("ATE translation")[1]
    summary = json.load(open(bench / "benchmark.json"))["methods"]["glim"]["summary"]
    assert "median" not in summary["ate_trans_rmse_mm"] and "median" not in summary["ate_trans_max_mm"]
    assert "median" in json.load(open(bench / "benchmark.json"))["methods"]["lidarloc"]["summary"]["ate_trans_max_mm"]


def test_all_zero_ate_does_not_crash_the_chart(tmp_path):
    summary = {"latency_median_ms": {"median": 1.0}, "ate_trans_rmse_mm": {"median": 0.0}}
    compare_methods.plot_svg({"glim": summary}, str(tmp_path / "c.svg"))


def test_maps_ate_max_is_gated(tmp_path, capsys):
    args = make_maps(tmp_path, bad={("walls", "glim", "run2"): {"pose": lambda i: (0.1 * i, 0, 1, 0, 0, 0, 1) if i < 40 else None}})
    assert compare_methods.main(args) == 0
    row = [l for l in capsys.readouterr().out.splitlines() if l.startswith("| walls | glim")][0]
    assert row.split("|")[7].strip() == "n/a"  # ATE max column: the stopped run hides it for the cell


def test_plain_run_without_resources_is_an_error(tmp_path):
    write_gt(tmp_path / "gt.txt", 12)
    bench = tmp_path / "bench"
    make_run(bench / "glim" / "run1")
    make_run(bench / "glim" / "run2")
    os.remove(bench / "glim" / "run2" / "resources.json")
    os.makedirs(bench / "lidarloc" / "run1")  # a method with only an incomplete run
    assert compare_methods.main(["--bench", str(bench), "--gt", str(tmp_path / "gt.txt")]) == 1
    runs = json.load(open(bench / "benchmark.json"))["methods"]
    assert runs["glim"]["runs"]["run2"]["outcome"] == "error" and runs["lidarloc"]["runs"]["run1"]["outcome"] == "error"


def test_host_json_lists_the_expected_runs_and_methods(tmp_path):
    write_gt(tmp_path / "gt.txt", 12)
    bench = tmp_path / "bench"
    make_run(bench / "glim" / "run1")
    argv = ["--bench", str(bench), "--gt", str(tmp_path / "gt.txt")]
    assert compare_methods.main(argv) == 0  # nothing says more was expected
    json.dump({"runs": 2, "methods": ["glim", "lidarloc"]}, open(bench / "host.json", "w"))
    assert compare_methods.main(argv) == 1
    methods = json.load(open(bench / "benchmark.json"))["methods"]
    assert methods["glim"]["summary"]["outcomes"] == {"pass": 1, "error": 1}
    assert methods["lidarloc"]["summary"]["outcomes"] == {"error": 2}


def test_maps_host_json_lists_the_expected_runs_and_variants(tmp_path, capsys):
    args = make_maps(tmp_path, runs=("run1",))
    assert compare_methods.main(args) == 0
    assert "not recorded in host.json" in capsys.readouterr().out
    json.dump({"runs": 3, "methods": ["glim", "lidarloc", "lidarloc_noimu"], "variants": ["same", "walls", "added"]},
              open(tmp_path / "bench" / "host.json", "w"))
    assert compare_methods.main(args) == 1
    cells = report_of(tmp_path)["cells"]
    assert cells["same/glim"]["summary"]["outcomes"] == {"pass": 1, "error": 2}
    assert cells["same/lidarloc_noimu"]["summary"]["outcomes"] == {"error": 3}
    assert cells["added/glim"]["summary"]["outcomes"] == {"error": 3}


def test_maps_empty_method_directory_is_an_error(tmp_path):
    args = make_maps(tmp_path)
    for v in ("same", "walls"):
        os.makedirs(tmp_path / "bench" / "maps" / v / "lidarloc_noimu")
    assert compare_methods.main(args) == 1


def test_a_short_recording_is_an_error(tmp_path):
    write_gt(tmp_path / "gt.txt", 12)
    bench = tmp_path / "bench"
    make_run(bench / "glim" / "run1")
    make_run(bench / "glim" / "run2", n=30)  # the recorder stopped early
    make_run(bench / "lidarloc" / "run1")
    make_run(bench / "lidarloc" / "run2")
    assert compare_methods.main(["--bench", str(bench), "--gt", str(tmp_path / "gt.txt")]) == 1
    runs = json.load(open(bench / "benchmark.json"))["methods"]
    assert runs["glim"]["runs"]["run2"]["outcome"] == "error" and runs["glim"]["runs"]["run1"]["outcome"] == "pass"
    # the longest set is the reference, also when the short run comes first
    make_run(bench / "glim" / "run1", n=30)
    make_run(bench / "glim" / "run2")
    assert compare_methods.main(["--bench", str(bench), "--gt", str(tmp_path / "gt.txt")]) == 1
    runs = json.load(open(bench / "benchmark.json"))["methods"]
    assert runs["glim"]["runs"]["run1"]["outcome"] == "error" and runs["glim"]["runs"]["run2"]["outcome"] == "pass"


def test_maps_a_short_recording_is_an_error(tmp_path):
    args = make_maps(tmp_path, bad={("walls", "lidarloc", "run2"): {"n": 60}})
    assert compare_methods.main(args) == 1
    run = report_of(tmp_path)["cells"]["walls/lidarloc"]["runs"]["run2"]
    assert run["outcome"] == "error" and "cloud stamps differ" in run["error"]


def test_plain_mode_does_not_expect_variants(tmp_path):
    write_gt(tmp_path / "gt.txt", 12)
    bench = tmp_path / "bench"
    make_run(bench / "glim" / "run1")
    argv = ["--bench", str(bench), "--gt", str(tmp_path / "gt.txt")]
    assert compare_methods.main(argv) == 0
    assert "\n\nExpected runs, methods not recorded" in (bench / "benchmark.md").read_text()  # not a table row
    json.dump({"runs": 1, "methods": ["glim"]}, open(bench / "host.json", "w"))
    assert compare_methods.main(argv) == 0
    assert "Expected" not in (bench / "benchmark.md").read_text()


def test_failed_compare_removes_old_results(tmp_path):
    args = make_maps(tmp_path)
    assert compare_methods.main(args) == 0
    shutil_rmtree(tmp_path / "bench" / "maps")
    assert compare_methods.main(args) == 2
    assert not (tmp_path / "bench" / "benchmark_maps.md").exists() and not (tmp_path / "bench" / "benchmark_maps.json").exists()


def shutil_rmtree(path):
    import shutil
    shutil.rmtree(path)


def test_json_that_is_not_an_object_is_an_error_not_a_traceback(tmp_path):
    args = make_maps(tmp_path)
    json.dump([1], open(tmp_path / "bench/maps/walls/glim/run1/map_ref.json", "w"))
    json.dump([1], open(tmp_path / "bench/maps/same/map.json", "w"))
    json.dump([1], open(tmp_path / "bench/maps/walls/lidarloc/run1/resources.json", "w"))
    assert compare_methods.main(args) == 1
    cells = report_of(tmp_path)["cells"]
    assert cells["walls/glim"]["runs"]["run1"]["outcome"] == "error"
    assert cells["same/glim"]["summary"]["outcomes"] == {"error": 2}
    assert cells["walls/lidarloc"]["runs"]["run1"]["outcome"] == "error"


def test_accuracy_failure_on_a_tracked_run_is_an_error(tmp_path, monkeypatch):
    def broken(*args, **kwargs):
        raise ValueError("evo cannot read it")
    monkeypatch.setattr(compare_methods, "accuracy", broken)
    run = outcome_of(tmp_path)
    assert run["outcome"] == "error" and "evo cannot read it" in run["error"]
    # a diverged run keeps its outcome: the failure is the method's
    assert outcome_of(tmp_path, pose=lambda i: (0.1 * i + 5, 0, 1, 0, 0, 0, 1))["outcome"] == "diverged"


# ---- glim_gpu: the opt-in GPU method ----
HEADER = ("| Method | Runs | Outcomes | Tracked share | ATE trans RMSE [mm] | ATE rot RMSE [deg] | RPE trans RMSE [mm/m] | "
          "RPE rot RMSE [deg/m] | Latency median [ms] | Latency p95 [ms] | Latency max [ms] | CPU per scan [ms] | "
          "CPU [% of a core] | Peak RSS [MiB] | Scans with a pose |")
ROW = ("| 1 | 1 pass | 1.000 | 0.0 | 0.000 | 0.0 | 0.000 | 10.0 | 10.0 | 10.0 | 10.0 | 10 | 2 | 1.000 |")


def gpu_bench(tmp_path, record):
    write_gt(tmp_path / "gt.txt", 70)
    bench = tmp_path / "bench"
    for method in ("glim", "lidarloc", "glim_gpu")[:3 if record is not False else 2]:
        make_run(bench / method / "run1")
    if record:
        path = bench / "glim_gpu" / "run1" / "resources.json"
        path.write_text(json.dumps(dict(json.loads(path.read_text()), gpu=record)))
    code = compare_methods.main(["--bench", str(bench), "--gt", str(tmp_path / "gt.txt"), "--svg", str(bench / "b.svg")])
    return code, (bench / "benchmark.md").read_text().splitlines(), json.loads((bench / "benchmark.json").read_text())


def test_without_glim_gpu_the_table_is_the_one_before(tmp_path):
    code, lines, report = gpu_bench(tmp_path, False)
    assert code == 0
    assert lines[:4] == [HEADER, "|" + "---|" * 15, "| glim_localization " + ROW,
                         "| lidar_localization_ros2 NDT (IMU, default) " + ROW]
    assert "gpu" not in json.dumps(report).lower()


def test_glim_gpu_adds_a_row_and_the_memory_column(tmp_path):
    code, lines, report = gpu_bench(tmp_path, {"backend": "gpu", "before_mib": 500, "peak_mib": 900, "peak_delta_mib": 400})
    assert code == 0
    assert lines[:5] == [HEADER + " Peak GPU memory [MiB] |", "|" + "---|" * 16, "| glim_localization " + ROW + " n/a |",
                         "| glim_localization (GPU) " + ROW + " 400 |",
                         "| lidar_localization_ros2 NDT (IMU, default) " + ROW + " n/a |"]
    assert "peak_gpu_mib" not in report["methods"]["glim"]["runs"]["run1"]
    assert "glim_localization (GPU)" in (tmp_path / "bench" / "b.svg").read_text()


@pytest.mark.parametrize("record", [None, {"peak_delta_mib": 400}, {"backend": "cpu", "peak_delta_mib": 400}, "gpu"])
def test_glim_gpu_without_the_gpu_record_is_an_error(tmp_path, record):
    code, _, report = gpu_bench(tmp_path, record)
    assert code == 1 and report["methods"]["glim_gpu"]["runs"]["run1"]["outcome"] == "error"


def test_maps_glim_gpu_without_the_gpu_record_is_an_error(tmp_path, capsys):
    make_maps(tmp_path, methods=("glim", "glim_gpu"))
    args = ["--maps", "--bench", str(tmp_path / "bench"), "--gt", str(tmp_path / "gt.txt")]
    assert compare_methods.main(args) == 1
    assert "walls/glim_gpu/run1: resources.json has no GPU record" in capsys.readouterr().out
