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
    assert "| glim_localization | n = 2 | 2 pass | 1.000 | 3.0 (2.0 to 4.0) |" in table
    assert "lidar_localization_ros2 NDT (IMU, default) | n = 2 |" in table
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


def load_entry(variant, method, run, before="0.10", status=None):
    return dict({"method": method, "run": int(run[3:]), "variant": variant, "before": [before, "0.2", "0.3"], "after": []},
                **({"status": status} if status else {}))


def write_host(tmp_path, loads, **extra):
    host = {"load_limit": 1.0, "expected_containers": [], "loads": loads}
    runs = list((tmp_path / "bench" / "maps").glob("*/*/run*"))
    if runs:  # what the session was started with
        host.update(runs=max(int(r.name[3:]) for r in runs), methods=sorted({r.parent.name for r in runs}),
                    variants=sorted({r.parent.parent.name for r in runs}))
    with open(tmp_path / "bench" / "host.json", "w") as handle:
        json.dump({k: v for k, v in dict(host, **extra).items() if v is not None}, handle)


def all_loads(runs=("run1", "run2", "run3"), methods=("glim", "lidarloc"), variants=("same", "walls")):
    return [load_entry(v, m, r) for r in runs for v in variants for m in methods]


def make_maps(tmp_path, runs=("run1", "run2", "run3"), methods=("glim", "lidarloc"), variants=("same", "walls"), bad=None):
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
    write_host(tmp_path, all_loads(runs, methods, variants))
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
    assert "| walls | glim_localization | 3 | 3 pass | 1.000 |" in out


def test_maps_failure_on_a_changed_map_is_counted(tmp_path, capsys):
    args = make_maps(tmp_path, bad={("walls", "lidarloc", "run2"): {"pose": lambda i: (0.1 * i, 0, 1, 0, 0, 0, 1) if i < 40 else None}})
    assert compare_methods.main(args) == 0  # session is valid: the failure is a result
    out = capsys.readouterr().out
    row = [l for l in out.splitlines() if l.startswith("| walls | lidar")][0]
    assert "2 pass, 1 stopped" in row
    assert "| 0.2" in row or "| 0.1" in row or "| 0.3" in row  # tracked share is the minimum, a low number


def test_maps_invalid_session_when_same_fails(tmp_path, capsys):
    args = make_maps(tmp_path, bad={("same", "lidarloc", "run1"): {"pose": lambda i: (0.1 * i + 0.3, 0, 1, 0, 0, 0, 1)}})
    assert compare_methods.main(args) == 3
    assert "INVALID" in capsys.readouterr().out
    assert report_of(tmp_path)["session_valid"] is False


HALF = {"pose": lambda i: (0.1 * i, 0, 1, 0, 0, 0, 1) if i % 2 == 0 else None}  # 51 of 101 clouds: incomplete


def test_maps_incomplete_on_same_is_not_invalid(tmp_path, capsys):
    args = make_maps(tmp_path, bad={("same", "glim", "run3"): HALF, ("same", "lidarloc", "run1"): HALF})
    assert compare_methods.main(args) == 0  # the answered share is not a rule any more
    assert "Session: valid" in capsys.readouterr().out and report_of(tmp_path)["session_valid"] is True


@pytest.mark.parametrize("kwargs", [{"pose": lambda i: None}, {"pose": lambda i: (0.1 * i, 0, 1, 0, 0, 0, 1) if i < 40 else None},
                                    {"pose": lambda i: (0.1 * i + 0.3, 0, 1, 0, 0, 0, 1)}, {"node_exited": True}])
def test_maps_any_other_outcome_on_same_is_invalid(tmp_path, kwargs):
    assert compare_methods.main(make_maps(tmp_path, bad={("same", "lidarloc", "run2"): kwargs})) == 3
    assert "same/lidarloc/run2" in report_of(tmp_path)["session_invalid_reasons"][0]


def skip_run(tmp_path, variant, method, run, attempts=2):
    """The run was not started for load at `attempts` attempts: no files, and that many records."""
    shutil_rmtree(tmp_path / "bench" / "maps" / variant / method / run)
    host = json.load(open(tmp_path / "bench" / "host.json"))
    loads = [e for e in host["loads"] if (e["variant"], e["method"], e["run"]) != (variant, method, int(run[3:]))]
    write_host(tmp_path, loads + [load_entry(variant, method, run, "3.5", "not run: load")] * attempts)


def test_maps_a_run_never_started_is_missing_and_its_cell_shows_n(tmp_path, capsys):
    args = make_maps(tmp_path)
    skip_run(tmp_path, "walls", "lidarloc", "run2")
    assert compare_methods.main(args) == 0
    out = capsys.readouterr().out
    assert "| walls | lidar_localization_ros2 NDT (IMU, default) | n = 2 | 2 pass |" in out
    assert "Not started (load), missing: walls/lidarloc/run2" in out and "| same | glim_localization | 3 |" in out
    skip_run(tmp_path, "same", "lidarloc", "run2")  # a "same" cell with 2 runs
    assert compare_methods.main(args) == 3
    assert report_of(tmp_path)["session_invalid_reasons"] == ["same/lidarloc: 2 runs, fewer than 3"]


def test_maps_one_record_is_not_enough_for_a_missing_run(tmp_path):
    args = make_maps(tmp_path)
    skip_run(tmp_path, "walls", "lidarloc", "run2", attempts=1)  # the second attempt left nothing: it failed
    assert compare_methods.main(args) == 1


def test_maps_more_than_6_runs_not_started_at_the_first_attempt_is_invalid(tmp_path):
    args = make_maps(tmp_path)
    first = [(m, r) for m in ("glim", "lidarloc") for r in ("run1", "run2", "run3")]
    late = [load_entry("walls", m, r, "3.5", "not run: load") for m, r in first]  # all started at the second attempt
    write_host(tmp_path, late + all_loads())
    assert compare_methods.main(args) == 0
    write_host(tmp_path, late + [load_entry("same", "glim", "run1", "3.5", "not run: load")] + all_loads())
    assert compare_methods.main(args) == 3
    assert "7 runs not started" in report_of(tmp_path)["session_invalid_reasons"][0]
    write_host(tmp_path, late[:3] * 3 + all_loads())  # 3 runs, however many records
    assert compare_methods.main(args) == 0


def test_maps_foreign_containers_and_a_high_load_are_invalid(tmp_path):
    args = make_maps(tmp_path)
    write_host(tmp_path, all_loads(), foreign_containers=["job"])
    assert compare_methods.main(args) == 3
    assert "foreign containers" in report_of(tmp_path)["session_invalid_reasons"][0]
    for before, code in (("0.99", 0), ("1.00", 3)):
        write_host(tmp_path, all_loads()[:-1] + [load_entry("walls", "lidarloc", "run3", before)])
        assert compare_methods.main(args) == code


@pytest.mark.parametrize("change", [{"loads": None}, {"loads": "x"}, {"loads": [{"method": "glim"}]}, {"loads": all_loads()[1:]},
                                    {"loads": [dict(all_loads()[0], status="odd")] + all_loads()},
                                    {"loads": [dict(all_loads()[0], variant=[])] + all_loads()},
                                    {"load_limit": None}, {"load_limit": "1"}, {"expected_containers": None}])
def test_maps_without_the_records_the_session_is_not_judged(tmp_path, capsys, change):
    args = make_maps(tmp_path)
    write_host(tmp_path, **dict({"loads": all_loads()}, **change))
    assert compare_methods.main(args) == 3
    assert "CANNOT BE JUDGED" in capsys.readouterr().out and report_of(tmp_path)["session_valid"] is None


def test_maps_without_host_json_is_not_judged_and_not_a_crash(tmp_path, capsys):
    args = make_maps(tmp_path)
    os.remove(tmp_path / "bench" / "host.json")
    assert compare_methods.main(args) == 3
    out = capsys.readouterr().out
    assert "cannot be judged: load" in out and "cannot be judged: containers" in out and "Session: valid" not in out


def test_plain_mode_leaves_out_a_run_that_was_never_started(tmp_path):
    write_gt(tmp_path / "gt.txt", 12)
    make_run(tmp_path / "bench" / "glim" / "run1")
    write_host(tmp_path, [load_entry(None, "glim", "run2", "3", "not run: load")] * 2, runs=2, methods=["glim"])
    assert compare_methods.main(["--bench", str(tmp_path / "bench"), "--gt", str(tmp_path / "gt.txt")]) == 0
    assert "| glim_localization | n = 1 | 1 pass |" in (tmp_path / "bench" / "benchmark.md").read_text()


CLOUDS = [(i, 100 + i) for i in range(10)]  # the last is received at 109


@pytest.mark.parametrize("record, poses, unmatched, expected", [
    ({"received": 8, "recv_ns": 110}, 7, 0, (2, 1)),
    ({"received": 10, "recv_ns": 110}, 10, 0, (0, 0)),  # a known 0
    ({"received": 8, "recv_ns": 109}, 7, 0, (None, None)),  # not after the last cloud
    ({"received": 8, "recv_ns": 110}, 9, 0, (2, None)),  # more poses than received: not clipped
    ({"received": 11, "recv_ns": 110}, 10, 0, (None, None)),
    ({"received": 8, "recv_ns": 110}, 7, 1, (2, None)),  # a pose that answers no cloud hides one without a pose
    (None, 7, 0, (None, None)), ({}, 7, 0, (None, None)), ("8", 7, 0, (None, None)),
    ({"received": 8}, 7, 0, (None, None)), ({"received": "8", "recv_ns": 110}, 7, 0, (None, None)),
])
def test_input_counts(record, poses, unmatched, expected):
    assert compare_methods.input_counts(record, CLOUDS, poses, unmatched) == expected


def set_input(tmp_path, variant, method, run, received, recv_ns=10 ** 12):
    path = tmp_path / "bench" / "maps" / variant / method / run / "resources.json"
    path.write_text(json.dumps(dict(json.loads(path.read_text()), input={"received": received, "recv_ns": recv_ns})))


def test_maps_received_columns_and_the_transport_loss_label(tmp_path, capsys):
    args = make_maps(tmp_path, bad={("walls", m, f"run{k}"): HALF for m in ("glim", "lidarloc") for k in (1, 2, 3)})
    for k, received in ((1, 52), (2, 53), (3, 51)):  # 51 poses: 1, 2 and 0 received without a pose
        set_input(tmp_path, "walls", "glim", f"run{k}", received)
    set_input(tmp_path, "same", "glim", "run1", 101)
    assert compare_methods.main(args) == 0
    out = capsys.readouterr().out
    rows = {tuple(x.strip() for x in l.split("|")[1:3]): [x.strip() for x in l.split("|")] for l in out.splitlines() if l.startswith("| ")}
    walls, same, ndt = rows["walls", "glim_localization"], rows["same", "glim_localization"], rows["walls", compare_methods.LABELS["lidarloc"]]
    assert rows["Map", "Method"][-3:-1] == ["Not received", "Received, no pose"]
    assert walls[4] == "1 incomplete, 2 incomplete: transport loss" and walls[-3:-1] == ["49 (48 to 50)", "1 (0 to 2)"]
    assert same[-3:-1] == ["0 [1 of 3 runs]", "0 [1 of 3 runs]"]  # runs 2 and 3 have no count
    assert ndt[4] == "3 incomplete" and ndt[-3:-1] == ["n/a", "n/a"]
    assert report_of(tmp_path)["cells"]["walls/glim"]["summary"]["outcomes"] == {"incomplete": 3}
    for k in (1, 2, 3):  # the count is too early: unknown, so no label
        set_input(tmp_path, "walls", "glim", f"run{k}", 52, 5000 * MS)
    compare_methods.main(args)
    out = capsys.readouterr().out
    assert "| 3 incomplete |" in out and "unknown [0 of 3 runs]" in out and "transport loss" not in out


def test_maps_only_an_incomplete_run_gets_the_label(tmp_path, capsys):
    off, gone = (lambda i: (0.1 * i + 0.3, 0, 1, 0, 0, 0, 1)), (lambda i: (0.1 * i + 2, 0, 1, 0, 0, 0, 1))
    args = make_maps(tmp_path, bad={("walls", "glim", "run1"): {"pose": off}, ("walls", "glim", "run2"): {"pose": gone}})
    for k in (1, 2, 3):
        set_input(tmp_path, "walls", "glim", f"run{k}", 101)  # a known count of 0 received without a pose
    assert compare_methods.main(args) == 0
    assert "transport loss" not in capsys.readouterr().out
    cell = report_of(tmp_path)["cells"]["walls/glim"]
    assert cell["summary"]["outcomes"] == {"inaccurate": 1, "diverged": 1, "pass": 1}
    assert not any("label" in r for r in cell["runs"].values())


def test_maps_with_an_error_the_session_is_not_complete(tmp_path, capsys):
    args = make_maps(tmp_path)
    os.remove(tmp_path / "bench" / "maps" / "walls" / "glim" / "run2" / "resources.json")
    assert compare_methods.main(args) == 1
    out = capsys.readouterr().out
    assert "Session: NOT COMPLETE" in out and "not complete: error runs: 1 (below)" in out and "Session: valid" not in out
    assert report_of(tmp_path)["session_valid"] is None


def test_maps_an_error_does_not_hide_an_invalid_session(tmp_path, capsys):
    args = make_maps(tmp_path)
    os.remove(tmp_path / "bench" / "maps" / "walls" / "glim" / "run2" / "resources.json")
    write_host(tmp_path, all_loads(), foreign_containers=["job"])
    assert compare_methods.main(args) == 1
    out = capsys.readouterr().out
    assert "Session: INVALID" in out and "NOT COMPLETE" not in out and "not complete: error runs: 1" in out
    assert report_of(tmp_path)["session_valid"] is False


def test_maps_missing_run_or_method_is_an_error(tmp_path, capsys):
    args = make_maps(tmp_path)
    import shutil
    shutil.rmtree(tmp_path / "bench" / "maps" / "walls" / "glim" / "run2")
    assert compare_methods.main(args) == 1
    assert report_of(tmp_path)["cells"]["walls/glim"]["summary"]["outcomes"] == {"pass": 2, "error": 1}
    shutil.rmtree(tmp_path / "bench" / "maps" / "walls" / "lidarloc")
    assert compare_methods.main(args) == 1
    assert report_of(tmp_path)["cells"]["walls/lidarloc"]["summary"]["outcomes"] == {"error": 3}


def test_maps_variant_without_any_run_is_an_error(tmp_path):
    args = make_maps(tmp_path)
    os.makedirs(tmp_path / "bench" / "maps" / "added")
    json.dump(dict(MAP_JSON, variant="added"), open(tmp_path / "bench" / "maps" / "added" / "map.json", "w"))
    assert compare_methods.main(args) == 1
    assert report_of(tmp_path)["cells"]["added/glim"]["summary"]["outcomes"] == {"error": 3}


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
    args = make_maps(tmp_path, bad={("same", "glim", f"run{k}"): off for k in (1, 2, 3)})
    assert compare_methods.main(args) == 3
    assert "not evaluated" in capsys.readouterr().out
    assert report_of(tmp_path)["shifted_control"]["ok"] is None


def test_maps_the_control_uses_the_first_passing_run(tmp_path, monkeypatch):
    seen = []
    monkeypatch.setattr(compare_methods, "shifted_control", lambda run_dir, *a: seen.append(run_dir) or {"ok": True})
    assert compare_methods.main(make_maps(tmp_path, bad={("same", "glim", "run1"): HALF})) == 0
    assert seen[0].endswith("same/glim/run2")
    args = make_maps(tmp_path, bad={("same", "glim", f"run{k}"): HALF for k in (1, 2, 3)})
    assert compare_methods.main(args) == 3  # no run passed: the control says nothing, so the session is not judged
    assert report_of(tmp_path)["session_valid"] is None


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
    args = make_maps(tmp_path)
    for key in ("runs", "methods", "variants"):
        write_host(tmp_path, all_loads(), **{key: None})
        assert compare_methods.main(args) == 3 and report_of(tmp_path)["session_valid"] is None
        out = capsys.readouterr().out
        assert "CANNOT BE JUDGED" in out and f"cannot be judged: {key}: not recorded in host.json" in out
    json.dump({"runs": 4, "methods": ["glim", "lidarloc", "lidarloc_noimu"], "variants": ["same", "walls", "added"]},
              open(tmp_path / "bench" / "host.json", "w"))
    assert compare_methods.main(args) == 1
    cells = report_of(tmp_path)["cells"]
    assert cells["same/glim"]["summary"]["outcomes"] == {"pass": 3, "error": 1}
    assert cells["same/lidarloc_noimu"]["summary"]["outcomes"] == {"error": 4}
    assert cells["added/glim"]["summary"]["outcomes"] == {"error": 4}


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
    assert cells["same/glim"]["summary"]["outcomes"] == {"error": 3}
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
          "CPU [% of a core] | Peak RSS [MiB] | Scans with a pose | Not received | Received, no pose |")
ROW = ("| n = 1 | 1 pass | 1.000 | 0.0 | 0.000 | 0.0 | 0.000 | 10.0 | 10.0 | 10.0 | 10.0 | 10 | 2 | 1.000 |")
UNKNOWN = " unknown [0 of 1 runs] | unknown [0 of 1 runs] |"  # old files: no "input"
NONE = " n/a | n/a |"  # the baseline publishes no count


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
    assert lines[:4] == [HEADER, "|" + "---|" * 17, "| glim_localization " + ROW + UNKNOWN,
                         "| lidar_localization_ros2 NDT (IMU, default) " + ROW + NONE]
    assert "gpu" not in json.dumps(report).lower()


def test_glim_gpu_adds_a_row_and_the_memory_column(tmp_path):
    code, lines, report = gpu_bench(tmp_path, {"backend": "gpu", "before_mib": 500, "peak_mib": 900, "peak_delta_mib": 400})
    assert code == 0
    assert lines[:5] == [HEADER + " Peak GPU memory [MiB] |", "|" + "---|" * 18, "| glim_localization " + ROW + UNKNOWN + " n/a |",
                         "| glim_localization (GPU) " + ROW + UNKNOWN + " 400 |",
                         "| lidar_localization_ros2 NDT (IMU, default) " + ROW + NONE + " n/a |"]
    assert "peak_gpu_mib" not in report["methods"]["glim"]["runs"]["run1"]
    assert "glim_localization (GPU)" in (tmp_path / "bench" / "b.svg").read_text()


def test_a_jetson_record_is_a_gpu_run_without_gpu_memory(tmp_path):
    code, lines, report = gpu_bench(tmp_path, {"backend": "gpu", "source": "tegra", "system_memory_peak_delta_mib": 900})
    assert code == 0 and report["methods"]["glim_gpu"]["runs"]["run1"]["outcome"] != "error"
    assert "peak_gpu_mib" not in report["methods"]["glim_gpu"]["runs"]["run1"]
    assert "Peak GPU memory" not in lines[0]


@pytest.mark.parametrize("record", [None, {"peak_delta_mib": 400}, {"backend": "cpu", "peak_delta_mib": 400}, "gpu"])
def test_glim_gpu_without_the_gpu_record_is_an_error(tmp_path, record):
    code, _, report = gpu_bench(tmp_path, record)
    assert code == 1 and report["methods"]["glim_gpu"]["runs"]["run1"]["outcome"] == "error"


def test_maps_glim_gpu_without_the_gpu_record_is_an_error(tmp_path, capsys):
    make_maps(tmp_path, methods=("glim", "glim_gpu"))
    args = ["--maps", "--bench", str(tmp_path / "bench"), "--gt", str(tmp_path / "gt.txt")]
    assert compare_methods.main(args) == 1
    assert "walls/glim_gpu/run1: resources.json has no GPU record" in capsys.readouterr().out


# ---- per-variant references (prepared maps, sim/scripts/bench_maps.py) ----
def moved_pose(i, dz=0.0):
    """Pose i of make_run in the map frame: 90 deg about z, then 30 -20 1."""
    return (30.0, -20.0 + 0.1 * i, 2.0 + dz, 0, 0, 0.5 ** 0.5, 0.5 ** 0.5)


def make_prepared(tmp_path, runs=("run1", "run2", "run3")):
    """A session on sdf, dump and dump_pcd; every method is 3 mm off its reference, in the z that the turn keeps."""
    write_gt(tmp_path / "gt.txt", 12)
    loads = []
    for v in ("sdf", "dump", "dump_pcd"):
        base = tmp_path / "bench" / "maps" / v
        os.makedirs(base)
        gt = "".join(f"{i * 0.01:.9f} " + " ".join(f"{x:.9f}" for x in moved_pose(0.1 * i)) + "\n" for i in range(1201))
        (base / "traj_gt.txt").write_text((tmp_path / "gt.txt").read_text() if v == "sdf" else gt)
        sha = compare_methods.hashlib.sha256((base / "traj_gt.txt").read_bytes()).hexdigest()
        ref = dict(MAP_JSON, variant=v, gt_sha256=sha)
        info = dict(ref, frame="world" if v == "sdf" else "map", submaps=4, points=1000, **({"ndt_as": "dump_pcd"} if v == "dump" else {}))
        (base / "map.json").write_text(json.dumps(info))
        for m in ("glim",) if v == "dump" else ("glim", "lidarloc"):
            for r in runs:
                make_run(base / m / r, map_ref=ref, pose=lambda i: (
                    (0.1 * i, 0, 1.003, 0, 0, 0, 1) if v == "sdf" else moved_pose(i, 0.003)))
                loads.append(load_entry(v, m, r))
                if m == "glim":
                    path = base / m / r / "resources.json"
                    path.write_text(json.dumps(dict(json.loads(path.read_text()), tile_warning=v == "dump" and r == "run1",
                                                    tiles={"samples": 60, "min": 2, "median": 5, "max": 9})))
    write_host(tmp_path, loads)
    return ["--maps", "--bench", str(tmp_path / "bench"), "--gt", str(tmp_path / "gt.txt")]


def test_prepared_each_variant_is_judged_in_its_own_frame(tmp_path, capsys):
    assert compare_methods.main(make_prepared(tmp_path)) == 0
    out, report = capsys.readouterr().out, report_of(tmp_path)
    assert "Session: valid" in out and "Shifted control (glim, sdf): ok" in out
    assert report["variants"][0] == report["control"] == "sdf" and len(report["cells"]) == 5
    ate = {c: x["summary"]["ate_trans_rmse_mm"]["median"] for c, x in report["cells"].items()}
    for cell in ate:
        assert ate[cell] == pytest.approx(ate["sdf/glim"], abs=1e-6) and ate[cell] == pytest.approx(3.0, abs=1e-6)
    row = next(x for x in out.splitlines() if x.startswith("| dump | lidar"))
    assert "| 0 | not run: as dump_pcd | -" in row and row.count("|") == out.splitlines()[0].count("|")
    assert report["maps"]["dump"]["frame"] == "map" and report["maps"]["dump"]["submaps"] == 4
    assert report["maps"]["dump"]["tiles"]["glim"] == {"runs": 3, "runs_with_tiles": 3, "runs_with_warning": 1, "warning_known": 3,
                                                       "samples": 180, "min": 2, "median": 5.0, "max": 9}
    assert "Map dump: reference in the map frame, 4 submaps, 1000 points" in out
    assert "Map dump, glim: tiles used per frame 2 to 9, median 5 (180 samples), 3 of 3 runs; tile count warning in 1 of 3 runs" in out
    assert "frame" not in out.splitlines()[0]  # no new column


def test_prepared_the_wrong_reference_diverges(tmp_path):
    """Why a fallback to --gt must not happen: the runs on the dump against the world reference."""
    args = make_prepared(tmp_path)
    gt = compare_methods.evaluate.read_tum(args[-1], "gt")
    assert compare_methods.run_metrics(str(tmp_path / "bench/maps/dump/glim/run1"), gt, 2.0, MS)["outcome"] == "diverged"


@pytest.mark.parametrize("what,text", [("edited", "traj_gt.txt disagrees with gt_sha256"), ("gone", "traj_gt.txt is missing"),
                                       ("no_sha", "traj_gt.txt disagrees with gt_sha256")])
def test_prepared_a_reference_that_is_not_that_of_the_map_is_an_error(tmp_path, what, text):
    args = make_prepared(tmp_path)
    base = tmp_path / "bench" / "maps" / "dump_pcd"
    if what == "edited":
        (base / "traj_gt.txt").write_text((tmp_path / "gt.txt").read_text())
    elif what == "gone":
        os.remove(base / "traj_gt.txt")
    else:
        record = json.loads((base / "map.json").read_text())
        del record["gt_sha256"]
        (base / "map.json").write_text(json.dumps(record))
    assert compare_methods.main(args) == 1
    errors = report_of(tmp_path)["errors"]
    assert len(errors) == 6 and all(e.startswith("dump_pcd/") and text in e for e in errors)


@pytest.mark.parametrize("change", ["x" * 64, None])
def test_prepared_a_run_from_another_reference_is_an_error(tmp_path, change):
    args = make_prepared(tmp_path)
    path = tmp_path / "bench/maps/dump/glim/run2/map_ref.json"
    ref = dict(json.loads(path.read_text()), gt_sha256=change)
    path.write_text(json.dumps({k: v for k, v in ref.items() if v}))
    assert compare_methods.main(args) == 1
    assert report_of(tmp_path)["errors"] == ["dump/glim/run2: map_ref.json disagrees with map.json: gt_sha256"]


def test_a_run_with_a_reference_on_a_map_without_one_is_an_error(tmp_path):
    args = make_maps(tmp_path, bad={})
    make_run(tmp_path / "bench/maps/walls/glim/run1", map_ref=dict(MAP_JSON, variant="walls", gt_sha256="a" * 64))
    assert compare_methods.main(args) == 1
    assert "gt_sha256" in report_of(tmp_path)["errors"][0]


def test_prepared_an_ndt_run_on_the_dump_is_an_error(tmp_path):
    args = make_prepared(tmp_path)
    make_run(tmp_path / "bench/maps/dump/lidarloc/run1")
    assert compare_methods.main(args) == 1
    assert report_of(tmp_path)["errors"] == ["dump/lidarloc/run1: a run that must not be there (as dump_pcd)"]


def test_prepared_an_ndt_cell_is_only_dropped_for_a_map_of_the_session(tmp_path):
    args = make_prepared(tmp_path)
    path = tmp_path / "bench/maps/dump/map.json"
    path.write_text(json.dumps(dict(json.loads(path.read_text()), ndt_as="other")))
    assert compare_methods.main(args) == 1
    assert "ndt_as other is not a map of the session" in report_of(tmp_path)["errors"][0]


def test_prepared_the_control_is_sdf_and_5_not_started_runs_void_the_session(tmp_path):
    args = make_prepared(tmp_path)
    host = json.loads((tmp_path / "bench/host.json").read_text())
    late = [load_entry(v, "glim", r, "3.5", "not run: load") for v in ("dump", "dump_pcd") for r in ("run1", "run2", "run3")]
    for n, code in ((4, 0), (5, 3)):
        write_host(tmp_path, late[:n] + host["loads"])
        assert compare_methods.main(args) == code
    assert "5 runs not started for load at the first attempt, more than 4" in report_of(tmp_path)["session_invalid_reasons"]
    write_host(tmp_path, host["loads"])
    make_run(tmp_path / "bench/maps/sdf/lidarloc/run1", pose=lambda i: (0.1 * i + 0.3, 0, 1, 0, 0, 0, 1),
             map_ref=json.loads((tmp_path / "bench/maps/sdf/lidarloc/run1/map_ref.json").read_text()))
    assert compare_methods.main(args) == 3
    assert report_of(tmp_path)["session_invalid_reasons"] == ["sdf/lidarloc/run1: inaccurate"]


def test_without_references_the_report_has_no_new_key(tmp_path, capsys):
    assert compare_methods.main(make_maps(tmp_path)) == 0
    assert list(report_of(tmp_path)) == ["settle_s", "variants", "methods", "runs", "expected_recorded", "session_valid",
                                         "session_invalid_reasons", "session_not_judged", "not_started", "shifted_control",
                                         "errors", "cells"]
    assert "Map " not in capsys.readouterr().out.replace("| Map |", "")
