import json
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "sim", "scripts"))
import calibrate_degraded as cd  # noqa: E402

N = 3000  # ground-truth stamps, 0.1 s apart


def gt_pose(i):
    return (i * 0.5, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)


def write_gt(path):
    with open(path, "w") as f:
        f.write("# timestamp tx ty tz qx qy qz qw\n")
        for i in range(N):
            p = gt_pose(i)
            f.write(f"{i * 0.1:.9f} " + " ".join(f"{v:.9f}" for v in p) + "\n")


def frame(i, ratio, err=0.0, yaw=0.0, state="TRACKING", result="estimated", pose=True, stamp=None):
    return dict(i=i, ratio=ratio, err=err, yaw=yaw, state=state, result=result, pose=pose, stamp=stamp)


def good(i, ratio=0.95):
    return frame(i, ratio, 0.01)


def bad(i, ratio=0.2):
    return frame(i, ratio, 1.0)


def write_run(root, name, frames):
    d = os.path.join(root, "runs", name)
    os.makedirs(d)
    with open(os.path.join(d, "frames.csv"), "w") as f:
        f.write("stamp_ns,result,frame_id,state,reset_count,inlier_ratio\n")
        for fr in frames:
            ns = fr["stamp"] if fr["stamp"] is not None else fr["i"] * 100000000
            f.write(f"{ns},{fr['result']},0,{fr['state']},0,{fr['ratio']}\n")
    with open(os.path.join(d, "traj_localization.txt"), "w") as f:
        for fr in frames:
            if fr["result"] == "estimated" and fr["pose"]:
                x, *rest = gt_pose(fr["i"])
                a = math.radians(fr["yaw"]) / 2
                f.write(f"{fr['i'] * 0.1:.9f} {x + fr['err']:.9f} 0 0 0 0 {math.sin(a):.9f} {math.cos(a):.9f}\n")


def make_suite(tmp, name, runs, sha=None, tag="", extra_runs=None, entries=None, suite=None, **meta):
    """A suite dir like the stored ones: results[] lists `runs`; `extra_runs` have a run dir only (base_a, base_b)."""
    root = os.path.join(str(tmp), name + tag)
    os.makedirs(root)
    for rname, frames in {**runs, **(extra_runs or {})}.items():
        write_run(root, rname, frames)
    data = {"suite": suite or name, "dataset_sha256": sha or cd.tree_sha256(os.path.join(str(tmp), "ds")),
            "results": [{"name": r, **(entries or {}).get(r, {})} for r in runs]}
    data.update(meta)
    with open(os.path.join(root, "results.json"), "w") as f:
        json.dump(data, f)
    return root


@pytest.fixture
def gt(tmp_path):
    os.makedirs(tmp_path / "ds")
    (tmp_path / "ds" / "imu.csv").write_text("0,1,2\n")
    write_gt(str(tmp_path / "ds" / "traj_gt.txt"))
    return str(tmp_path / "ds" / "traj_gt.txt")


def run_main(tmp_path, gt, sources, *extra):
    out = str(tmp_path / "out")
    argv = ["--gt", gt, "--out", out, *extra]
    for n, p in sources.items():
        argv += ["--source", f"{n}={p}"]
    code = cd.main(argv)
    with open(os.path.join(out, "calibration.json")) as f:
        return code, json.load(f)


def md(tmp_path):
    return open(str(tmp_path / "out" / "calibration.md")).read()


def block(start, n, make):
    return [make(start + k) for k in range(n)]


def step_run(n_good=150, n_bad=120):
    # ratio steps down at the frame where the error steps up
    return block(0, n_good, good) + block(n_good, n_bad, bad)


def two(tmp_path, off_runs, mc_runs, off=None, mc=None, tag="", **kw):
    return {"offsets": make_suite(tmp_path, "offsets", off_runs, tag=tag, **(off or {})),
            "mapchange": make_suite(tmp_path, "mapchange", mc_runs, tag=tag, **(mc or {}), **kw)}


def enough(tmp_path, **kw):
    """offsets and mapchange both with 150 good and 120 bad frames."""
    return two(tmp_path, {"o1": step_run()}, {"m1": step_run()}, **kw)


# --- pose error and classes

def test_pose_error_translation_and_rotation():
    a = math.radians(10) / 2
    t, r = cd.pose_error((1.0, 0, 0, 0, 0, math.sin(a), math.cos(a)), (0, 0, 0, 0, 0, 0, 1))
    assert t == pytest.approx(1.0) and r == pytest.approx(10.0)
    assert cd.pose_error((0, 0, 0, 0, 0, 0, -1), (0, 0, 0, 0, 0, 0, 1))[1] == pytest.approx(0.0, abs=1e-6)  # q = -q


@pytest.mark.parametrize("t,r,cls", [(0.05, 0.5, "good"), (0.1, 0.5, None), (0.05, 1.0, None), (0.5, 1.0, None),
                                     (0.51, 0.0, "bad"), (0.0, 5.1, "bad"), (0.2, 3.0, None)])
def test_classes(t, r, cls):
    assert cd.classify(t, r) == cls


# --- the join

def test_frame_without_ground_truth_stamp_is_an_error(tmp_path, gt):
    runs = {"r": block(0, 5, good) + [frame(5, 0.9, stamp=5 * 100000000 + 1)]}
    code, res = run_main(tmp_path, gt, {"offsets": make_suite(tmp_path, "offsets", runs)})
    assert code == 1 and res["status"] == "error" and "no ground-truth stamp" in res["error"]


def test_join_is_by_stamp_not_by_row_index(tmp_path, gt):
    # 40 frames are missing in the middle of the run (like a frame drop); the error steps up at stamp index 300
    frames = block(0, 100, good) + block(140, 160, good) + block(300, 120, bad)
    low = [frame(f["i"], 0.2, 1.0) if f["i"] >= 300 else f for f in frames]
    _, res = run_main(tmp_path, gt, {"offsets": make_suite(tmp_path, "offsets", {"r": low})})
    assert res["per_source"]["offsets"]["good"] == 260 and res["per_source"]["offsets"]["bad"] == 120
    assert res["per_source"]["offsets"]["left_out"] == 0


def test_perfectly_separated_data_separates_both_rules(tmp_path, gt):
    code, res = run_main(tmp_path, gt, enough(tmp_path))
    assert code == 0
    rows = {r["threshold"]: r for r in res["table"]}
    # a join shifted by one frame puts one bad frame (ratio 0.2) on a good error or the reverse
    assert rows[0.5]["false_degraded"] == 0.0 and rows[0.5]["missed"] == 0.0
    assert rows[0.5]["false_degraded_5"] == 0.0 and rows[0.5]["episodes_missed"] == 0 and rows[0.5]["episodes"] == 2
    # good frames have the high ratio 0.95, bad ones 0.2; "at or above" is missed
    assert rows[0.2]["false_degraded"] == 0.0 and rows[0.2]["missed"] == 1.0 and rows[0.2]["episodes_missed"] == 2
    assert res["separating_single"]["interval"] == [0.25, 0.9] and res["separating_5"]["interval"] == [0.25, 0.9]


def test_no_threshold_separates_is_a_valid_result(tmp_path, gt):
    run = block(0, 150, good) + block(150, 120, lambda i: bad(i, 0.96))  # wrong convergence with a high ratio
    code, res = run_main(tmp_path, gt, two(tmp_path, {"r": run}, {"m": run}))
    assert code == 0 and res["status"] == "ok"
    assert res["separating_single"]["interval"] is None and res["separating_5"]["interval"] is None
    assert "no threshold separates the classes" in md(tmp_path)


# --- the 5-in-a-row rule

def test_five_in_a_row_flags_at_the_fifth_low_frame_and_gives_the_delay(tmp_path, gt):
    # bad frames have the ratio 0.9 for 3 frames, then 0.2: flagged at the 5th low frame, 7 frames after the start
    run = block(0, 150, good) + [bad(150 + k, 0.9 if k < 3 else 0.2) for k in range(120)]
    _, res = run_main(tmp_path, gt, two(tmp_path, {"r": run}, {"m": run}))
    row = {r["threshold"]: r for r in res["table"]}[0.5]
    assert row["delay_median_s"] == pytest.approx(0.7) and row["delay_max_s"] == pytest.approx(0.7)
    assert row["missed"] == pytest.approx(3 / 120) and row["episodes_missed"] == 0 and row["episodes"] == 2


def test_ratio_equal_to_the_threshold_is_not_below_it(tmp_path, gt):
    run = block(0, 150, good) + block(150, 120, lambda i: bad(i, 0.5))
    _, res = run_main(tmp_path, gt, two(tmp_path, {"r": run}, {"m": run}))
    rows = {r["threshold"]: r for r in res["table"]}
    assert rows[0.5]["episodes_missed"] == 2 and rows[0.5]["missed"] == 1.0 and rows[0.55]["episodes_missed"] == 0


def test_short_episodes_are_counted_apart_and_a_skipped_row_ends_the_streak(tmp_path, gt):
    # 3 low bad frames, a skipped row, 3 low bad frames: two short episodes, not one of 6; the same for good frames
    low = lambda f: dict(f, ratio=0.2)  # noqa: E731
    gaps = [low(bad(k)) for k in range(3)] + [frame(3, 0.0, result="skipped_no_imu")] + [low(bad(k)) for k in range(4, 7)]
    glow = [low(good(k)) for k in range(3)] + [frame(3, 0.0, result="skipped_no_imu")] + [low(good(k)) for k in range(4, 7)]
    _, res = run_main(tmp_path, gt, two(tmp_path, {"r": step_run(), "g": glow}, {"m": step_run(), "b": gaps}))
    row = {r["threshold"]: r for r in res["table"]}[0.5]
    assert row["episodes_short"] == 2 and row["episodes"] == 2 and row["episodes_missed"] == 0
    assert row["false_degraded_n"] == 6 and row["false_degraded_5_n"] == 0


# --- counts, sources, baseline

def test_counts_per_source_and_initializing_apart(tmp_path, gt):
    init = [frame(k, 0.5, 0.0, state="INITIALIZING") for k in range(3)]
    skipped = [frame(3, 0.0, result="skipped_no_imu")]
    off = block(4, 150, good) + block(154, 120, bad) + [frame(300, 0.5, 0.3)]
    _, res = run_main(tmp_path, gt, two(tmp_path, {"r": init + skipped + off}, {"m": step_run()}))
    c = res["per_source"]["offsets"]
    assert (c["initializing"], c["usable"], c["good"], c["bad"], c["left_out"]) == (3, 271, 150, 120, 1)
    assert res["per_source"]["mapchange"]["good"] == 150 and res["totals"]["good"] == 300


def test_drops_do_not_count_as_a_second_source(tmp_path, gt):
    src = {"offsets": make_suite(tmp_path, "offsets", {"r": step_run()}),
           "drops": make_suite(tmp_path, "drops", {"d": step_run()})}
    code, res = run_main(tmp_path, gt, src)
    assert code == 1 and res["status"] == "insufficient"
    assert len(res["reasons"]) == 1 and res["reasons"][0].startswith("bad frames from 1 source(s)")
    src["mapchange"] = make_suite(tmp_path, "mapchange", {"m": step_run()})  # with a real second source it is ok
    code, res = run_main(tmp_path, gt, src)
    assert code == 0 and res["per_source"]["drops"]["bad"] == 120


def test_bad_frames_of_the_baseline_are_not_a_second_source(tmp_path, gt):
    mc = make_suite(tmp_path, "mapchange", {"m": block(0, 300, good)}, extra_runs={"base_a": step_run()})
    code, res = run_main(tmp_path, gt, {"offsets": make_suite(tmp_path, "offsets", {"r": step_run()}), "mapchange": mc})
    assert res["per_source"]["baseline"]["bad"] == 120 and code == 1 and res["status"] == "insufficient"


def test_baseline_is_read_from_the_runs_dir_and_counted_once(tmp_path, gt):
    # the layout of the stored suites: base_a and base_b have run dirs but are not in results[]
    base = {"base_a": block(0, 10, good), "base_b": block(0, 10, good)}
    mc = make_suite(tmp_path, "mapchange", {"v": step_run()}, extra_runs=base, baselines=[{"name": "base_a"}])
    dr = make_suite(tmp_path, "drops", {"control_nothing": block(0, 10, good), "d": step_run()},
                    extra_runs={"base_a": block(0, 7, good), "base_b": block(0, 7, good)}, baseline={"frames": 7})
    off = make_suite(tmp_path, "offsets", {"exact": block(0, 5, good), "x": step_run(), "negative_control": block(0, 5, good)})
    code, res = run_main(tmp_path, gt, {"offsets": off, "drops": dr, "mapchange": mc})
    assert res["baseline"]["counted_from"] == "mapchange"
    assert [(c["source"], c["run"]) for c in res["baseline"]["candidates"]] == [
        ("offsets", "exact"), ("drops", "base_a"), ("mapchange", "base_a")]
    assert all("core_tree" in c["provenance"] for c in res["baseline"]["candidates"])
    assert res["per_source"]["baseline"]["good"] == 10 and res["per_source"]["baseline"]["runs"] == 1
    assert res["per_source"]["offsets"]["runs"] == 1 and res["per_source"]["drops"]["runs"] == 1
    listed = {(i["source"], i["run"]): i["why"] for i in res["listed"]}
    assert listed[("mapchange", "base_b")] == listed[("drops", "base_b")] == "skipped by name"
    assert "not counted" in listed[("drops", "base_a")] and "not counted" in listed[("offsets", "exact")]
    assert ("drops", "control_nothing") in listed and ("offsets", "negative_control") in listed
    assert "counted once, from mapchange" in md(tmp_path)
    # without mapchange the next source in the fixed order is the one
    os.rename(os.path.join(mc, "results.json"), os.path.join(mc, "x.json"))
    _, res = run_main(tmp_path, gt, {"offsets": off, "drops": dr})
    assert res["baseline"]["counted_from"] == "drops" and res["per_source"]["baseline"]["good"] == 7


def test_run_without_tracking_rows_is_listed_not_an_error(tmp_path, gt):
    aborted = [frame(0, 0.0, result="skipped_no_imu"), frame(1, 0.4, state="INITIALIZING")]
    code, res = run_main(tmp_path, gt, two(tmp_path, {"o1": step_run(), "abort": aborted}, {"m": step_run()}))
    assert code == 0
    assert {"source": "offsets", "run": "abort", "why": "no tracking rows (listed, not an error)"} in res["listed"]


def test_frame_without_pose_line_is_counted_not_interpolated(tmp_path, gt):
    run = step_run() + [frame(400, 0.9, 0.0, pose=False)]
    _, res = run_main(tmp_path, gt, two(tmp_path, {"r": run}, {"m": step_run()}))
    assert res["join"]["offsets"]["no_pose"] == 1 and res["per_source"]["offsets"]["usable"] == 271
    assert res["per_source"]["offsets"]["good"] == 150  # the frame is not classified


# --- verdict

@pytest.mark.parametrize("n_good,n_bad", [(49, 150), (150, 49)])
def test_fewer_than_100_per_class_gives_exit_1_and_no_interval(tmp_path, gt, n_good, n_bad):
    run = step_run(n_good, n_bad)  # two sources: the pooled class stays below 100
    code, res = run_main(tmp_path, gt, two(tmp_path, {"r": run}, {"m": run}))
    assert code == 1 and res["status"] == "insufficient" and res["reasons"]
    assert "table" not in res and "separating_single" not in res
    assert "No interval is given" in md(tmp_path) and "Separating" not in md(tmp_path)


def test_exactly_100_per_class_is_enough_and_99_is_not(tmp_path, gt):
    def pair(ga, ba, gb, bb, tag):
        return two(tmp_path, {"r": step_run(ga, ba)}, {"m": step_run(gb, bb)}, tag=tag)
    assert run_main(tmp_path, gt, pair(50, 50, 50, 50, "a"))[0] == 0
    code, res = run_main(tmp_path, gt, pair(50, 50, 49, 50, "b"))
    assert code == 1 and res["reasons"] == ["good frames 99 < 100"]
    code, res = run_main(tmp_path, gt, pair(50, 50, 50, 49, "c"))
    assert code == 1 and res["reasons"] == ["bad frames 99 < 100"]


def test_variants_are_listed_one_per_row_also_when_insufficient(tmp_path, gt):
    entries = {"same": {"changed_share": 0.0, "pierced_share": 0.0005}, "no_island": {"changed_share": 0.0862}}
    mc = make_suite(tmp_path, "mapchange", {"same": block(0, 150, lambda i: good(i, 0.5)),
                                            "no_island": block(0, 150, lambda i: good(i, 0.7)) + block(150, 120, bad)},
                    entries=entries)
    code, res = run_main(tmp_path, gt, {"mapchange": mc})
    assert code == 1 and res["status"] == "insufficient"
    v = {x["name"]: x for x in res["variants"]}
    assert v["same"]["share_sum"] == pytest.approx(0.0005) and v["same"]["ratio_min"] == 0.5 and v["same"]["bad"] == 0
    assert v["no_island"]["changed_share"] == 0.0862 and v["no_island"]["share_sum"] is None
    assert (v["no_island"]["good"], v["no_island"]["bad"], v["no_island"]["ratio_min"]) == (150, 120, 0.7)
    assert "| no_island | 0.0862 |" in md(tmp_path)


# --- sources, datasets, provenance

@pytest.mark.parametrize("label,suite", [("frame_drops", "drops"), ("drops", "offsets"), ("boundary_full", "offsets")])
def test_source_name_must_be_the_suite(tmp_path, gt, label, suite):
    src = {"mapchange": make_suite(tmp_path, "mapchange", {"m": step_run()}),
           label: make_suite(tmp_path, "x", {"r": step_run()}, suite=suite)}
    code, res = run_main(tmp_path, gt, src)
    assert code == 1 and res["status"] == "error" and "suite" in res["error"]


def test_a_suite_dir_is_given_once_and_boundary_full_is_not_a_bad_source(tmp_path, gt):
    off = make_suite(tmp_path, "offsets", {"r": step_run()})
    code, res = run_main(tmp_path, gt, {"offsets": off, "drops": off})
    assert code == 1 and "repeated" in res["error"]
    bf = make_suite(tmp_path, "boundary_full", {"r": step_run()})
    code, res = run_main(tmp_path, gt, {"offsets": off, "boundary_full": bf})
    assert res["status"] == "insufficient" and res["per_source"]["boundary_full"]["bad"] == 120


def test_dataset_digest_must_match_the_ground_truth_directory(tmp_path, gt):
    code, res = run_main(tmp_path, gt, enough(tmp_path, mc={"sha": "b" * 64}))
    assert code == 1 and res["status"] == "error" and "dataset_sha256" in res["error"]
    # a shifted ground truth in another dataset directory has stamps for every frame but is not the suites' dataset
    os.makedirs(tmp_path / "other")
    with open(gt) as f, open(tmp_path / "other" / "traj_gt.txt", "w") as g:
        g.write(f.read().replace(" 0.500000000 0.000000000", " 1.500000000 0.000000000"))
    code, res = run_main(tmp_path, str(tmp_path / "other" / "traj_gt.txt"), enough(tmp_path, tag="2"))
    assert code == 1 and "digest" in res["error"]


def test_mixed_core_tree_is_refused_unless_allowed(tmp_path, gt):
    src = enough(tmp_path, off={"core_tree": "1" * 40}, mc={"core_tree": "2" * 40})
    code, res = run_main(tmp_path, gt, src)
    assert code == 1 and res["status"] == "error" and "core_tree" in res["error"] and "--allow-mixed-code" in res["error"]
    code, res = run_main(tmp_path, gt, src, "--allow-mixed-code")
    assert code == 0 and res["mixed_core_tree"] is True
    assert "mixed core_tree" in md(tmp_path) and "1" * 40 in md(tmp_path) and "2" * 40 in md(tmp_path)


def test_same_core_tree_and_missing_keys_shown_as_not_recorded(tmp_path, gt):
    src = enough(tmp_path, mc={"core_tree": "2" * 40, "code_commit": "c" * 40, "code_dirty": "no"})
    code, res = run_main(tmp_path, gt, src)
    assert code == 0 and res["mixed_core_tree"] is False  # a source without core_tree is reported, not a mix
    assert res["provenance"]["offsets"] == {"code_commit": "not recorded", "core_tree": "not recorded",
                                            "code_dirty": "not recorded", "threads": "not recorded"}
    assert res["provenance"]["mapchange"]["core_tree"] == "2" * 40 and "not recorded" in md(tmp_path)


def test_a_failed_run_leaves_no_stale_output(tmp_path, gt):
    src = enough(tmp_path)
    assert run_main(tmp_path, gt, src)[0] == 0 and os.path.exists(tmp_path / "out" / "calibration.md")
    code, res = run_main(tmp_path, gt, {"offsets": str(tmp_path / "nowhere")})
    assert code == 1 and res["status"] == "error" and not os.path.exists(tmp_path / "out" / "calibration.md")
    # a bad stamp in a frames.csv is an error with a calibration.json, not a traceback
    assert run_main(tmp_path, gt, src)[0] == 0
    path = os.path.join(src["offsets"], "runs", "o1", "frames.csv")
    open(path, "a").write("abc,estimated,0,TRACKING,0,0.5\n")
    code, res = run_main(tmp_path, gt, src)
    assert code == 1 and res["status"] == "error" and not os.path.exists(tmp_path / "out" / "calibration.md")


# --- broken input is refused

def _edit_lines(path, f):
    rows = [line.split() for line in open(path) if line.strip()]
    open(path, "w").write("\n".join(" ".join(f(v)) for v in rows) + "\n")


def _json_edit(path, f):
    data = json.load(open(path))
    open(path, "w").write(json.dumps(f(data)))


def _dup_rows(src):
    p = os.path.join(src["offsets"], "runs", "o1", "frames.csv")
    lines = open(p).read().splitlines()
    open(p, "w").write("\n".join(lines + lines[1:2]) + "\n")


def _nan_ratio(src):
    p = os.path.join(src["offsets"], "runs", "o1", "frames.csv")
    lines = open(p).read().splitlines()
    cols = lines[0].split(",")
    row = lines[5].split(",")
    row[cols.index("inlier_ratio")] = "nan"
    lines[5] = ",".join(row)
    open(p, "w").write("\n".join(lines) + "\n")


REFUSED = {
    "nan_ratio": (_nan_ratio, "non-finite inlier_ratio"),
    "nan_position": (lambda s: _edit_lines(os.path.join(s["offsets"], "runs", "o1", "traj_localization.txt"),
                                           lambda v: [v[0], "nan"] + v[2:]), "non-finite"),
    "nan_quaternion": (lambda s: _edit_lines(os.path.join(s["offsets"], "runs", "o1", "traj_localization.txt"),
                                             lambda v: v[:4] + ["nan"] * 4), "non-finite"),
    "missing_traj": (lambda s: os.remove(os.path.join(s["offsets"], "runs", "o1", "traj_localization.txt")),
                     "no traj_localization.txt"),
    "duplicate_stamp": (_dup_rows, "duplicate stamp_ns"),
    "repeated_result_name": (lambda s: _json_edit(os.path.join(s["mapchange"], "results.json"),
                                                  lambda d: dict(d, results=d["results"] * 2)), "repeated run name"),
    "results_json_is_a_list": (lambda s: _json_edit(os.path.join(s["mapchange"], "results.json"), lambda d: [d]),
                               "results.json"),
    "threads_is_a_list": (lambda s: _json_edit(os.path.join(s["mapchange"], "results.json"),
                                               lambda d: dict(d, threads=[1])), "AttributeError"),
}


@pytest.mark.parametrize("case", sorted(REFUSED))
def test_broken_input_is_refused_with_no_table(tmp_path, gt, case):
    hack, text = REFUSED[case]
    src = enough(tmp_path)
    hack(src)
    code, res = run_main(tmp_path, gt, src)
    assert code == 1 and res["status"] == "error" and text in res["error"] and "table" not in res
    assert not os.path.exists(tmp_path / "out" / "calibration.md")


def test_non_finite_ground_truth_is_refused(tmp_path, gt):
    with open(gt, "a") as f:
        f.write(f"{N * 0.1:.9f} nan 0 0 0 0 0 1\n")
    code, res = run_main(tmp_path, gt, enough(tmp_path))
    assert code == 1 and res["status"] == "error" and "non-finite" in res["error"]


def test_single_frame_without_pose_line_is_still_only_counted(tmp_path, gt):
    run = step_run() + [frame(400, 0.9, 0.0, pose=False)]
    code, res = run_main(tmp_path, gt, two(tmp_path, {"r": run}, {"m": step_run()}))
    assert code == 0 and res["join"]["offsets"]["no_pose"] == 1


# --- what the 5-in-a-row line covers

def test_five_in_a_row_line_states_short_episodes_and_the_largest_delay(tmp_path, gt):
    short = {f"s{k}": block(0, 4, lambda i: bad(i, 0.96)) for k in range(50)}  # 200 bad frames never scored
    late = block(0, 195, lambda i: bad(i, 0.96)) + block(195, 5, bad)  # flagged only in the last of 200 frames
    code, res = run_main(tmp_path, gt, two(tmp_path, {"r": step_run(), "l": late, **short}, {"m": step_run()}))
    assert code == 0
    sep = res["separating_5"]
    assert sep["interval"] == [0.25, 0.9] and sep["scored_episodes"] == 3
    assert sep["short_episodes"] == 50 and sep["short_bad_frames"] == 200
    assert sep["largest_delay_s"] == pytest.approx(19.9)
    assert res["separating_single"]["interval"] is None  # the single-frame rule sees the late bad frames
    line = [x for x in md(tmp_path).splitlines() if x.startswith("Separating thresholds (5 in a row)")][0]
    assert "scored episodes 3, short episodes 50 (200 bad frames not scored)" in line
    assert "largest flag delay inside the interval 19.90 s" in line
