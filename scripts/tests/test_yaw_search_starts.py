"""os1_128_pose_sweep.sh with SWEEP_STAMPS and SWEEP_RUNS (stub replay), and yaw_search_starts.py on a synthetic fixture."""
import json
import math
import os
import subprocess
import sys

import pytest

sys.path.insert(0, os.path.dirname(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import smoke_map_cache as cache  # noqa: E402
import yaw_search_starts  # noqa: E402
from test_os1_128_pose_sweep import REPLAY, q_axis, qmul, setup  # noqa: E402,F401

T0 = 1700000080.0
HEADER = "stamp_ns,result,frame_id,state,reset_count,num_points_raw,num_points_preprocessed,num_imu_fed,t_load_ms,t_preprocess_ms,t_odometry_ms,inlier_ratio,residual,num_map_factors,num_tiles,num_wheel_fed,wheel\n"
STAMPS = "1700000081.004 1700000080.5"
SPARSE = ("[warn] dropping the frame at 1700000080.900 s: 50 points are too few for the initial pose search (init_yaw_search_min_points 500);"
          " later sparse frames are dropped silently until the search runs\n")


def glim(i):  # GLIM pose i: along x at 2 m/s + 2 m/s^2 * t (central difference 4 m/s at i = 10, 3 m/s at i = 5), turning about z
    return [T0 + 0.1 * i, 0.2 * i + 0.01 * i * i, 1.0, 0.0, *qmul(q_axis(2, 3 * i), q_axis(0, 10))]


def tum(poses):
    return "".join(" ".join("%.9f" % v for v in p) + "\n" for p in poses)


def frames(stamps, ratios, state="TRACKING"):
    return HEADER + "".join(f"{round(t * 1e9)},estimated,{i},{state},0,100,90,10,1,1,1,{r},0.1,5,3,0,unused\n" for i, (t, r) in enumerate(zip(stamps, ratios)))


def run_dir(path, code, rows="", traj="", log="", summary=None, init=None):
    path.mkdir(parents=True)
    (path / "exit_code").write_text(f"{code}\n")
    (path / "frames.csv").write_text(HEADER + rows if rows and not rows.startswith("stamp_ns") else rows or HEADER)
    (path / "traj_localization.txt").write_text(traj)
    (path / "replay.log").write_text(log)
    if summary:
        (path / "summary.json").write_text(json.dumps({"init_search": summary}))
    if init:
        (path / "replay_args.json").write_text(json.dumps({"argv": ["replay", "--init-pose", *map(repr, init)]}))


@pytest.fixture
def fixture(tmp_path):
    (tmp_path / "data").mkdir()
    # gyro (0.3, 0, 2.0) rad/s in the scan [T0 + 1.0, T0 + 1.1), (0.3, 0, 0.4) elsewhere; samples every 0.02 s, off the frame stamps
    (tmp_path / "data" / "imu.csv").write_text("stamp_ns,acc_x,acc_y,acc_z,gyro_x,gyro_y,gyro_z\n" + "".join(
        f"{round((T0 + 0.02 * k + 0.005) * 1e9)},0,0,9.8,0.3,0,{2.0 if 50 <= k < 55 else 0.4}\n" for k in range(100)))
    (tmp_path / "ref").mkdir()
    (tmp_path / "ref" / "frames.csv").write_text(frames([T0 + 0.1 * i for i in range(20)], [0.5 + 0.02 * i for i in range(20)]))
    (tmp_path / "gt.txt").write_text(tum([glim(i) for i in range(20)]))
    s = tmp_path / "sweep" / "1700000081.004"
    given = glim(10)[1:]
    moved = [given[0] + 0.3, *given[1:3], *qmul(q_axis(2, 6), given[3:])]  # frame 0 of the search: 0.3 m and 6 deg away
    t = [T0 + 1.0 + 0.1 * i for i in range(5)]
    run_dir(s / "exact_nosearch", 0, frames(t, [0.6, 0.71, 0.72, 0.73, 0.9]), tum([[t[i], *glim(10 + i)[1:]] for i in range(5)]), init=given)
    run_dir(s / "exact_search", 0, frames(t[:3], [0.65, 0.8, 0.8]), tum([[t[0], *moved]] + [[t[i], *glim(10 + i)[1:]] for i in (1, 2)]), init=given,
            summary={"result": "ACCEPTED", "reason": "NONE", "candidates": 24, "candidates_total": 24, "score": 0.675, "yaw_offset_deg": 6.0,
                     "runner_up_score": 0.5, "runner_up_yaw_offset_deg": 90.0, "seconds": 1.25})
    # The sparse-frame warning names the search too, before the search line
    log = SPARSE + ("[error] initial pose search (yaw grid) at 1700000081.004 s rejected the given pose: best inlier ratio 0.612 (yaw correction -2.5 deg)"
                    " is below 0.700 (runner-up 0.590 at 90.0 deg; 24 of 24 candidates in 1.500 s); the localization is lost until it is initialized again\n")
    run_dir(s / "yaw90_search", 1, frames(t[:1], [0.3], "LOST"), tum([[t[0], *given]]), log, init=given)
    s2 = tmp_path / "sweep" / "1700000080.5"
    log = ("[info] initial pose search (yaw grid) at 1700000080.500 s: accepted a yaw correction of -90.0 deg with inlier ratio 0.810"
           " (runner-up 0.640 at 0.0 deg; 20 of 24 candidates in 0.900 s)\nis LOST at frame\n")
    run_dir(s2 / "yaw90_search", 1, frames([T0 + 0.5, T0 + 0.6], [0.81, 0.3], "LOST"), tum([glim(5), [T0 + 0.6, 9, 9, 9, 0, 0, 0, 1]]), log, init=glim(5)[1:])
    # Frame 0 dropped, then estimated at the given pose: the first pose is not frame 0's
    dropped = frames([T0 + 0.5], [""]).replace(",estimated,", ",dropped,") + frames([T0 + 0.6, T0 + 0.7], [0.7, 0.75]).split("\n", 1)[1]
    run_dir(s2 / "exact_nosearch", 0, dropped, tum([[T0 + 0.6, *glim(5)[1:]], [T0 + 0.7, *glim(7)[1:]]]), init=glim(5)[1:])
    (tmp_path / "sweep" / "1700000080.25").mkdir()  # between reference frames and GLIM poses (0.05 s off): nothing paired
    (tmp_path / "sweep" / "plots").mkdir()  # not a stamp
    return tmp_path


def report(path, capsys):
    assert yaw_search_starts.main([str(path / "sweep"), "--reference", str(path / "ref"), "--data", str(path / "data"), "--gt", str(path / "gt.txt")]) == 0
    return capsys.readouterr().out


def test_table(fixture, capsys):
    out = report(fixture, capsys)
    off, rest = out.split("## 1700000080.25 s")[1].split("## 1700000080.5 s")
    first, second = rest.split("## 1700000081.004 s")
    assert "scan: mean gyro norm n/a rad/s; GLIM speed n/a m/s; r_tracked n/a\nexact_nosearch: missing" in off
    # Stamps in time order; scan [T0 + 1.0, T0 + 1.1): 5 samples of |(0.3, 0, 2.0)|; speed (x11 - x9) / 0.2 s; reference frame 10
    assert f"scan: mean gyro norm {math.hypot(0.3, 2.0):.3f} rad/s; GLIM speed 4.000 m/s; r_tracked 0.700" in second
    assert "exact_nosearch: outcome completed, exit 0; r_first 0.600; frames 1 to 3: 0.710, 0.720, 0.730; frame 0 from the given pose 0.000 m, 0.00 deg" in second
    assert ("exact_search: outcome completed, exit 0; search ACCEPTED (NONE): r_search 0.675 at a yaw correction of 6.0 deg, runner-up 0.500, "
            "gap 0.175, 24 of 24 candidates in 1.250 s; frame 0 from the given pose 0.300 m, 6.00 deg") in second
    assert "  accepted: TRACKING 3, DEGRADED 0, LOST 0; right 2, between 1, wrong 0, unpaired 0; ATE rmse 0.1732 m over 3 paired; accepted pose between (0.300 m, 6.00 deg from GLIM)" in second
    # A rejected search from the log (not the sparse-frame warning before it): no accepted line
    assert ("yaw90_search: outcome rejected, exit 1; search REJECTED (LOW_SCORE): r_search 0.612 at a yaw correction of -2.5 deg, runner-up 0.590, gap 0.022, "
            "24 of 24 candidates in 1.500 s; frame 0 from the given pose 0.000 m, 0.00 deg") in second
    assert second.count("accepted:") == 1
    assert "r_tracked - r_first 0.100; r_search - r_first 0.075" in second
    # An accepted search that is LOST later: from the log; scan [T0 + 0.5, T0 + 0.6) has 5 samples of |(0.3, 0, 0.4)|
    assert f"scan: mean gyro norm {0.5:.3f} rad/s; GLIM speed 3.000 m/s; r_tracked 0.600" in first
    assert "exact_nosearch: outcome completed, exit 0; r_first n/a; frames 1 to 3: 0.700, 0.750; frame 0 not estimated\nexact_search: missing" in first
    assert ("yaw90_search: outcome lost, exit 1; search ACCEPTED (NONE): r_search 0.810 at a yaw correction of -90.0 deg, runner-up 0.640, gap 0.170, "
            "20 of 24 candidates in 0.900 s; frame 0 from the given pose 0.000 m, 0.00 deg") in first
    assert "  accepted: TRACKING 0, DEGRADED 0, LOST 2; right 1, between 0, wrong 1, unpaired 0;" in first and "accepted pose right (0.000 m, 0.00 deg from GLIM)" in first
    assert "r_tracked - r_first n/a; r_search - r_first n/a" in first
    assert report(fixture, capsys) == out  # deterministic


@pytest.mark.parametrize("message,expected", [
    ("ambiguous: inlier ratio 0.800 at a yaw correction of 1.0 deg and 0.790 at 180.0 deg differ by no more than 0.020 (24 of 24 candidates in 1.000 s)",
     ("AMBIGUOUS", 0.8, 1.0, 0.79, "24 of 24", 1.0)),
    ("out of range: inlier ratio 0.900 at a yaw correction of 45.0 deg lies 3.00 m from the given pose, beyond 2.00 m (best within 0.600; 24 of 24 candidates in 2.000 s)",
     ("OUT_OF_RANGE", 0.9, 45.0, 0.6, "24 of 24", 2.0)),
    ("the time budget of 1.000 s ran out after 7 of 24 candidates in 1.001 s (best inlier ratio 0.500 at a yaw correction of 15.0 deg, runner-up 0.450 at 60.0 deg)",
     ("TRUNCATED", 0.5, 15.0, 0.45, "7 of 24", 1.001)),
    ("the time budget of 1.000 s ran out after 1 of 24 candidates in 1.001 s (best inlier ratio 0.500 at a yaw correction of 15.0 deg, no runner-up)",
     ("TRUNCATED", 0.5, 15.0, None, "1 of 24", 1.001)),
    ("the time budget of 1.000 s ran out after 7 of 24 candidates in 1.001 s (best inlier ratio 0.500 at a yaw correction of 15.0 deg)",  # before #210
     ("TRUNCATED", 0.5, 15.0, None, "7 of 24", 1.001)),
    ("best inlier ratio 0.300 (yaw correction 0.0 deg) is below 0.700 (beyond 2.50 m: 0.600 at 5.00 m; runner-up 0.200 at 90.0 deg; 2 of 24 candidates in 1.000 s)",
     ("LOW_SCORE", 0.3, 0.0, 0.2, "2 of 24", 1.0)),
    ("best inlier ratio 0.300 (yaw correction 0.0 deg) is below 0.700 (no runner-up; 1 of 24 candidates in 1.000 s)",
     ("LOW_SCORE", 0.3, 0.0, None, "1 of 24", 1.0)),
    ("best inlier ratio 0.300 (yaw correction 0.0 deg) is below 0.700 (24 of 24 candidates in 1.000 s)",  # before #210
     ("LOW_SCORE", 0.3, 0.0, None, "24 of 24", 1.0)),
    ("no candidate to score", ("NO_CANDIDATE", None, None, None, None, None)),
])
def test_search_from_log(tmp_path, message, expected):
    (tmp_path / "replay.log").write_text(f"[warn] other\n{SPARSE}[error] initial pose search (yaw grid) at 5.000 s rejected the given pose: {message}; the localization is lost\n")
    s = yaw_search_starts.search_of(str(tmp_path))
    assert (s["result"], s["reason"], s["score"], s["yaw"], s["runner_up"], s["candidates"], s["seconds"]) == ("REJECTED", *expected)


def test_sweep_at_stamps(setup, monkeypatch):
    entry = setup.path / "cache" / "map_full"
    (entry / "traj_glim.txt").write_text(tum([glim(i) for i in range(20)]))
    cache.seal(str(entry), json.loads((setup.path / "smoke" / "cache_key_full.json").read_text()))
    tool = setup.path / "build" / "tools" / "glim_localization_replay"
    # The stub also writes replay_args.json, an accepted search with the search, and one frame at the given pose, 0.01 s after --start
    tool.write_text(REPLAY.replace('case "${out}"', '''"${GLIM_LOC_PYTHON}" -c 'import json, sys
a = sys.argv[2:]; out = a[a.index("--out") + 1]; t = float(a[a.index("--start") + 1]) + 0.01
json.dump({"argv": a}, open(out + "/replay_args.json", "w"))
if "true" in open(out + "/keys").readline():
    json.dump({"init_search": {"result": "ACCEPTED", "reason": "NONE", "candidates": 24, "candidates_total": 24, "score": 0.8, "yaw_offset_deg": 0.0,
               "runner_up_score": 0.3, "runner_up_yaw_offset_deg": 90.0, "seconds": 1.0}}, open(out + "/summary.json", "w"))
open(out + "/frames.csv", "w").write(sys.argv[1] + "\\n%d,estimated,0,TRACKING,0,1,1,1,1,1,1,0.5,0.1,1,1,0,unused\\n" % round(t * 1e9))
open(out + "/traj_localization.txt", "w").write("%.9f " % t + " ".join(a[a.index("--init-pose") + 1:]) + "\\n")' "''' + HEADER.strip() + '''" replay $args
case "${out}"'''))
    monkeypatch.setenv("SWEEP_RUNS", "yaw90_search exact_nosearch exact_search")
    monkeypatch.setenv("SWEEP_STAMPS", "1700000081.004 1700000080.5 1700000079.5")
    status, text = setup()
    assert status == 1 and "no pose of" in text and "within 0.01 s of 1700000079.5 s" in text and not (setup.path / "sweep").exists()
    for runs, stamps in (("exact_search exact_search", STAMPS), ("exact_maybe", STAMPS), ("exact_search", "1e9"), ("exact_search", "1700000080.5 1700000080.5")):
        monkeypatch.setenv("SWEEP_RUNS", runs)
        monkeypatch.setenv("SWEEP_STAMPS", stamps)
        status, text = setup()
        assert status == 1 and "cannot plan the runs" in text and not (setup.path / "sweep").exists(), text
    monkeypatch.setenv("SWEEP_RUNS", "yaw90_search exact_nosearch exact_search")
    monkeypatch.setenv("SWEEP_STAMPS", STAMPS)
    status, text = setup()
    assert status == 0, text
    out = setup.path / "sweep"
    names = ("exact_nosearch", "exact_search", "yaw90_search")
    assert (out / "exit_codes.tsv").read_text().splitlines()[1:] == [
        f"{s}/{n}\t0\t{90 if n.startswith('yaw90') else 0}\t{str(n.endswith('_search')).lower()}\t0" for s in STAMPS.split() for n in names]
    for stamp, i, start in (("1700000081.004", 10, "1700000080.994"), ("1700000080.5", 5, "1700000080.49")):
        for name in names:
            argv = (out / stamp / name / "argv").read_text().split()
            assert argv[argv.index("--start") + 1] == start
            yaw = 90 if name == "yaw90_search" else 0
            pose = [float(v) for v in argv[argv.index("--init-pose") + 1:]]
            assert pose == pytest.approx([*glim(i)[1:4], *qmul(q_axis(2, yaw), glim(i)[4:])], abs=1e-9)  # traj_glim.txt has 9 decimals
        assert (out / stamp / "exact_nosearch" / "keys").read_text().startswith('"init_yaw_search": false')
    meta = json.loads((out / "sweep_meta.json").read_text())
    assert meta["stamps"] == STAMPS.split() and meta["runs"] == ["yaw90_search", "exact_nosearch", "exact_search"]
    ref = setup.path / "ref"
    ref.mkdir()
    (ref / "frames.csv").write_text(frames([T0 + 0.1 * i for i in range(20)], [0.9] * 20))
    (setup.path / "data" / "imu.csv").write_text("stamp_ns,acc_x,acc_y,acc_z,gyro_x,gyro_y,gyro_z\n")
    result = subprocess.run([sys.executable, os.path.join(os.path.dirname(__file__), "..", "yaw_search_starts.py"), str(out), "--reference", str(ref),
                             "--data", str(setup.path / "data"), "--gt", str(entry / "traj_glim.txt")], capture_output=True, text=True)
    assert result.returncode == 0, result.stderr
    assert result.stdout.count("frame 0 from the given pose 0.000 m, 0.00 deg") == 6
    assert result.stdout.count("accepted pose right (0.000 m, 0.00 deg from GLIM)") == 2
    assert "## 1700000080.5 s" in result.stdout.split("## 1700000081.004 s")[0]
    assert result.stdout.count("r_tracked - r_first 0.400; r_search - r_first 0.300") == 2
