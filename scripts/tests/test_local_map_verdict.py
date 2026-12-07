"""local_map_verdict.py: each line at its boundary, the invalid paths and the 5 GB switch, on synthetic run directories."""
import csv
import json
import os
import subprocess
import sys

import pytest

SCRIPT = os.path.join(os.path.dirname(__file__), "..", "local_map_verdict.py")
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import local_map_verdict as lv  # noqa: E402

TODAY_POINTS, OPT1_MAP, OPT1_LOCAL = 4_000_000, 300_000, 700_000  # 1 000 000 held = exactly 25.0 % of today's 4 000 000
N = 40


def write_csv(path, header, rows):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", newline="") as f:
        csv.writer(f).writerows([header] + rows)


def messages(path, map_points, local_points=None, local_bytes=1_000_000):
    rows = [[1, "/glim_localization/map", map_points, map_points * 12]]
    if local_points is not None:
        rows += [[2, "/glim_localization/local_map", local_points, local_bytes], [3, "/glim_localization/local_map", 1, 12]]
    write_csv(path, ["recv_ns", "topic", "points", "serialized_bytes"], rows)


def write_json(path, data):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as f:
        json.dump(data, f)


def yard(path, med=0.050, p95=0.060, drops=0, state="TRACKING", scans=N, played=None, reset=0, harness_failed=False, drain="last_stamp"):
    """N statuses 0.1 s apart; from 2 s on, 20 values: 18 at `med` and the last two at `p95` (nearest rank 19 of 20)."""
    rows = []
    for i in range(N):
        t = med if i < N - 2 else p95
        rows.append([100 + 0.1 * i, state if i == N - 1 else "TRACKING", drops if i == N - 1 else 0, 0.001 if i < 3 else t,
                     reset if i >= 5 else 0])
    write_csv(os.path.join(path, "status.csv"), ["stamp", "state", "input_backlog_drops", "processing_time", "reset_count"], rows)
    write_json(os.path.join(path, "run.json"), {"harness_failed": harness_failed, "scans_played": scans if played is None else played,
                                                 "drain": drain, "final_state": state})


def build(root, hwm=None, a=(0.050, 0.060), b=(0.050, 0.060), held=None, builds=None, local_bytes=1_000_000, pilot=None, label="M"):
    hwm = {"false": 1000, "today": 1300, "opt1": 1300, "opt2": 1010, **(hwm or {})}
    node = {"false": 2000, "today": 2300, "opt1": 2300}
    write_json(os.path.join(root, "pilot.json"), pilot or {"map_used": label, "node_vm_hwm_kb": 4_000_000, "harness_vm_hwm_kb": 3_000_000})
    for arm in ("false", "today", "opt1", "opt2"):
        for i in (1, 2, 3):
            d = os.path.join(root, "route", f"{arm}_{i}")
            write_json(os.path.join(d, "run.json"), {"arm": arm, "map": label, "vm_hwm_kb": hwm[arm], "pose_count": 4600})
            if arm == "opt1":
                messages(os.path.join(d, "messages.csv"), OPT1_MAP, held if held is not None else OPT1_LOCAL, local_bytes)
                write_csv(os.path.join(d, "builds.csv"), ["query_start_ns", "publish_start_ns", "publish_end_ns", "points", "data_bytes"],
                          [[0, t, t + 5, 10, 120] for t in (builds or [50_000_000] * 20)])
            else:
                messages(os.path.join(d, "messages.csv"), TODAY_POINTS if arm == "today" else 0)
    for arm in ("false", "today", "opt1"):
        for i in (1, 2, 3):
            write_json(os.path.join(root, "node_static", f"{arm}_{i}", "result.json"), {"arm": arm, "map": label, "vm_hwm_kb": node[arm]})
    for i, (am, ap) in enumerate([a, a, a], 1):
        yard(os.path.join(root, "yard", f"A_{i}"), am, ap)
    for i in (1, 2, 3):
        yard(os.path.join(root, "yard", f"B_{i}"), *b)
        messages(os.path.join(root, "yard", f"B_{i}", "view", "messages.csv"), 10, 10)
        yard(os.path.join(root, "yard", f"C_{i}"), 0.2, 0.3)
    return root


def verdict(root):
    p = subprocess.run([sys.executable, SCRIPT, str(root)], capture_output=True, text=True)
    return p.returncode, p.stdout


def test_all_pass(tmp_path):
    code, out = verdict(build(str(tmp_path)))
    assert code == 0, out


def test_line1_boundary(tmp_path):
    # held = map 300 000 + local 700 000 = 1 000 000 = exactly 25.0 % of 4 000 000
    assert verdict(build(str(tmp_path / "a")))[0] == 0
    code, out = verdict(build(str(tmp_path / "b"), held=OPT1_LOCAL + 1))
    assert code == 1 and "line 1: FAIL" in out


def test_line1_uses_smallest_today_and_largest_opt1(tmp_path):
    root = build(str(tmp_path))
    messages(os.path.join(root, "route", "today_2", "messages.csv"), 3_999_999)  # the smallest today: 25.0 % no longer holds
    assert verdict(root)[0] == 1


def test_line2_equal_rss_passes_and_one_kb_more_fails(tmp_path):
    assert verdict(build(str(tmp_path / "a"), hwm={"opt1": 1300}))[0] == 0
    code, out = verdict(build(str(tmp_path / "b"), hwm={"opt1": 1301}))
    assert code == 1 and "line 2 harness: FAIL" in out


def test_line2_node_alone_fails(tmp_path):
    root = build(str(tmp_path))
    for i in (1, 2, 3):
        write_json(os.path.join(root, "node_static", f"opt1_{i}", "result.json"), {"arm": "opt1", "map": "M", "vm_hwm_kb": 2301})
    code, out = verdict(root)
    assert code == 1 and "line 2 node: FAIL" in out and "line 2 harness: PASS" in out


def test_line2_is_a_median(tmp_path):
    root = build(str(tmp_path))
    write_json(os.path.join(root, "route", "opt1_1", "run.json"), {"arm": "opt1", "map": "M", "vm_hwm_kb": 9999, "pose_count": 1})
    assert verdict(root)[0] == 0  # one high run of three does not move the median


def test_line3_five_percent_against_the_spread(tmp_path):
    # A: median 0.100 (spread 0 -> allowed 5 % = 0.005); B at +0.005 passes, +0.0051 fails
    assert verdict(build(str(tmp_path / "a"), a=(0.100, 0.100), b=(0.105, 0.105)))[0] == 0
    assert verdict(build(str(tmp_path / "b"), a=(0.100, 0.100), b=(0.1051, 0.1051)))[0] == 1
    # the spread of A (three runs at 0.100, 0.100 and 0.120: range 0.020) is larger than 5 %: B at +0.020 passes
    root = build(str(tmp_path / "c"), a=(0.100, 0.100), b=(0.100, 0.100))
    yard(os.path.join(root, "yard", "A_3"), 0.120, 0.120)
    assert verdict(root)[0] == 0
    for i in (1, 2, 3):
        yard(os.path.join(root, "yard", f"B_{i}"), 0.119, 0.119)  # +0.019 is above 5 % and inside the spread
    assert verdict(root)[0] == 0
    for i in (1, 2, 3):
        yard(os.path.join(root, "yard", f"B_{i}"), 0.1201, 0.1201)  # median of A is 0.100; allowed max(0.005, 0.020) = 0.020
    assert verdict(root)[0] == 1


def test_line3_p95_alone_fails(tmp_path):
    code, out = verdict(build(str(tmp_path), a=(0.100, 0.100), b=(0.100, 0.200)))
    assert code == 1 and "line 3: FAIL" in out


def test_line4_build_time_200_ms(tmp_path):
    assert verdict(build(str(tmp_path / "a"), builds=[200_000_000] * 20))[0] == 0
    code, out = verdict(build(str(tmp_path / "b"), builds=[200_000_001] * 20))
    assert code == 1 and "line 4: FAIL" in out


def test_line4_p95_is_nearest_rank_the_higher_value(tmp_path):
    # 20 builds: the 19th is the 95th percentile (rank 19); one slow build of 20 does not decide, two do
    one = [50_000_000] * 19 + [900_000_000]
    assert verdict(build(str(tmp_path / "a"), builds=one))[0] == 0
    assert verdict(build(str(tmp_path / "b"), builds=[50_000_000] * 18 + [900_000_000] * 2))[0] == 1


def test_line4_message_size_5_000_000_bytes(tmp_path):
    assert verdict(build(str(tmp_path / "a"), local_bytes=5_000_000))[0] == 0
    code, out = verdict(build(str(tmp_path / "b"), local_bytes=5_000_001))
    assert code == 1 and "line 4: FAIL" in out


@pytest.mark.parametrize("what", ["run", "file", "arm", "map"])
def test_a_missing_or_wrong_route_run_is_invalid(tmp_path, what):
    root = build(str(tmp_path))
    d = os.path.join(root, "route", "opt1_2")
    if what == "run":
        for n in os.listdir(d):
            os.remove(os.path.join(d, n))
        os.rmdir(d)
    elif what == "file":
        os.remove(os.path.join(d, "builds.csv"))
    elif what == "arm":
        write_json(os.path.join(d, "run.json"), {"arm": "today", "map": "M", "vm_hwm_kb": 1300})
    else:
        write_json(os.path.join(d, "run.json"), {"arm": "opt1", "map": "fallback", "vm_hwm_kb": 1300})
    assert verdict(root)[0] == 3


def test_a_missing_yard_run_is_invalid(tmp_path):
    root = build(str(tmp_path))
    os.remove(os.path.join(root, "yard", "C_3", "status.csv"))
    assert verdict(root)[0] == 3


@pytest.mark.parametrize("kw", [dict(drops=1), dict(state="LOST"), dict(scans=N + 1), dict(played=0), dict(harness_failed=True),
                                dict(drain="timeout"), dict(reset=1)])
def test_a_bad_yard_run_is_invalid_never_a_pass(tmp_path, kw):
    # reset=1: one status is that of a reset, so N - 1 frames have a status for N scans
    root = build(str(tmp_path))
    yard(os.path.join(root, "yard", "B_2"), **kw)
    assert verdict(root)[0] == 3


def test_a_scan_without_a_status_is_invalid(tmp_path):
    root = build(str(tmp_path))
    path = os.path.join(root, "yard", "A_1", "status.csv")
    with open(path) as f:
        lines = f.readlines()
    with open(path, "w") as f:
        f.writelines(lines[:-1])  # the last status is missing
    assert verdict(root)[0] == 3


def test_invalid_beats_a_failure(tmp_path):
    root = build(str(tmp_path), hwm={"opt1": 5000})
    os.remove(os.path.join(root, "yard", "B_1", "status.csv"))
    assert verdict(root)[0] == 3


def test_no_pilot_is_invalid(tmp_path):
    root = build(str(tmp_path))
    os.remove(os.path.join(root, "pilot.json"))
    assert verdict(root)[0] == 3


def test_the_5_gb_switch(tmp_path):
    # 4 882 812 kB * 1024 = 4 999 999 488 bytes: not above 5e9, map M; one kB more is 5 000 000 512: the fallback
    below = {"map_used": "M", "node_vm_hwm_kb": 4_882_812, "harness_vm_hwm_kb": 1}
    above = {"map_used": "M", "node_vm_hwm_kb": 1, "harness_vm_hwm_kb": 4_882_813}
    assert verdict(build(str(tmp_path / "a"), pilot=below))[0] == 0
    assert verdict(build(str(tmp_path / "b"), pilot=above))[0] == 3  # the pilot says fallback, pilot.json and the runs say M
    fallback = dict(above, map_used="fallback")
    assert verdict(build(str(tmp_path / "c"), pilot=fallback, label="fallback"))[0] == 0
    assert verdict(build(str(tmp_path / "d"), pilot=fallback, label="M"))[0] == 3  # the runs used M after the switch
    assert verdict(build(str(tmp_path / "e"), pilot=dict(below, map_used="fallback"), label="fallback"))[0] == 3
    assert verdict(build(str(tmp_path / "f"), pilot=above, label="fallback"))[0] == 3  # runs right, pilot.json says M


def test_invalid_directories_are_listed_not_read(tmp_path):
    root = build(str(tmp_path))
    os.makedirs(os.path.join(root, "yard", "B_1.invalid-1"))
    code, out = verdict(root)
    assert code == 0 and "excluded, not read: yard/B_1.invalid-1" in out


def test_percentile_and_usage():
    assert lv.percentile95(list(range(1, 21))) == 19
    assert lv.percentile95(list(range(1, 22))) == 20  # ceil(19.95) = 20, the higher rank
    assert subprocess.run([sys.executable, SCRIPT], capture_output=True).returncode == 2
