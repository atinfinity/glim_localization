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


def messages(path, map_points=None, local=()):
    """messages.csv of the viewer: one ~/map message (None: none) and the ~/local_map messages (points, bytes) in order."""
    rows = [] if map_points is None else [[1, "/glim_localization/map", map_points, map_points * 12]]
    rows += [[2 + k, "/glim_localization/local_map", p, b] for k, (p, b) in enumerate(local)]
    write_csv(path, ["recv_ns", "topic", "points", "serialized_bytes"], rows)


SETTINGS = {"false": {"publish_map": 0, "publish_local_map": 0},
            "today": {"publish_map": 1, "map_cloud_voxel": 0.5, "publish_local_map": 0},
            "opt1": {"publish_map": 1, "map_cloud_voxel": 3, "publish_local_map": 1},
            "opt2": {"publish_map": 0, "map_cloud_voxel": 0.5, "publish_local_map": 1}}


def route_run(d, arm, label="M", hwm=1000, map_points=None, local=(), builds=None, **info):
    """One harness run as local_map_measure drive and view write it: run.json, builds.csv and messages.csv, nothing lost.
    map_points: the ~/map message (None: publish_map off); local: the ~/local_map messages; builds: build times [ns], one per
    local message by default. info overrides keys of run.json."""
    builds = [50_000_000] * len(local) if builds is None else builds
    write_json(os.path.join(d, "run.json"), {
        "arm": arm, "map": f"/out/maps/{label}", "vm_hwm_kb": hwm, "published_map_points": map_points or 0,
        "values": dict(SETTINGS[arm], local_map_radius=50, local_map_voxel=0.2), "pose_count": 4601,
        "route": {"speed": 2, "rate_hz": 10, "duration_s": 460, "stand_s": 60}, "build_count": len(builds), **info})
    write_csv(os.path.join(d, "builds.csv"), ["query_start_ns", "publish_start_ns", "publish_end_ns", "points", "data_bytes"],
              [[0, t, t + 5, 10, 120] for t in builds])
    messages(os.path.join(d, "messages.csv"), map_points, local)


def config_ros(path, voxel=3.0):
    """A config_ros.json with comments, as set_keys of local_map_measure.sh leaves it."""
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as f:
        f.write('// shipped\n{\n  "localization_ros": {\n    "publish_map": true,\n' +
                ('' if voxel is None else f'    "map_cloud_voxel": {voxel},\n') + '    "publish_local_map": true\n  }\n}\n')


def write_json(path, data):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as f:
        json.dump(data, f)


QOS_R = {"profile": "sensor_data", "reliability": "reliable", "depth": 5}


def yard(path, med=0.050, p95=0.060, drops=0, state="TRACKING", scans=N, played=None, reset=0, harness_failed=False, drain="last_stamp",
         cell=None, qos=None):
    """N statuses 0.1 s apart; from 2 s on, 20 values: 18 at `med` and the last two at `p95` (nearest rank 19 of 20)."""
    rows = []
    for i in range(N):
        t = med if i < N - 2 else p95
        rows.append([100 + 0.1 * i, state if i == N - 1 else "TRACKING", drops if i == N - 1 else 0, 0.001 if i < 3 else t,
                     reset if i >= 5 else 0])
    write_csv(os.path.join(path, "status.csv"), ["stamp", "state", "input_backlog_drops", "processing_time", "reset_count"], rows)
    write_json(os.path.join(path, "run.json"), {"harness_failed": harness_failed, "scans_played": scans if played is None else played,
                                                 "drain": drain, "final_state": state,
                                                 "cell": cell or os.path.basename(path).split("_")[0]})
    write_json(os.path.join(path, "config", "arm_ref.json"), {"arm": "R", "map_max_submaps": 5, "points_qos": QOS_R if qos is None else qos})


def build(root, hwm=None, a=(0.050, 0.060), b=(0.050, 0.060), held=None, builds=None, local_bytes=1_000_000, pilot=None, label="M"):
    hwm = {"false": 1000, "today": 1300, "opt1": 1300, "opt2": 1010, **(hwm or {})}
    node = {"false": 2000, "today": 2300, "opt1": 2300}
    write_json(os.path.join(root, "pilot.json"), pilot or {"map_used": label, "node_vm_hwm_kb": 4_000_000, "harness_vm_hwm_kb": 3_000_000})
    for i in (1, 2, 3):
        route = lambda arm: os.path.join(root, "route", f"{arm}_{i}")  # noqa: E731
        route_run(route("false"), "false", label, hwm["false"])  # nothing published: both files are header only
        route_run(route("today"), "today", label, hwm["today"], TODAY_POINTS)
        times = builds or [50_000_000] * 20  # the first (largest) local cloud, then small ones
        local = [(held if held is not None else OPT1_LOCAL, local_bytes)] + [(1, 12)] * (len(times) - 1)
        route_run(route("opt1"), "opt1", label, hwm["opt1"], OPT1_MAP, local, times)
        route_run(route("opt2"), "opt2", label, hwm["opt2"], None, [(5000, 60_000)] * 3)
    for arm in ("false", "today", "opt1"):
        for i in (1, 2, 3):
            d = os.path.join(root, "node_static", f"{arm}_{i}")
            write_json(os.path.join(d, "result.json"), {"arm": arm, "map": label, "vm_hwm_kb": node[arm]})
            messages(os.path.join(d, "view", "messages.csv"), {"false": None, "today": TODAY_POINTS, "opt1": OPT1_MAP}[arm])
            if arm == "opt1":
                config_ros(os.path.join(d, "config", "r2", "config_ros.json"))
    for i, (am, ap) in enumerate([a, a, a], 1):
        yard(os.path.join(root, "yard", f"A_{i}"), am, ap)
    for i in (1, 2, 3):
        yard(os.path.join(root, "yard", f"B_{i}"), *b)
        messages(os.path.join(root, "yard", f"B_{i}", "view", "messages.csv"), 10, [(10, 120)])
        config_ros(os.path.join(root, "yard", f"B_{i}", "config", "config_ros.json"))
        yard(os.path.join(root, "yard", f"C_{i}"), 0.2, 0.3)
    for kind in ("route", "node_static", "yard"):  # the host driver checked every run
        for name in os.listdir(os.path.join(root, kind)):
            host_check(os.path.join(root, kind, name))
    return root


def host_check(d, ok=True, run_exit=0):
    write_json(os.path.join(d, "host_check.json"), {"before": "load 0.1 0.1 0.1; containers []", "after": "load 0.1 0.1 0.1; containers []",
                                                     "expected_containers": "", "ok": ok, "run_exit": run_exit})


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
    route_run(os.path.join(root, "route", "today_2"), "today", "M", 1300, 3_999_999)  # the smallest today: 25.0 % no longer holds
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
    route_run(os.path.join(root, "route", "opt1_1"), "opt1", "M", 9999, OPT1_MAP, [(OPT1_LOCAL, 1_000_000)])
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
    assert code == 1 and "line 4 build: FAIL" in out and "line 4 ~/map: PASS" in out and "line 4 ~/local_map: PASS" in out


def test_line4_p95_is_nearest_rank_the_higher_value(tmp_path):
    # 20 builds: the 19th is the 95th percentile (rank 19); one slow build of 20 does not decide, two do
    one = [50_000_000] * 19 + [900_000_000]
    assert verdict(build(str(tmp_path / "a"), builds=one))[0] == 0
    assert verdict(build(str(tmp_path / "b"), builds=[50_000_000] * 18 + [900_000_000] * 2))[0] == 1


def set_size(path, topic_kind, size):
    """Set the serialized size of the first message of a kind ("map" or "local_map") in a viewer's messages.csv."""
    with open(path) as f:
        rows = list(csv.reader(f))
    row = next(r for r in rows[1:] if r[1].endswith("/" + topic_kind))
    row[3] = str(size)
    write_csv(path, rows[0], rows[1:])


ROUTE_OPT1 = ("route", "opt1_2", "messages.csv")
NODE_OPT1 = ("node_static", "opt1_3", "view", "messages.csv")
YARD_B = ("yard", "B_1", "view", "messages.csv")


@pytest.mark.parametrize("where", [ROUTE_OPT1, NODE_OPT1, YARD_B])
def test_line4_map_message_5_000_000_bytes_in_every_option_1_run(tmp_path, where):
    root = build(str(tmp_path))
    set_size(os.path.join(root, *where), "map", 5_000_000)
    assert verdict(root)[0] == 0
    set_size(os.path.join(root, *where), "map", 5_000_001)
    code, out = verdict(root)
    assert code == 1 and "line 4 ~/map: FAIL" in out and "line 4 ~/local_map: PASS" in out and "line 4 build: PASS" in out, out
    assert os.path.join(*where[:2]) in out


@pytest.mark.parametrize("where", [ROUTE_OPT1, YARD_B])
def test_line4_local_map_message_5_000_000_bytes(tmp_path, where):
    root = build(str(tmp_path))
    set_size(os.path.join(root, *where), "local_map", 5_000_000)
    assert verdict(root)[0] == 0
    set_size(os.path.join(root, *where), "local_map", 5_000_001)
    code, out = verdict(root)
    assert code == 1 and "line 4 ~/local_map: FAIL" in out and "line 4 ~/map: PASS" in out, out


@pytest.mark.parametrize("where", [("route", "today_1", "messages.csv"), ("node_static", "today_2", "view", "messages.csv")])
def test_a_large_map_message_of_today_is_not_judged(tmp_path, where):
    root = build(str(tmp_path))
    set_size(os.path.join(root, *where), "map", 69_000_000)
    assert verdict(root)[0] == 0


def test_a_large_option_2_local_message_is_not_judged(tmp_path):
    root = build(str(tmp_path))
    set_size(os.path.join(root, "route", "opt2_1", "messages.csv"), "local_map", 9_000_000)
    assert verdict(root)[0] == 0


def test_an_option_1_route_run_at_2_m_is_invalid(tmp_path):
    root = build(str(tmp_path))
    d = os.path.join(root, "route", "opt1_1")
    with open(os.path.join(d, "run.json")) as f:
        info = json.load(f)
    info["values"]["map_cloud_voxel"] = 2.0
    write_json(os.path.join(d, "run.json"), info)
    code, out = verdict(root)
    assert code == 3 and "map_cloud_voxel" in out, out


@pytest.mark.parametrize("where", [("node_static", "opt1_2", "config", "r2", "config_ros.json"),
                                   ("yard", "B_3", "config", "config_ros.json")])
@pytest.mark.parametrize("voxel", [2.0, None, "missing"])
def test_a_node_or_yard_option_1_config_not_at_3_m_is_invalid(tmp_path, where, voxel):
    root = build(str(tmp_path))
    path = os.path.join(root, *where)
    if voxel == "missing":
        os.remove(path)
    else:
        config_ros(path, voxel)
    code, out = verdict(root)
    assert code == 3 and "INVALID" in out, out


@pytest.mark.parametrize("extra", [0, 2])
def test_a_yard_b_run_without_exactly_one_map_message_is_invalid(tmp_path, extra):
    root = build(str(tmp_path))
    path = os.path.join(root, *YARD_B)
    messages(path, None, [(10, 120)])
    with open(path) as f:
        rows = list(csv.reader(f))
    if extra:  # two ~/map messages: copy the map row of another B viewer twice
        with open(os.path.join(root, "yard", "B_2", "view", "messages.csv")) as f:
            other = [r for r in csv.reader(f) if r[1].endswith("/map")]
        rows += other * extra
    write_csv(path, rows[0], rows[1:])
    code, out = verdict(root)
    assert code == 3 and f"{extra} ~/map messages in a B run" in out, out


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
        route_run(d, "opt1", "M", 1300, OPT1_MAP, [(OPT1_LOCAL, 1_000_000)])
        with open(os.path.join(d, "run.json")) as f:
            write_json(os.path.join(d, "run.json"), dict(json.load(f), arm="today"))
    else:
        route_run(d, "opt1", "fallback", 1300, OPT1_MAP, [(OPT1_LOCAL, 1_000_000)])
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


@pytest.mark.parametrize("qos", [{"profile": "sensor_data"}, dict(QOS_R, depth=1), dict(QOS_R, reliability="best_effort")])
def test_a_yard_run_without_reliable_clouds_is_invalid(tmp_path, qos):
    root = build(str(tmp_path))
    yard(os.path.join(root, "yard", "A_1"), qos=qos)
    assert verdict(root)[0] == 3
    yard(os.path.join(root, "yard", "A_1"))
    assert verdict(root)[0] == 0
    write_json(os.path.join(root, "yard", "A_1", "config", "arm_ref.json"), {"arm": "S", "map_max_submaps": 5, "points_qos": QOS_R})
    assert verdict(root)[0] == 3
    os.remove(os.path.join(root, "yard", "A_1", "config", "arm_ref.json"))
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


def test_a_real_false_run_with_no_message_is_valid(tmp_path):
    # Arm false publishes nothing: messages.csv and builds.csv are the bare headers the harness writes, and that is a valid run
    root = build(str(tmp_path))
    for i in (1, 2, 3):
        d = os.path.join(root, "route", f"false_{i}")
        with open(os.path.join(d, "messages.csv"), "w") as f:
            f.write("recv_ns,topic,points,serialized_bytes\n")
        with open(os.path.join(d, "builds.csv"), "w") as f:
            f.write("query_start_ns,publish_start_ns,publish_end_ns,points,data_bytes\n")
    code, out = verdict(root)
    assert code == 0, out


def test_a_messages_file_without_its_header_is_invalid(tmp_path):
    root = build(str(tmp_path))
    open(os.path.join(root, "route", "false_1", "messages.csv"), "w").close()
    assert verdict(root)[0] == 3


@pytest.mark.parametrize("lost", ["map", "map_points", "local", "extra_local", "build_rows", "map_when_off", "local_when_off"])
def test_a_lost_or_extra_message_is_invalid(tmp_path, lost):
    root = build(str(tmp_path))
    d = os.path.join(root, "route", "opt1_2")
    local = [(OPT1_LOCAL, 1_000_000), (1, 12), (1, 12)]
    if lost == "map":  # the viewer missed the latched ~/map
        route_run(d, "opt1", "M", 1300, OPT1_MAP, local)
        messages(os.path.join(d, "messages.csv"), None, local)
    elif lost == "map_points":  # a ~/map message of another size than the published one
        route_run(d, "opt1", "M", 1300, OPT1_MAP, local, published_map_points=OPT1_MAP + 1)
    elif lost == "local":  # one of three local clouds was overwritten before it arrived
        route_run(d, "opt1", "M", 1300, OPT1_MAP, local)
        messages(os.path.join(d, "messages.csv"), OPT1_MAP, local[1:])
    elif lost == "extra_local":
        route_run(d, "opt1", "M", 1300, OPT1_MAP, local)
        messages(os.path.join(d, "messages.csv"), OPT1_MAP, local + [(1, 12)])
    elif lost == "build_rows":  # build_count and builds.csv disagree
        route_run(d, "opt1", "M", 1300, OPT1_MAP, local, build_count=4)
    elif lost == "map_when_off":
        d = os.path.join(root, "route", "opt2_1")
        route_run(d, "opt2", "M", 1010, None, [(5000, 60_000)])
        messages(os.path.join(d, "messages.csv"), 7, [(5000, 60_000)])
    else:
        d = os.path.join(root, "route", "false_3")
        route_run(d, "false", "M", 1000)
        messages(os.path.join(d, "messages.csv"), None, [(5, 60)])
    code, out = verdict(root)
    assert code == 3 and "INVALID" in out, out


def test_a_lost_map_does_not_bias_line_1_to_a_pass(tmp_path):
    # Without ~/map the held max of opt1 would drop below 25 %; the run is invalid, not a pass
    root = build(str(tmp_path), held=OPT1_LOCAL + 1)
    assert verdict(root)[0] == 1
    d = os.path.join(root, "route", "opt1_1")
    messages(os.path.join(d, "messages.csv"), None, [(OPT1_LOCAL + 1, 1_000_000)] + [(1, 12)] * 19)
    assert verdict(root)[0] == 3


@pytest.mark.parametrize("what", ["publish_map", "map_cloud_voxel", "publish_local_map", "duration_s", "stand_s", "pose_count"])
def test_route_settings_and_length_must_be_those_of_the_arm(tmp_path, what):
    root = build(str(tmp_path))
    d = os.path.join(root, "route", "today_3")
    values = dict(SETTINGS["today"])
    route = {"duration_s": 460, "stand_s": 60}
    extra = {}
    if what in values:
        values[what] = {"publish_map": 0, "map_cloud_voxel": 2.0, "publish_local_map": 1}[what]
    elif what == "pose_count":
        extra["pose_count"] = 4600
    else:
        route[what] -= 10
    route_run(d, "today", "M", 1300, TODAY_POINTS, values=values, route=route, **extra)
    code, out = verdict(root)
    assert code == 3 and "INVALID" in out, out


def test_a_yard_cell_that_is_not_its_arm_is_invalid(tmp_path):
    root = build(str(tmp_path))
    yard(os.path.join(root, "yard", "A_2"), cell="B")
    code, out = verdict(root)
    assert code == 3 and "cell" in out, out


def test_a_b_run_without_a_local_map_message_is_invalid(tmp_path):
    root = build(str(tmp_path))
    messages(os.path.join(root, "yard", "B_3", "view", "messages.csv"), 10, [])
    code, out = verdict(root)
    assert code == 3 and "no ~/local_map message" in out, out


def test_held_is_the_map_plus_the_largest_local_cloud_whatever_the_order(tmp_path):
    # Two local clouds before the map: newest-map + newest-local would see 300 000 + 1; the stricter reading holds the largest
    root = build(str(tmp_path))
    d = os.path.join(root, "route", "opt1_2")
    route_run(d, "opt1", "M", 1300, OPT1_MAP, [(OPT1_LOCAL + 1, 1_000_000), (1, 12)], published_map_points=OPT1_MAP)
    write_csv(os.path.join(d, "messages.csv"), ["recv_ns", "topic", "points", "serialized_bytes"],
              [[1, "/glim_localization/local_map", OPT1_LOCAL + 1, 1_000_000], [2, "/glim_localization/local_map", 1, 12],
               [3, "/glim_localization/map", OPT1_MAP, OPT1_MAP * 12]])
    host_check(d)
    code, out = verdict(root)
    assert code == 1 and "line 1: FAIL" in out and "1000001 points" in out, out


@pytest.mark.parametrize("arm,maps", [("today", 0), ("today", 2), ("opt1", 0), ("opt1", 2), ("false", 1)])
def test_node_static_needs_exactly_one_map_message_at_its_viewer(tmp_path, arm, maps):
    root = build(str(tmp_path))
    path = os.path.join(root, "node_static", f"{arm}_2", "view", "messages.csv")
    write_csv(path, ["recv_ns", "topic", "points", "serialized_bytes"], [[k, "/glim_localization/map", 10, 120] for k in range(maps)])
    code, out = verdict(root)
    assert code == 3 and "~/map messages" in out, out


def test_node_static_without_its_viewer_output_is_invalid(tmp_path):
    root = build(str(tmp_path))
    os.remove(os.path.join(root, "node_static", "today_1", "view", "messages.csv"))
    assert verdict(root)[0] == 3


@pytest.mark.parametrize("kind,name,ok,run_exit", [("route", "opt1_1", False, 0), ("node_static", "today_3", True, 1),
                                                    ("yard", "B_2", False, 0), ("route", "today_1", None, None)])
def test_a_run_the_host_driver_did_not_pass_is_invalid(tmp_path, kind, name, ok, run_exit):
    root = build(str(tmp_path))
    d = os.path.join(root, kind, name)
    if ok is None:
        os.remove(os.path.join(d, "host_check.json"))
    else:
        host_check(d, ok, run_exit)
    assert verdict(root)[0] == 3
