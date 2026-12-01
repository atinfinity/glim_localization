"""Tests of the node judge of sim/scripts/rss_sampler.py (issue 146, `judge-node`) and of sim/scripts/diag_log.py and
scripts/sim_node_memory.sh: the validity gate per block (every limit at both sides), the hour rule on a series in data
time, and that a broken run is "invalid" with a reason, never a crash and never "bounded". Synthetic runs, no ROS."""
import json
import os
import subprocess
import sys

import pytest

REPO = os.path.join(os.path.dirname(__file__), "..", "..")
SCRIPT = os.path.join(REPO, "sim", "scripts", "rss_sampler.py")
sys.path.insert(0, os.path.join(REPO, "sim", "scripts"))
import diag_log  # noqa: E402
import rss_sampler as rs  # noqa: E402

ORIGIN = 7_000_000_000  # receive time of the first cloud [ns, monotonic]
GOOD_ATE = (0.02, 0.2)


def make_run(seconds=3600, hz=2, rss=lambda t: 900.0, latency_ms=lambda k: 20.0, has_pose=lambda k: True, rss_from=-5,
             lost_at=(), received_every=1, skip_clouds=lambda t: False):
    """A node run: a cloud every 1/hz s from the origin, a pose after latency_ms, RSS (MiB) at 1 Hz from rss_from,
    diagnostics at 1 Hz. Returns (run, diag) as the readers give them."""
    clouds, poses = [], []
    for k in range(int(seconds * hz)):
        t = k / hz
        if skip_clouds(t):
            continue
        recv = ORIGIN + int(t * 1e9)
        clouds.append((1_000_000_000 + k * 10_000_000, recv))
        if has_pose(k):
            poses.append((1_000_000_000 + k * 10_000_000, recv + int(latency_ms(k) * 1e6)))
    rss_series = [(ORIGIN + int(t * 1e9), int(rss(t) * 1024)) for t in range(int(rss_from), int(seconds) + 1)]
    diag = [{"recv_ns": ORIGIN + int((t + 0.5) * 1e9), "state": "LOST" if t in lost_at else "TRACKING",
             "received": int((t + 1) * hz), "missing_by_stamp": 0} for t in range(0, int(seconds), received_every)]
    return {"rss": rss_series, "clouds": clouds, "poses": poses, "node_exited": False}, diag


def judge(run_diag, ate=GOOD_ATE, mode="hour", rate=1.0):
    return rs.judge_node(run_diag[0], run_diag[1], ate, mode, rate)


def pilot_run(**kw):
    return make_run(seconds=300, **kw)


# --- the rule and the gate on a valid run ------------------------------------------------------------------------

def test_a_flat_valid_hour_is_bounded_and_every_block_is_reported():
    result = judge(make_run())
    assert result["outcome"] == "bounded" and result["reasons"] == []
    assert [b["scans"] for b in result["blocks"]] == [1200] * 6
    assert [b["received_in_block"] for b in result["blocks"]] == [1200] * 6 and result["blocks"][0]["lost_states"] == 0
    assert result["hour"]["block_max_mib"] == pytest.approx([900.0] * 6)


def test_a_valid_run_that_grows_is_grows_by_the_unchanged_hour_rule():
    result = judge(make_run(rss=lambda t: 900.0 + 0.06 * t))  # +216 MiB in 3600 s: last block max 24 % above the first
    assert result["outcome"] == "grows" and result["reasons"] == []
    assert result["hour"]["steps_up"] == 5 and result["hour"]["last_over_first"] > 0.10
    # a rise of 10 % or less is bounded, as in judge_hour: the node judge adds no limit of its own
    assert judge(make_run(rss=lambda t: 900.0 + 0.015 * t))["outcome"] == "bounded"


def test_the_series_starts_at_the_first_cloud_and_the_memory_before_it_is_not_in_a_block():
    run, diag = make_run(rss=lambda t: 1500.0 if t < 0 else 900.0, rss_from=-30)  # 90 MiB-style start-up peak before the first cloud
    assert judge((run, diag))["hour"]["block_max_mib"][0] == pytest.approx(900.0)


def test_a_slower_player_moves_the_data_time_with_the_rate():
    run, diag = make_run(seconds=600, hz=2)
    # rate 0.5: 600 wall s are 300 data s, one pilot block; at rate 1.0 the first 300 wall s are the block
    result = judge((run, diag), mode="pilot", rate=0.5)
    assert result["outcome"] == "pilot_pass" and result["blocks"][0]["scans"] == 1200
    assert judge((run, diag), mode="pilot")["blocks"][0]["scans"] == 600


# --- the validity gate, every limit at both sides ------------------------------------------------------------------

def test_95_percent_of_the_scans_with_a_pose_pass_and_one_scan_less_is_invalid():
    first_block = 1200  # scans per block at 2 Hz and 600 s, block 3 is tested
    def with_missing(n):
        dropped = {3 * first_block + 7 * i for i in range(n)}
        return make_run(has_pose=lambda k: k not in dropped)
    assert judge(with_missing(60))["outcome"] == "bounded"            # 1140 of 1200 = 95 %
    result = judge(with_missing(61))
    assert result["outcome"] == "invalid" and result["blocks"][3]["scans_with_pose"] == 1139
    assert result["reasons"] == ["block 3: 1139 of 1200 scans have a pose (below 95 %)"]


def test_the_p95_latency_must_be_below_100_ms():
    assert judge(make_run(latency_ms=lambda k: 99.9))["outcome"] == "bounded"
    result = judge(make_run(latency_ms=lambda k: 100.0))
    assert result["outcome"] == "invalid" and "latency p95 100.0 ms is not below 100 ms" in result["reasons"][0]
    # one block with a backlog: 6 % of its scans slow, the p95 falls in the slow part
    slow = {k for k in range(2400, 3600) if k % 16 == 0}  # 75 of 1200 = 6.25 %
    result = judge(make_run(latency_ms=lambda k: 400.0 if k in slow else 20.0))
    assert result["outcome"] == "invalid" and result["reasons"][0].startswith("block 2:")
    few = {k for k in range(2400, 3600) if k % 25 == 0}  # 48 of 1200 = 4 %: the p95 stays at 20 ms
    assert judge(make_run(latency_ms=lambda k: 400.0 if k in few else 20.0))["outcome"] == "bounded"


def test_one_lost_status_in_one_block_is_invalid_and_names_the_block():
    result = judge(make_run(lost_at={1500}))
    assert result["outcome"] == "invalid" and result["reasons"] == ["block 2: the status was LOST 1 times"]


def test_ate_limits_are_0_1_m_and_1_deg_inclusive():
    run = make_run()
    assert judge(run, ate=(0.1, 1.0))["outcome"] == "bounded"
    assert "ATE max" in judge(run, ate=(0.1001, 1.0))["reasons"][0]
    assert "ATE max" in judge(run, ate=(0.1, 1.0001))["reasons"][0]


def test_a_node_that_exited_is_invalid_even_with_a_flat_series():
    run, diag = make_run()
    run["node_exited"] = True
    result = judge((run, diag))
    assert result["outcome"] == "invalid" and result["reasons"] == ["the node exited during the run"]


def test_the_run_must_reach_the_last_10_seconds_of_the_hour():
    assert judge(make_run(seconds=3591, hz=1))["outcome"] == "bounded"  # the last cloud at 3590 s
    result = judge(make_run(seconds=3590, hz=1))                         # the last cloud at 3589 s
    assert result["outcome"] == "invalid" and result["reasons"][0].startswith("short run")
    assert judge(make_run(seconds=1000))["outcome"] == "invalid"


def test_the_last_rss_second_must_reach_the_last_10_seconds_too():
    run, diag = make_run()
    ends_at = lambda t: ({**run, "rss": [(ns, kb) for ns, kb in run["rss"] if ns <= ORIGIN + t * 1_000_000_000]}, diag)
    assert judge(ends_at(3590))["outcome"] == "bounded"
    result = judge(ends_at(3589))
    assert result["outcome"] == "invalid" and "last RSS sample at 3589 s" in result["reasons"][0]
    assert judge(make_run(seconds=291, hz=1), mode="pilot")["outcome"] == "pilot_pass"
    assert judge(make_run(seconds=290, hz=1), mode="pilot")["outcome"] == "invalid"


def test_an_empty_block_of_scans_or_of_rss_is_invalid_and_not_a_crash():
    no_scans = judge(make_run(skip_clouds=lambda t: 1800 <= t < 2400))
    assert no_scans["outcome"] == "invalid" and "block 3: no scan" in no_scans["reasons"]
    run, diag = make_run()
    run["rss"] = [(ns, kb) for ns, kb in run["rss"] if not 1200e9 <= ns - ORIGIN < 1800e9]
    no_rss = judge((run, diag))
    assert no_rss["outcome"] == "invalid" and "block 2: no RSS sample" in no_rss["reasons"]


def test_missing_diagnostics_or_a_missing_received_count_is_invalid_not_bounded():
    run, _ = make_run()
    assert judge((run, []))["outcome"] == "invalid"
    only_states = [{"recv_ns": ORIGIN + int((t + 0.5) * 1e9), "state": "TRACKING"} for t in range(3600)]
    result = judge((run, only_states))
    assert result["outcome"] == "invalid" and "block 0: no received count in the diagnostics" in result["reasons"]
    only_counts = [{"recv_ns": ORIGIN + int((t + 0.5) * 1e9), "received": t} for t in range(3600)]
    assert "block 0: no status in the diagnostics" in judge((run, only_counts))["reasons"]


def test_missing_diagnostics_in_one_block_only_is_invalid():
    run, diag = make_run()
    diag = [e for e in diag if not 3000e9 <= e["recv_ns"] - ORIGIN < 3600e9]
    result = judge((run, diag))
    assert result["outcome"] == "invalid" and "block 5: no status in the diagnostics" in result["reasons"]


# --- files: missing columns and files never crash ------------------------------------------------------------------

def write_run(tmp_path, run, diag, ate=GOOD_ATE):
    d = tmp_path / "run"
    d.mkdir(exist_ok=True)
    (d / "resources.json").write_text(json.dumps({"rss_kb": run["rss"], **({"node_exited": True} if run["node_exited"] else {})}))
    (d / "clouds.csv").write_text("stamp_ns,recv_ns\n" + "".join(f"{s},{r}\n" for s, r in run["clouds"]))
    (d / "poses.csv").write_text("stamp_ns,recv_ns,x\n" + "".join(f"{s},{r},0\n" for s, r in run["poses"]))
    (tmp_path / "diag.jsonl").write_text("".join(json.dumps(e) + "\n" for e in diag))
    (tmp_path / "eval.json").write_text(json.dumps({"errors": {"ate_trans_m": {"max": ate[0]}, "ate_rot_deg": {"max": ate[1]}}}))
    return d


def cli(tmp_path, *extra):
    done = subprocess.run([sys.executable, SCRIPT, "judge-node", "--run", str(tmp_path / "run"), "--diag", str(tmp_path / "diag.jsonl"),
                           "--eval", str(tmp_path / "eval.json"), "--out", str(tmp_path / "out.json"), *extra], capture_output=True, text=True)
    return done, json.loads(done.stdout)


def test_the_cli_exit_codes_are_0_for_bounded_1_for_grows_3_for_invalid(tmp_path):
    run, diag = make_run(hz=1)
    write_run(tmp_path, run, diag)
    done, result = cli(tmp_path)
    assert done.returncode == 0 and result["outcome"] == "bounded" and json.load(open(tmp_path / "out.json")) == result
    write_run(tmp_path, *make_run(hz=1, rss=lambda t: 900.0 + 0.06 * t))
    assert cli(tmp_path)[0].returncode == 1
    write_run(tmp_path, *make_run(hz=1), ate=(0.2, 0.1))
    done, result = cli(tmp_path)
    assert done.returncode == 3 and result["outcome"] == "invalid"
    write_run(tmp_path, *pilot_run(hz=1))
    done, result = cli(tmp_path, "--mode", "pilot")
    assert done.returncode == 0 and result["outcome"] == "pilot_pass"


@pytest.mark.parametrize("damage, reason", [
    (lambda d: (d / "poses.csv").write_text("stamp_ns,x\n1,2\n"), "poses.csv has no column recv_ns"),
    (lambda d: (d / "clouds.csv").write_text("stamp_ns,recv_ns\n1,abc\n"), "clouds.csv has a row that is not numbers"),
    (lambda d: (d / "clouds.csv").unlink(), "cannot read clouds.csv"),
    (lambda d: (d / "resources.json").unlink(), "resources.json is missing"),
    (lambda d: (d / "resources.json").write_text('{"pid": 1}'), "resources.json has no usable rss_kb series"),
    (lambda d: (d / "resources.json").write_text("not json"), "resources.json has no usable rss_kb series"),
    (lambda d: (d.parent / "diag.jsonl").unlink(), "the diagnostics log is missing"),
    (lambda d: (d.parent / "diag.jsonl").write_text("[1]\n"), "the diagnostics log has a line that is not an entry"),
    (lambda d: (d.parent / "eval.json").write_text("{}"), "eval.json has no ATE maxima"),
    (lambda d: (d.parent / "eval.json").unlink(), "eval.json is missing"),
])
def test_a_missing_file_or_column_is_invalid_with_the_reason_and_exit_3(tmp_path, damage, reason):
    d = write_run(tmp_path, *make_run(hz=1))
    damage(d)
    done, result = cli(tmp_path)
    assert done.returncode == 3 and result["outcome"] == "invalid" and result["reasons"][0].startswith(reason) and len(result["reasons"]) == 1 and "Traceback" not in done.stderr


def test_a_run_without_clouds_is_invalid(tmp_path):
    run, diag = make_run(hz=1)
    run["clouds"] = []
    assert judge((run, diag))["reasons"] == ["the run has no clouds"]


def test_a_non_positive_rate_is_refused(tmp_path):
    write_run(tmp_path, *make_run(hz=1))
    assert subprocess.run([sys.executable, SCRIPT, "judge-node", "--run", str(tmp_path / "run"), "--diag", str(tmp_path / "diag.jsonl"),
                           "--eval", str(tmp_path / "eval.json"), "--rate", "0"], capture_output=True).returncode == 2


def test_the_older_modes_still_parse(tmp_path):
    assert subprocess.run([sys.executable, SCRIPT, "run", "--out", str(tmp_path / "s.csv"), "--interval", "0.1", "--", sys.executable, "-c", "pass"]).returncode == 0


# --- pairing of poses with scans and the diagnostics line ---------------------------------------------------------------

def test_a_pose_belongs_to_the_cloud_of_the_nearest_stamp_within_1_ms_and_the_first_pose_counts():
    clouds = [(1_000_000_000, 10), (1_100_000_000, 20)]
    poses = [(1_000_900_000, 15), (1_000_000_000, 99), (1_101_000_001, 30), (1_100_000_000, 40)]
    paired = rs.pose_receive_times(clouds, poses)
    assert paired == [(1_000_000_000, 10, 15), (1_100_000_000, 20, 40)]  # 0.9 ms counts, the second pose of the cloud and 1.000001 ms do not


def test_the_diag_line_has_the_state_and_the_counts_and_nothing_for_other_entries():
    assert diag_log.entry_from_status({"state": "TRACKING", "num_tiles": "3"}, 5) == {"recv_ns": 5, "state": "TRACKING"}
    assert diag_log.entry_from_status({"received": "10", "missing_by_stamp": "2"}, 5) == {"recv_ns": 5, "received": 10, "missing_by_stamp": 2}
    assert diag_log.entry_from_status({"received": "x"}, 5) is None and diag_log.entry_from_status({}, 5) is None


# --- gaps of the series, the final diagnostics entry, a restart, a bad ATE (review of f163f38) ----------------------------------

def without_rss(run_diag, lo, hi):
    """The run without the RSS samples with lo < t < hi (data seconds)."""
    run, diag = run_diag
    return {**run, "rss": [(ns, kb) for ns, kb in run["rss"] if not lo < (ns - ORIGIN) / 1e9 < hi]}, diag


def test_an_rss_gap_of_10_s_in_a_block_passes_and_more_is_invalid_also_at_the_block_edges():
    assert judge(without_rss(make_run(), 1000, 1010))["outcome"] == "bounded"     # samples at 1000 and 1010: 10 s
    result = judge(without_rss(make_run(), 1000, 1011))                            # 11 s
    assert result["outcome"] == "invalid" and "gap of 11.0 s between RSS samples" in result["reasons"][0]
    assert judge(without_rss(make_run(), 1200, 1211))["outcome"] == "invalid"     # across the block edge at 1200: counts in both blocks
    assert judge(without_rss(make_run(), -1, 9))["outcome"] == "bounded"          # block 0 starts at the first cloud: 0 to 10
    assert judge(without_rss(make_run(), -1, 11))["outcome"] == "invalid"         # the first sample 11 s after the start of block 0


def test_one_rss_sample_per_block_cannot_hide_a_leak():
    run, diag = make_run(rss=lambda t: 900.0 + 0.5 * t)
    thin = {**run, "rss": [(ns, kb) for ns, kb in run["rss"] if not 3001 <= (ns - ORIGIN) / 1e9 < 3590]}
    assert judge((run, diag))["outcome"] == "grows"
    assert judge((thin, diag))["outcome"] == "invalid"


def test_a_diagnostics_log_that_ends_early_is_invalid_even_without_a_lost():
    run, diag = make_run(lost_at=set(range(3002, 3599)))
    short = [e for e in diag if (e["recv_ns"] - ORIGIN) / 1e9 < 3001]       # the logger died at 3001 s, before the LOST
    result = judge((run, short))
    assert result["outcome"] == "invalid" and any("between diagnostics entries" in r for r in result["reasons"])
    assert judge((run, diag))["outcome"] == "invalid"                       # with the LOST in the log: invalid for that


def test_a_run_of_the_clouds_with_a_gap_in_a_block_is_invalid_at_10_s_and_not_at_9():
    def cut(lo, hi):
        run, diag = make_run(hz=1)
        gone = {s for s, r in run["clouds"] if lo < (r - ORIGIN) / 1e9 < hi}
        return {**run, "clouds": [c for c in run["clouds"] if c[0] not in gone], "poses": [p for p in run["poses"] if p[0] not in gone]}, diag
    assert judge(cut(1800, 1810))["outcome"] == "bounded"  # a 10 s gap (clouds at 1800 and 1810)
    result = judge(cut(1800, 1811))
    assert result["outcome"] == "invalid" and any("between clouds" in r for r in result["reasons"])


def test_a_received_count_that_goes_backwards_is_invalid():
    run, diag = make_run()
    for e in diag:
        if e["recv_ns"] > ORIGIN + 2000e9:
            e["received"] -= 3990                               # the node restarted and counts from zero
    result = judge((run, diag))
    assert result["outcome"] == "invalid" and any("goes backwards" in r for r in result["reasons"])


@pytest.mark.parametrize("ate", [(float("nan"), 0.1), (0.01, float("nan")), (float("inf"), 0.1)])
def test_an_ate_that_is_not_a_number_is_invalid(ate):
    result = judge(make_run(), ate=ate)
    assert result["outcome"] == "invalid" and any("not a finite number" in r for r in result["reasons"])


def test_the_last_block_and_the_totals_take_the_final_diagnostics_entry():
    run, diag = make_run()
    diag.append({"recv_ns": ORIGIN + int(3599.9e9), "received": 7200, "missing_by_stamp": 4})   # the last entry of the log, at the end of block 5
    diag.append({"recv_ns": ORIGIN + int(3600.4e9), "received": 7203, "missing_by_stamp": 5})   # after the end of the last block
    result = judge((run, diag))
    assert result["received_total"] == 7203 and result["missing_by_stamp_total"] == 5
    assert result["blocks"][-1]["received_total"] == 7203 and result["blocks"][-1]["missing_by_stamp_total"] == 5
    assert sum(b["received_in_block"] for b in result["blocks"]) == 7203
