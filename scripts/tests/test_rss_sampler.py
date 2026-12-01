"""Tests of sim/scripts/rss_sampler.py (issue 80): the sampler measures the started process itself, the sample times
become data times, and the rule "bounded" decides as written in its docstring. No simulator."""
import csv
import json
import os
import subprocess
import sys

import pytest

REPO = os.path.join(os.path.dirname(__file__), "..", "..")
SCRIPT = os.path.join(REPO, "sim", "scripts", "rss_sampler.py")
sys.path.insert(0, os.path.join(REPO, "sim", "scripts"))
import rss_sampler as rs  # noqa: E402

MIB = 1024  # KiB


def series(f, seconds=600):
    """Per-second series [(s, KiB)] from f(second) in MiB."""
    return [(s, f(s) * MIB) for s in range(seconds)]


# --- the sampler -------------------------------------------------------------------------------------------------

def test_it_samples_the_started_process_itself_and_passes_the_exit_code(tmp_path):
    pid_file = tmp_path / "pid"
    child = (f"import os, time; open({str(pid_file)!r}, 'w').write(str(os.getpid())); "
             "x = bytearray(200 * 1024 * 1024); x[::4096] = b'a' * len(x[::4096]); time.sleep(1.5); raise SystemExit(3)")
    out = tmp_path / "s.csv"
    done = subprocess.run([sys.executable, SCRIPT, "run", "--out", str(out), "--interval", "0.1", "--", sys.executable, "-c", child])
    assert done.returncode == 3
    info = json.load(open(str(out) + ".json"))
    assert info["pid"] == int(pid_file.read_text()) and info["exit_code"] == 3 and info["interval_s"] == 0.1
    rows = list(csv.DictReader(open(out)))
    assert list(rows[0]) == list(rs.FIELDS) and len(rows) == info["samples"] >= 5
    assert max(int(r["vm_rss_kib"]) for r in rows) > 190 * MIB  # the 200 MiB of the child, not of the sampler (about 10 MiB)
    assert [float(r["wall_s"]) for r in rows] == sorted(float(r["wall_s"]) for r in rows)


@pytest.mark.skipif(not os.path.exists("/proc/self/status"), reason="VmHWM needs /proc")
def test_the_rss_column_is_the_current_size_not_the_peak(tmp_path):
    child = ("import time; x = bytearray(200 * 1024 * 1024); x[::4096] = b'a' * len(x[::4096]); time.sleep(0.8); "
             "del x; time.sleep(1.5)")
    out = tmp_path / "s.csv"
    subprocess.run([sys.executable, SCRIPT, "run", "--out", str(out), "--interval", "0.1", "--", sys.executable, "-c", child], check=True)
    rows = list(csv.DictReader(open(out)))
    assert int(rows[-1]["vm_hwm_kib"]) > 190 * MIB                              # the peak is kept in its own column
    assert max(int(r["vm_rss_kib"]) for r in rows) > 190 * MIB
    assert int(rows[-1]["vm_rss_kib"]) < 0.5 * int(rows[-1]["vm_hwm_kib"])      # RSS fell after the free; HWM did not


@pytest.mark.skipif(not os.path.exists("/proc/self/status"), reason="needs /proc")
def test_a_process_that_has_exited_but_is_not_reaped_gives_no_reading_instead_of_failing():
    import time
    child = subprocess.Popen(["true"])
    time.sleep(0.5)  # a zombie: /proc/<pid>/status is there but has no VmRSS
    try:
        assert rs.read_process(child.pid) is None
    finally:
        child.wait()


def test_a_missing_command_or_interval_is_refused(tmp_path):
    for argv in (["run", "--out", str(tmp_path / "x")], ["run", "--out", str(tmp_path / "x"), "--interval", "0", "--", "true"]):
        assert subprocess.run([sys.executable, SCRIPT] + argv, capture_output=True).returncode == 2


# --- data time -----------------------------------------------------------------------------------------------------

def frames(n=100, work=0.02, stamp=0.1):
    return [(i * stamp, work) for i in range(n)]


def test_samples_are_placed_at_the_frame_being_processed_and_the_time_before_the_first_frame_is_dropped():
    fr = frames()  # 2 s of work for 10 s of data
    wall_total = 3.0  # one second outside the frames: w0 = 1.0
    samples = [(0.5, 10), (1.01, 11), (2.015, 12), (2.99, 13)]  # none on a frame boundary (the sums differ by version)
    series_, w0 = rs.to_data_time(samples, fr, wall_total)
    assert w0 == pytest.approx(1.0)
    assert [round(t, 1) for t, _ in series_] == [0.0, 5.0, 9.9] and [v for _, v in series_] == [11, 12, 13]  # the 0.5 s one is dropped


def test_a_stalled_frame_holds_the_data_time():
    fr = [(i * 0.1, 0.01) for i in range(10)]
    fr[3] = (0.3, 1.0)
    series_, _ = rs.to_data_time([(0.2, 1), (0.9, 2), (1.035, 3)], fr, wall_total=sum(t for _, t in fr))
    assert [round(t, 1) for t, _ in series_] == [0.3, 0.3, 0.4]


def test_the_series_is_the_median_of_the_samples_of_each_data_second():
    series_ = [(0.1, 1), (0.5, 3), (0.9, 100), (1.0, 7), (1.9, 9), (3.2, 5)]
    assert rs.per_second(series_) == [(0, 3), (1, 8.0), (3, 5)]  # seconds without a sample are absent


# --- the rule ----------------------------------------------------------------------------------------------------

def test_a_flat_series_and_a_plateau_before_120_s_are_bounded():
    assert rs.judge_series(series(lambda s: 800))["outcome"] == "bounded"
    result = rs.judge_series(series(lambda s: 300 + min(s, 60) * 5))  # 300 -> 600 MiB by 60 s, then flat
    assert result["outcome"] == "bounded" and result["end_over_ref"] == pytest.approx(0.0)


def test_the_end_level_is_compared_with_the_level_at_120_s_with_a_10_percent_tolerance():
    def ramp(total):  # rises linearly from the 120 s level, in small steps (no 5 % step)
        return lambda s: 1000 + (total * max(0, s - 110) / 490 if s > 110 else 0)
    assert rs.judge_series(series(ramp(90)))["outcome"] == "bounded"   # +9 %
    grows = rs.judge_series(series(ramp(120)))                          # +12 %
    assert grows["outcome"] == "grows" and not grows["level_ok"] and grows["steps_ok"]
    assert grows["slope_mib_per_min_from_ref"] == pytest.approx(120 / 490 * 60, rel=0.1)
    shrink = rs.judge_series(series(lambda s: 1000 if s < 120 else 850))  # a fall of 15 % is also not "within 10 %"
    assert shrink["outcome"] == "grows" and not shrink["level_ok"]


def test_a_step_above_5_percent_in_the_last_300_s_is_not_bounded_but_one_before_is():
    def jump(at, size):
        return lambda s: 1000 + (size if s >= at else 0)
    late = rs.judge_series(series(jump(450, 60)))   # +6 % at 450 s: end within 10 %, the step is not
    assert late["outcome"] == "grows" and late["level_ok"] and not late["steps_ok"] and 450 <= late["largest_step_at_s"] <= 470
    assert rs.judge_series(series(jump(450, 40)))["outcome"] == "bounded"   # +4 %
    assert rs.judge_series(series(jump(250, 60)))["outcome"] == "bounded"   # before the last 300 s


def test_the_first_step_of_the_last_300_s_is_at_310_s_and_a_10_5_percent_rise_is_not_bounded():
    def jump(at, size):
        return lambda s: 1000 + (size if s >= at else 0)
    early = rs.judge_series(series(jump(302, 60)))  # +6 % in the window ending at 310 s: the first step that counts
    assert early["steps"] == 30 and early["largest_step_at_s"] == 310.0 and not early["steps_ok"]
    assert rs.judge_series(series(jump(285, 60)))["steps_ok"]  # the rise is in the level at 300 s already, no step after
    ramp = lambda s: 1000 + (105 * max(0, s - 110) / 490 if s > 110 else 0)
    r = rs.judge_series(series(ramp))
    assert 0.10 < r["end_over_ref"] < 0.11 and r["outcome"] == "grows" and not r["level_ok"] and r["steps_ok"]


def test_the_level_is_the_median_of_the_10_seconds_ending_at_the_time():
    ramp = [(s, 1000.0 * s) for s in range(600)]  # second s holds 1000 * s
    assert rs.level(ramp, 100) == 94500.0  # seconds 90..99, the median of their values
    assert rs.level(ramp, 10) == 4500.0 and rs.level(ramp, 600) == 594500.0


def test_a_short_series_has_no_verdict_and_the_levels_are_still_reported():
    result = rs.judge_series(series(lambda s: 500, seconds=60))
    assert result["outcome"] == "no_data"
    assert rs.level(series(lambda s: 500, seconds=60), 30) == 500 * MIB


def test_the_judge_reads_the_files_and_exits_1_for_growth(tmp_path):
    n = 6000
    with open(tmp_path / "frames.csv", "w", newline="") as handle:
        w = csv.writer(handle)
        w.writerow(["stamp_ns", "t_load_ms", "t_preprocess_ms", "t_odometry_ms"])
        for i in range(n):
            w.writerow([i * 100_000_000, 1, 5, 14])  # 20 ms of work per 0.1 s of data: 120 s of wall for 600 s
    for name, f in (("flat", lambda t: 800), ("leak", lambda t: 800 + t)):
        with open(tmp_path / f"{name}.csv", "w", newline="") as handle:
            w = csv.writer(handle)
            w.writerow(rs.FIELDS)
            for k in range(0, 1200):  # every 0.1 s of wall for 120 s
                wall = k * 0.1
                w.writerow([wall, int(f(wall * 5) * MIB), "", ""])
        json.dump({"wall_s": 120.0}, open(tmp_path / f"{name}.csv.json", "w"))
        done = subprocess.run([sys.executable, SCRIPT, "judge", "--samples", str(tmp_path / f"{name}.csv"), "--frames",
                               str(tmp_path / "frames.csv"), "--out", str(tmp_path / f"{name}.json")], capture_output=True, text=True)
        outcome = json.load(open(tmp_path / f"{name}.json"))
        assert outcome["outcome"] == ("bounded" if name == "flat" else "grows") and done.returncode == (0 if name == "flat" else 1), done.stdout
        assert outcome["data_s"] == pytest.approx(599.9) and outcome["w0_s"] == pytest.approx(0.0, abs=1e-6)


# --- the second rule (3600 s, blocks of 10 min) ------------------------------------------------------------------

def hour(blocks_mib, seconds=3600, spike=None):
    """A per-second series in which block b holds blocks_mib[b] at its middle second and 100 MiB less elsewhere."""
    out = []
    for s in range(seconds):
        b = min(s // 600, 5)
        out.append((s, (blocks_mib[b] if s % 600 == 300 else blocks_mib[b] - 100) * MIB))
    return out


def test_hour_a_flat_run_and_a_rise_in_the_first_block_only_are_bounded():
    assert rs.judge_hour(hour([800] * 6))["outcome"] == "bounded"
    first_ten_minutes = rs.judge_hour(hour([700, 800, 800, 800, 800, 800]))   # +14 % but one step up
    assert first_ten_minutes["outcome"] == "bounded" and first_ten_minutes["steps_up"] == 1 and not first_ten_minutes["rise_ok"]


def test_hour_it_grows_with_more_than_10_percent_and_four_of_five_steps_up():
    grows = rs.judge_hour(hour([1000, 1030, 1030, 1060, 1090, 1120]))          # +12 %, four steps up (one equal)
    assert grows["outcome"] == "grows" and grows["steps_up"] == 4 and grows["steps"] == 5
    assert grows["block_max_mib"] == [1000, 1030, 1030, 1060, 1090, 1120]
    assert rs.judge_hour(hour([1000, 1040, 1040, 1080, 1080, 1120]))["outcome"] == "bounded"   # +12 %, only 3 steps up
    assert rs.judge_hour(hour([1000, 1020, 1040, 1060, 1080, 1095]))["outcome"] == "bounded"   # 5 steps up, +9.5 %
    assert rs.judge_hour(hour([1000, 1020, 1040, 1060, 1080, 1105]))["outcome"] == "grows"     # 5 steps up, +10.5 %
    assert rs.judge_hour(hour([1200, 1180, 1160, 1140, 1120, 1000]))["outcome"] == "bounded"   # a fall is not growth
    assert rs.judge_hour(hour([1200, 1000, 1010, 1020, 1030, 1040]))["outcome"] == "bounded"   # four steps up but 13 % below the first
    assert rs.judge_hour(hour([1000, 1020, 1040, 1060, 1150, 1080]))["outcome"] == "bounded"   # the last block decides, not the highest


def test_hour_a_block_is_600_data_seconds_and_its_value_is_the_maximum_not_a_median():
    flat = hour([800] * 6)
    flat[599] = (599, 1000 * MIB)                       # the last second of block 0
    assert rs.judge_hour(flat)["block_max_mib"][:2] == [1000, 800]
    flat = hour([800] * 6)
    flat[600] = (600, 1000 * MIB)                       # the first second of block 1
    assert rs.judge_hour(flat)["block_max_mib"][:2] == [800, 1000]
    assert rs.judge_hour(flat)["block_median_mib"][1] == 700  # the median is reported, the maximum decides


def test_hour_a_series_shorter_than_an_hour_has_no_verdict():
    assert rs.judge_hour(hour([800] * 6, seconds=3000))["outcome"] == "no_data"
    assert rs.judge_hour(hour([800] * 6, seconds=3500))["outcome"] == "no_data"  # the last block is there, but 100 s short
    assert rs.judge_hour([])["outcome"] == "no_data"
    assert rs.judge_hour(hour([800] * 6, seconds=3590 + 1))["outcome"] == "bounded"
    gap = [(s, v) for s, v in hour([800] * 6) if not 600 <= s < 1200]
    assert rs.judge_hour(gap)["outcome"] == "no_data"  # a block without a sample


def test_hour_the_judge_cli_uses_the_rule_asked_for_and_the_default_rule_is_unchanged(tmp_path):
    n = 36000
    with open(tmp_path / "frames.csv", "w", newline="") as handle:
        w = csv.writer(handle)
        w.writerow(["stamp_ns", "t_load_ms", "t_preprocess_ms", "t_odometry_ms"])
        for i in range(n):
            w.writerow([i * 100_000_000, 1, 5, 14])  # 20 ms of work per 0.1 s of data: 720 s of wall for 3600 s
    for name, f in (("flat", lambda t: 800), ("leak", lambda t: 800 + t / 2)):
        with open(tmp_path / f"{name}.csv", "w", newline="") as handle:
            w = csv.writer(handle)
            w.writerow(rs.FIELDS)
            for k in range(0, 7200):  # every 0.1 s of wall for 720 s
                wall = k * 0.1
                w.writerow([wall, int(f(wall * 5) * MIB), "", ""])
        json.dump({"wall_s": 720.0}, open(tmp_path / f"{name}.csv.json", "w"))
        for rule in ("hour", None):
            cmd = [sys.executable, SCRIPT, "judge", "--samples", str(tmp_path / f"{name}.csv"), "--frames",
                   str(tmp_path / "frames.csv"), "--out", str(tmp_path / f"{name}.json")] + (["--rule", rule] if rule else [])
            done = subprocess.run(cmd, capture_output=True, text=True)
            outcome = json.load(open(tmp_path / f"{name}.json"))
            assert outcome["outcome"] == ("bounded" if name == "flat" else "grows") and done.returncode == (0 if name == "flat" else 1), done.stdout
            assert ("block_max_mib" in outcome) == (rule == "hour") and ("end_over_ref" in outcome) == (rule is None)
