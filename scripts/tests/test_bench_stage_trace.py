"""SIM_BENCH_STAGE_TRACE of sim_benchmark.sh: the traced and untraced runs of the rule of issue 272 in one session."""
import json
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(__file__))
from test_bench_maps import HIGH, rec, session  # noqa: E402,F401  (fixtures)

TRACE = "-e SIM_BENCH_STAGE_TRACE=1 "


def runs(log):
    """(method, run, traced) of every bench_run.sh call, in order."""
    out = []
    for line in log:
        if "bench_run.sh" in line:
            method, k = line.split("bench_run.sh /ws/out/t ")[1].split()[:2]
            out.append((method, int(k), TRACE in line))
    return out


def test_alternate_traces_the_even_runs_of_every_glim_method(session):
    done, log, stubs = session("t", "4", SIM_BENCH_METHODS="glim,lidarloc", SIM_BENCH_GPU="1",
                               SIM_BENCH_STAGE_TRACE="alternate")
    assert done.returncode == 0, done.stderr
    assert runs(log) == [(m, k, k % 2 == 0 and m != "lidarloc") for k in (1, 2, 3, 4)
                         for m in ("glim", "lidarloc", "glim_gpu")]
    assert json.loads((stubs / "host.json").read_text())["stage_trace"] == "alternate"


def test_1_traces_every_glim_run(session):
    done, log, stubs = session("t", "2", SIM_BENCH_METHODS="glim,lidarloc", SIM_BENCH_STAGE_TRACE="1")
    assert done.returncode == 0, done.stderr
    assert runs(log) == [("glim", 1, True), ("lidarloc", 1, False), ("glim", 2, True), ("lidarloc", 2, False)]
    assert json.loads((stubs / "host.json").read_text())["stage_trace"] == "1"


@pytest.mark.parametrize("value", [None, "", "0"])
def test_off_passes_nothing_and_records_nothing(session, value):
    extra = {} if value is None else {"SIM_BENCH_STAGE_TRACE": value}
    done, log, stubs = session("t", "2", SIM_BENCH_METHODS="glim", **extra)
    assert done.returncode == 0, done.stderr
    assert not any("SIM_BENCH_STAGE_TRACE" in line for line in log)
    assert "stage_trace" not in json.loads((stubs / "host.json").read_text())


@pytest.mark.parametrize("value", ["yes", "2", "Alternate", "1 "])
def test_a_bad_value_exits_2_before_anything(session, value):
    done, log, _ = session("t", "1", SIM_BENCH_STAGE_TRACE=value)
    assert done.returncode == 2 and log == [] and "SIM_BENCH_STAGE_TRACE" in done.stderr


def test_not_with_maps(session):
    done, log, _ = session("t", "2", "walls", SIM_BENCH_STAGE_TRACE="alternate")
    assert done.returncode == 2 and log == [] and "not for maps or offsets" in done.stderr


def test_not_with_offsets(session):
    done, log, _ = session("t", "2", SIM_BENCH_INIT_OFFSETS="y_1", SIM_BENCH_STAGE_TRACE="1")
    assert done.returncode == 2 and log == [] and "not for maps or offsets" in done.stderr


@pytest.mark.parametrize("n", ["1", "3"])
def test_alternate_needs_an_even_number_of_runs(session, n):
    done, log, _ = session("t", n, SIM_BENCH_STAGE_TRACE="alternate")
    assert done.returncode == 2 and log == [] and "even number of runs" in done.stderr


def test_the_default_run_count_is_refused_with_alternate(session):
    done, log, _ = session("t", SIM_BENCH_STAGE_TRACE="alternate")
    assert done.returncode == 2 and log == []


def test_a_retried_run_keeps_its_parity(session, tmp_path):
    (tmp_path / "sstubs" / "loadavg").write_text(HIGH)
    # run 1 is put off for the load, run 2 runs, then run 1 once more at the end
    done, log, _ = session("t", "2", SIM_BENCH_METHODS="glim", SIM_BENCH_STAGE_TRACE="alternate",
                           SIM_BENCH_LOAD_WAIT="2", STUB_LOAD_FALL="3")
    assert done.returncode == 0, done.stderr
    assert runs(log) == [("glim", 2, True), ("glim", 1, False)]


def test_the_scan_loss_arms_are_traced_too(session):
    done, log, _ = session("t", "2", SIM_BENCH_METHODS="glim,glim_m2", SIM_BENCH_STAGE_TRACE="alternate")
    assert done.returncode == 0, done.stderr
    assert runs(log) == [("glim", 1, False), ("glim_m2", 1, False), ("glim", 2, True), ("glim_m2", 2, True)]
