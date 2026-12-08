"""SIM_BENCH_STAGE_TRACE of sim_benchmark.sh: the traced and untraced runs of the rule of issue 272 in one session."""
import json
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(__file__))
from test_bench_maps import rec, session  # noqa: E402,F401  (fixtures)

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
    done, log, _ = session("t", "1", "walls", SIM_BENCH_STAGE_TRACE="alternate")
    assert done.returncode == 2 and log == [] and "SIM_BENCH_STAGE_TRACE" in done.stderr
