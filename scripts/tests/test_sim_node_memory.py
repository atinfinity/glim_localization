"""scripts/sim_node_memory.sh: the plan (--print) and the argument checks; nothing is run."""
import os
import subprocess

import pytest

SHELL = os.path.join(os.path.dirname(__file__), "..", "sim_node_memory.sh")


def plan(*args, env=None):
    return subprocess.run(["bash", SHELL, "--print", *args], capture_output=True, text=True, env={**os.environ, **(env or {})})


def test_the_pilot_plan_cuts_300_s_of_a_stored_bag_and_never_touches_it():
    done = plan("pilot", "pilot300", "--source", "/stored/i80_loop600")
    assert done.returncode == 0
    assert "--max-seconds 300" in done.stdout and "mode=pilot" in done.stdout and "rate=1.0" in done.stdout
    assert "rm -rf" not in done.stdout and "/stored/i80_loop600" in done.stdout and "read only" in done.stdout


def test_the_hour_plan_records_the_1h_yard_and_deletes_only_its_own_raw_bag():
    done = plan("hour", "hour1")
    assert done.returncode == 0 and "SIM_WORLD=sim_eval_yard_loop_1h" in done.stdout and "SIM_DURATION=3600" in done.stdout
    assert "mode=hour" in done.stdout and "raw bag" in done.stdout and ".sim_eval_out" in done.stdout


@pytest.mark.parametrize("args", [[], ["pilot"], ["hour"], ["nope", "x"], ["pilot", "bad name"], ["pilot", "x"], ["hour", "../x"],
                                  ["pilot", "x", "--source", "/s", "--rate", "1"], ["hour", "x", "--rate", "2"],
                                  ["hour", "x", "--bogus"]])
def test_bad_arguments_exit_2_and_run_nothing(args):
    done = plan(*args)
    assert done.returncode == 2 and "usage" in done.stderr


def test_localize_can_stop_after_the_data_and_the_config_before_the_replay():
    text = open(os.path.join(os.path.dirname(SHELL), "..", "sim", "scripts", "localize.sh")).read()
    assert 0 < text.index('LOCALIZE_PREPARE_ONLY:-0}" != 1 ]] || exit 0') < text.index("glim_localization_replay\" --data")
    assert "LOCALIZE_PREPARE_ONLY=1" in open(SHELL).read()


# --- the review of f163f38: the environment, the order, the exit codes, the source, the disk -----------------------------------

TEXT = open(SHELL).read()


def test_the_node_runs_with_the_same_ros_environment_as_the_benchmark():
    bench = open(os.path.join(os.path.dirname(SHELL), "sim_benchmark.sh")).read()
    line = next(l for l in bench.splitlines() if l.startswith("local_ros="))
    assert line.split("#")[0].strip() in TEXT.replace("  # as scripts/sim_benchmark.sh", "")
    assert 'run "${local_ros[@]}"' in TEXT and "loc bash -c" in TEXT.split('run "${local_ros[@]}"')[1][:90]
    done = plan("pilot", "p", "--source", "/s")
    assert "-e ROS_DOMAIN_ID=42 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST" in done.stdout
    assert "ROS_DOMAIN_ID=7" in plan("pilot", "p", "--source", "/s", env={"ROS_DOMAIN_ID": "7"}).stdout


def test_the_build_comes_first_and_the_session_check_right_before_the_run():
    assert TEXT.index("build_core.sh") < TEXT.index("restamp_bag.py") < TEXT.rindex("\ncheck_session\n") \
        < TEXT.index("sim/scripts/bench_run.sh \"$1\" glim 1")
    assert "{ scripts/build_core.sh && scripts/build_colcon.sh; } > " in TEXT and '|| fail "build (' in TEXT
    out = plan("pilot", "p", "--source", "/s").stdout
    assert out.index("1. images and build first") < out.index("4. session check right before the run")


@pytest.mark.parametrize("status,outcome,code", [
    (0, "bounded", 0), (0, "pilot_pass", 0), (1, "grows", 1), (3, "invalid", 3),
    (1, "", 4), (1, "bounded", 4), (0, "", 4), (0, "grows", 4), (0, "invalid", 4), (3, "", 4), (2, "invalid", 4), (97, "invalid", 4), (127, "", 4)])
def test_the_exit_code_is_1_only_for_grows_and_a_crash_is_4(status, outcome, code):
    done = subprocess.run(["bash", SHELL, "--selftest", "exit-code", str(status), outcome], capture_output=True, text=True)
    assert done.returncode == 0 and done.stdout.strip() == str(code)


def test_the_header_names_the_exit_codes_and_failures_are_exit_4():
    assert "1 = ONLY when node_memory.json says grows" in TEXT and "4 = any failure" in TEXT
    assert 'fail() { echo "FAIL: $1" >&2; exit 4; }' in TEXT


def test_a_source_that_overlaps_the_output_is_refused(tmp_path):
    out = os.path.join(os.path.dirname(SHELL), "..", "out", "overlap_t")
    for source in (out, os.path.join(out, "x"), os.path.join(os.path.dirname(SHELL), "..", "out")):
        done = plan("pilot", "overlap_t", "--source", source)
        assert done.returncode == 2 and "overlap" in done.stderr, source
    link = tmp_path / "link"
    os.symlink(out, link)
    assert plan("pilot", "overlap_t", "--source", str(link)).returncode == 2
    assert plan("pilot", "overlap_t", "--source", str(tmp_path)).returncode == 0


def test_malloc_arena_max_goes_in_only_when_set_and_is_checked():
    assert "MALLOC_ARENA_MAX" not in plan("pilot", "p", "--source", "/s", env={"MALLOC_ARENA_MAX": ""}).stdout
    assert "-e MALLOC_ARENA_MAX=1" in plan("pilot", "p", "--source", "/s", env={"MALLOC_ARENA_MAX": "1"}).stdout
    assert plan("pilot", "p", "--source", "/s", env={"MALLOC_ARENA_MAX": "x"}).returncode == 2


def test_the_hour_refuses_below_the_free_space_and_deletes_the_dataset_before_the_restamp():
    assert "refuses to start below 100 GiB" in plan("hour", "h").stdout
    assert 'rm -rf "$1/dataset"' in TEXT and TEXT.index('rm -rf "$1/dataset"') < TEXT.index('restamp_bag.py "$1/bag"')
    assert "$((min_free_gib * 1024 * 1024))" in TEXT and "SIM_NODE_MIN_FREE_GIB" in TEXT


def test_an_output_with_a_result_is_never_deleted_and_the_logger_status_is_checked():
    assert 'bench/glim"' in TEXT and "this script never deletes one" in TEXT
    assert TEXT.index("this script never deletes one") < TEXT.index("rm -rf \"$1\"; mkdir -p")
    assert "kill -0" in TEXT and "the diagnostics logger ended with" in TEXT
