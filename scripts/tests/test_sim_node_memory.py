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
