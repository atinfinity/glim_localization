"""Tests for bias_offset_eval.py (table, configs, gaps, shares, void checks, summary) and a dry run of the shell script."""
import json
import os
import shutil
import subprocess
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
import bias_offset_eval as b  # noqa: E402

SENSORS = '// comment\n{\n  "sensors": {\n    "imu_bias_noise_acc": 1e-5,\n    "imu_bias_noise_gyro": 1e-6,\n    "x": 1\n  }\n}\n'


def test_table():
    rows = b.table("R")
    assert [r[0] for r in rows] == [f"R{k}" for k in range(1, 19)]
    assert rows[0] == ("R1", "none", 1, False, False) and rows[9] == ("R10", "none", 1, False, False)
    assert rows[3] == ("R4", "acc", 1, False, False) and rows[6] == ("R7", "gyro", 1, False, False)
    assert rows[8] == ("R9", "gyro", 1000, False, False)
    assert rows[10:12] == [("R11", "acc", 1, True, False), ("R12", "gyro", 1, True, False)]
    assert rows[12:] == [(f"R{13 + k}", o, n, False, True) for k, (o, n) in enumerate((o, n) for o in ("none", "acc") for n in (1, 100, 1000))]
    assert b.table("O") == [("O1", "none", 1, False, False), ("O2", "none", 100, False, False), ("O3", "none", 1000, False, False)]


def test_edit_sensors():
    text = b.edit_sensors(SENSORS, 100, [0.0] * 6)
    assert '"imu_bias_noise_acc": 0.001,' in text and '"imu_bias_noise_gyro": 0.0001,' in text and "imu_bias\"" not in text
    text = b.edit_sensors(SENSORS, 1, b.offset_vector("gyro"))
    assert '"imu_bias": [0.0, 0.0, 0.0, 0.0, 0.0, 0.02],' in text and '"imu_bias_noise_acc": 1e-05,' in text
    assert json.loads(text.split("\n", 1)[1])["sensors"]["imu_bias"] == [0, 0, 0, 0, 0, 0.02]
    text = b.edit_sensors(text, 1000, b.offset_vector("acc"))  # added to a configured bias
    assert json.loads(text.split("\n", 1)[1])["sensors"] == {"imu_bias": [0.2, 0, 0, 0, 0, 0.02], "imu_bias_noise_acc": 0.01, "imu_bias_noise_gyro": 0.001, "x": 1}
    with pytest.raises(ValueError):
        b.edit_sensors(SENSORS.replace("imu_bias_noise_gyro", "other"), 1, [0.0] * 6)


def test_replay_argv():
    base = {"argv": ["/bin/replay", "--data", "d", "--config", "c", "--map", "m", "--out", "o", "--init-pose", "1"]}
    assert b.replay_argv(base, "D", "C", "O") == ["--data", "D", "--config", "C", "--map", "m", "--out", "O", "--init-pose", "1"]
    with pytest.raises(ValueError):
        b.replay_argv({"argv": base["argv"][:3] + base["argv"][5:]}, "D", "C", "O")
    with pytest.raises(ValueError):
        b.replay_argv({"argv": base["argv"] + ["--data", "x"]}, "D", "C", "O")


def write_base(tmp_path, data, map_path="m", relative=None):
    """A base replay dir with replay_args.json; relative: an option whose value is made relative."""
    (tmp_path / "base").mkdir()
    paths = {"data": str(data), "config": str(tmp_path / "config"), "map": str(tmp_path / map_path)}
    if relative:
        paths[relative] = os.path.relpath(paths[relative])
    argv = ["replay", "--data", paths["data"], "--config", paths["config"], "--map", paths["map"], "--out", "o", "--init-pose", "1"]
    (tmp_path / "base" / "replay_args.json").write_text(json.dumps({"argv": argv, **paths}))
    return tmp_path / "base"


def copy_config(tmp_path):
    shutil.copytree(os.path.join(HERE, "..", "..", "glim_localization", "config"), tmp_path / "config", ignore=shutil.ignore_patterns("gpu", "mapping_cpu"))


def test_base_inputs(tmp_path):
    copy_config(tmp_path)
    (tmp_path / "data").mkdir()
    (tmp_path / "m").mkdir()
    base = write_base(tmp_path, tmp_path / "data")
    assert b.base_inputs(base) == [str(tmp_path / "data"), str(tmp_path / "config"), str(tmp_path / "m"), "config_sensors.json"]
    config = (tmp_path / "config" / "config.json").read_text()
    (tmp_path / "config" / "sensors_b.json").write_text("{}")
    (tmp_path / "config" / "config.json").write_text(config.replace('"config_sensors.json"', '"sensors_b.json"'))
    assert b.base_inputs(base)[3] == "sensors_b.json"  # the name config.json gives, past its // comment line
    (tmp_path / "config" / "config.json").write_text(config.replace('"config_sensors.json"', '"absent.json"'))
    with pytest.raises(ValueError, match="config_sensors"):
        b.base_inputs(base)
    (tmp_path / "config" / "config.json").write_text(config)
    (tmp_path / "m").rmdir()
    with pytest.raises(ValueError, match="--map .* does not exist"):
        b.base_inputs(base)
    (tmp_path / "m").mkdir()
    for key in ("data", "config", "map"):
        shutil.rmtree(tmp_path / "base")
        write_base(tmp_path, tmp_path / "data", relative=key)
        with pytest.raises(ValueError, match=f"relative --{key}"):
            b.base_inputs(base)
    assert b.main(["base", "--base", str(base)]) == 2


def line_traj(speeds, start=100.0, rate=10):
    """Positions along x with speed speeds[int(t)] m/s in second t."""
    traj, x = [], 0.0
    for k in range(len(speeds) * rate + 1):
        traj.append((start + k / rate, [x, 0.0, 0.0]))
        x += speeds[min(k // rate, len(speeds) - 1)] / rate
    return traj


def test_gap_starts():
    gt = line_traj([1.0] * 25 + [3.0] * 30 + [1.99] * 10 + [3.0] * 10)
    assert b.gap_starts(gt, 100.0, [30.0], 175.0) == [30.0]
    assert b.gap_starts(gt, 100.0, [5.0, 30.0], 175.0) == [25.0, 30.0]
    assert b.gap_starts(gt, 100.0, [5.0], 175.0) == [25.0]  # 5 and 15 are slow
    assert b.gap_starts(gt, 100.0, [55.0], 175.0) == [65.0]  # 1.99 m/s is not above 2
    with pytest.raises(ValueError):
        b.gap_starts(gt, 100.0, [5.0, 15.0], 175.0)  # both move to 25
    with pytest.raises(ValueError):
        b.gap_starts(line_traj([1.0] * 80), 100.0, [5.0], 175.0)
    with pytest.raises(ValueError):  # exactly 2 m/s everywhere
        b.gap_starts([(100.0 + t, [2.0 * t, 0.0, 0.0]) for t in range(80)], 100.0, [5.0], 175.0)


def test_gap_errors():
    gt = [(t / 10, [0.0, 0.0, 0.0]) for t in range(100)]
    est = [(t / 10, [0.01 * t, 0.0, 0.0]) for t in range(100) if not 20 <= t < 25 and not 50 <= t < 60]
    kept = [int(round(t * 1e9)) for t, _ in est]
    removed = [t * 100_000_000 for t in list(range(20, 25)) + list(range(50, 60))]
    # after gap 1 (end 2.4 s): estimates 2.5..3.4 s; after gap 2 (end 5.9 s): 6.0..6.9 s
    assert b.gap_errors(removed[::-1], kept, est, gt) == pytest.approx([0.34, 0.69])
    assert b.gap_errors(removed[:5], kept, est, gt, after=0.15) == pytest.approx([0.25])
    assert b.gap_errors(removed[:5], kept, [], gt) == [None]


def run_result(ate=0.33, est=1911, bias=None, states=None):
    return {"replay_exit": 0, "evaluate_exit": 0, "complete": True, "ate_trans_rmse_m": ate, "results": {"estimated": est}, "states": states or {"TRACKING": est}, "bias_end": bias}


def test_shares():
    rows = [("A", "none", 1, False, False), ("B", "none", 100, False, False), ("C", "acc", 100, False, False),
            ("D", "gyro", 1, True, False), ("E", "none", 100, False, True), ("F", "acc", 100, False, True), ("G", "acc", 1000, False, False)]
    zero = [0.0] * 6
    runs = {"A": run_result(bias=[0, 0, 0, 0, 0, 0.001]), "B": run_result(bias=[0.05] + zero[1:]), "C": run_result(bias=[0.15] + zero[1:]),
            "D": run_result(bias=[0, 0, 0, 0, 0, 0.011]), "E": run_result(bias=[-0.1] + zero[1:]), "F": run_result(bias=[0.0] + zero[1:]),
            "G": run_result(bias=zero)}
    assert b.shares(rows, runs) == pytest.approx({"C": 0.5, "D": 0.5, "F": 0.5})  # G has no pair
    runs["A"]["bias_end"] = None
    assert set(b.shares(rows, runs)) == {"C", "F"}


def test_void_checks():
    runs = {"R1": run_result(), "R10": run_result(0.3305), "R11": run_result(0.334), "R12": run_result(0.326)}
    means = {"acc": ([1.0] * 6, [1.2] + [1.0] * 5), "gyro": ([0.0] * 6, [0.0] * 5 + [0.02 + 5e-7])}
    assert all(ok for _, ok, _ in b.void_checks(runs, means))

    def failing(**changes):
        changed = {k: dict(v) for k, v in runs.items()}
        for key, value in changes.items():
            rid, field = key.split("_", 1)
            changed[rid][field] = value
        return [c for c, ok, _ in b.void_checks(changed, means) if not ok]

    assert failing(R10_ate_trans_rmse_m=0.332) == ["R10 repeats R1"]
    assert failing(R10_states={"TRACKING": 1910, "DEGRADED": 1}) == ["R10 repeats R1"]
    assert failing(R1_ate_trans_rmse_m=0.2995, R10_ate_trans_rmse_m=0.2995, R11_ate_trans_rmse_m=0.3, R12_ate_trans_rmse_m=0.3) == ["R1 in range"]
    assert failing(R1_ate_trans_rmse_m=0.3605, R10_ate_trans_rmse_m=0.3605, R11_ate_trans_rmse_m=0.36, R12_ate_trans_rmse_m=0.36) == ["R1 in range"]
    assert failing(R1_results={"estimated": 1910}, R10_results={"estimated": 1910}) == ["R1 in range"]
    assert failing(R11_ate_trans_rmse_m=0.3352) == ["R11 near R1"] and failing(R12_ate_trans_rmse_m=None) == ["R12 near R1"]
    means["gyro"] = ([0.0] * 6, [0.0] * 5 + [0.02 + 2e-6])
    assert failing() == ["imu.csv gyro offset"]
    means["gyro"] = ([0.0] * 6, [2e-6] + [0.0] * 4 + [0.02])
    assert failing() == ["imu.csv gyro offset"]


def test_void_checks_o():
    runs = {"O1": run_result(est=302), "O2": run_result(est=302), "O3": {**run_result(est=301), "results": {"estimated": 301, "dropped": 1}}}
    assert [(c, ok) for c, ok, _ in b.void_checks_o(runs)] == [("O1 frames", True), ("O2 frames", True), ("O3 frames", False)]
    runs["O2"]["results"] = {"estimated": 302, "dropped": 1}  # 302 of 303
    assert [c for c, ok, _ in b.void_checks_o(runs) if not ok] == ["O2 frames", "O3 frames"]


def test_read_status(tmp_path):
    assert b.read_status(str(tmp_path / "none.status")) == {"replay_exit": None, "evaluate_exit": None}
    (tmp_path / "R1.status").write_text("replay_exit 1\nevaluate_exit -\n")
    assert b.read_status(str(tmp_path / "R1.status")) == {"replay_exit": 1, "evaluate_exit": None}
    (tmp_path / "R1").mkdir()
    run = b.read_run(str(tmp_path / "R1"))
    assert (run["replay_exit"], run["evaluate_exit"], run["complete"]) == (1, None, False)


def write_run(root, rid, ate, bias_x, states, tum_x=0.0, replay_exit=0):
    run = root / "runs" / rid
    run.mkdir(parents=True)
    (root / "runs" / f"{rid}.status").write_text(f"replay_exit {replay_exit}\nevaluate_exit 0\n")
    if replay_exit == 0:
        (run / "summary.json").write_text("{}")
    errors = {name: {"rmse": ate} for name in ("ate_trans_m", "ate_rot_deg", "rpe_trans_m")}
    (run / "eval.json").write_text(json.dumps({"errors": errors}))
    rows = ["stamp_ns,result,frame_id,state"] + [f"{k},estimated,{k},{s}" for k, s in enumerate(states)] + ["99,dropped,99,"]
    (run / "frames.csv").write_text("\n".join(rows) + "\n")
    (run / "bias.csv").write_text(f"stamp_ns,{','.join(b.CHANNELS)}\n0,9,9,9,9,9,9\n1,{bias_x},0,0,0,0,0\n")
    (run / "traj_localization.txt").write_text("".join(f"{t / 10} {tum_x} 0 0 0 0 0 1\n" for t in range(30)))


def test_summary(tmp_path, capsys):
    out = tmp_path / "out"
    for k, (rid, *_rest) in enumerate(b.table("R")):
        write_run(out, rid, 0.33 if rid != "R11" else 0.4, 0.1 if rid in ("R4", "R11") else 0.0, ["TRACKING"] * 3, 0.5, 1 if rid == "R5" else 0)
    for name, x in (("base", 9.0), ("acc", 9.2), ("gyro", 9.0), ("gap_none", 9.0), ("gap_acc", 9.2)):
        (tmp_path / name).mkdir(exist_ok=True)
        gyro = 0.02 if name == "gyro" else 0.0
        (tmp_path / name / "imu.csv").write_text(f"h\n1,{x},0,0,0,0,{gyro}\n2,{x},0,0,0,0,{gyro}\n")
        if name != "base":
            shutil.copytree(tmp_path / name, out / "data" / name)
    for name in ("gap_none", "gap_acc"):
        (out / "data" / name / "points").mkdir()
        for k in (0, 1, 2, 5):
            (out / "data" / name / "points" / f"{k * 100_000_000:019d}.bin").write_text("")
        (out / "data" / name / "meta.json").write_text(json.dumps({"drop": {"removed_frame_stamps_ns": [300_000_000, 400_000_000]}}))
    (tmp_path / "gt.txt").write_text("".join(f"{t / 10} 0 0 0 0 0 0 1\n" for t in range(30)))
    assert b.main(["summary", "--suite", "R", "--out", str(out), "--gt", str(tmp_path / "gt.txt"), "--base-data", str(tmp_path / "base")]) == 0
    report = json.load(open(out / "summary.json"))
    assert report["runs"]["R4"]["share"] == pytest.approx(0.5) and report["runs"]["R11"]["share"] == pytest.approx(0.5)
    assert report["runs"]["R1"]["share"] is None and report["runs"]["R13"]["gap_max_err_m"] == pytest.approx([0.5])
    assert report["runs"]["R1"]["results"] == {"estimated": 3, "dropped": 1} and report["runs"]["R1"]["bias_end"] == [0.0] * 6
    assert [c["check"] for c in report["void_checks"] if not c["ok"]] == ["R1 in range", "R11 near R1"]
    assert "imu.csv gap_acc offset" in [c["check"] for c in report["void_checks"]]
    assert (report["runs"]["R5"]["replay_exit"], report["runs"]["R5"]["complete"]) == (1, False)
    assert (report["runs"]["R4"]["replay_exit"], report["runs"]["R4"]["evaluate_exit"], report["runs"]["R4"]["complete"]) == (0, 0, True)
    text = (out / "summary.tsv").read_text()
    assert "R5\tacc\tx100\tno\tno\t1\t0\tno\t" in text and "runs not finished (replay exit, summary.json or evaluate): R5\n" in text
    assert "R4\tacc\tx1\tno\tno\t0\t0\tyes\t0.3300\t0.3300\t0.3300\t3\tTRACKING:3\tdropped:1 estimated:3\t0.500\t-" in text
    assert "R13\tnone\tx1\tno\tyes\t" in text and "void check imu.csv acc offset: ok" in text and text in capsys.readouterr().out


BASH4 = pytest.mark.skipif(subprocess.run(["bash", "-c", "declare -A a && realpath -m /x/y"], capture_output=True).returncode != 0, reason="needs bash 4 and GNU realpath")


def shell_setup(tmp_path, speed=3.0):
    data = tmp_path / "data"
    (data / "points").mkdir(parents=True)
    for k in range(200):
        (data / "points" / f"{(10 + k) * 10**9:019d}.bin").write_text("")
    (tmp_path / "gt.txt").write_text("".join(f"{10 + t / 10} {speed * t / 10} 0 0 0 0 0 1\n" for t in range(2000)))
    copy_config(tmp_path)
    (tmp_path / "m").mkdir()
    base = write_base(tmp_path, data)
    env = {**os.environ, "GLIM_LOC_PYTHON": sys.executable, "DRY_RUN": "1", "GAP_TIMES": "60 100 140"}
    return data, base, env


def shell_command(suite, tmp_path, base):
    return ["bash", os.path.join(HERE, "..", "bias_offset_eval.sh"), suite, str(base), str(tmp_path / "gt.txt"), str(tmp_path / "out")]


@BASH4
def test_dry_run(tmp_path):
    data, base, env = shell_setup(tmp_path)
    command = shell_command("R", tmp_path, base)
    result = subprocess.run(command, capture_output=True, text=True, env=env)
    assert result.returncode == 0, result.stdout + result.stderr
    lines = result.stdout.splitlines()
    replays = [line for line in lines if line.startswith("+ ") and "--init-pose" in line]
    assert len(replays) == 18
    m = tmp_path / "m"
    assert f"--data {data} --config {tmp_path}/out/config_x1 --map {m} --out {tmp_path}/out/runs/R1 --init-pose 1" in replays[0]
    assert f"--data {tmp_path}/out/data/acc --config {tmp_path}/out/config_x1_bias_acc " in replays[10]
    assert f"--data {tmp_path}/out/data/gap_acc --config {tmp_path}/out/config_x1000 " in replays[17]
    assert "--offset acc_x=0.2" in result.stdout and "--offset gyro_z=0.02" in result.stdout
    gaps = "gaps: --drop-frames 60:5 --drop-frames 100:10 --drop-frames 140:5"
    assert gaps in lines and lines.index(gaps) < lines.index(replays[0])  # every input before the first run
    assert max(k for k, line in enumerate(lines) if "replay_imu_offset.py" in line or "replay_drop.py" in line) < lines.index(replays[0])
    assert "settle 3" in lines
    sensors = (tmp_path / "out" / "config_x1_bias_gyro" / "config_sensors.json").read_text()
    assert '"imu_bias": [0.0, 0.0, 0.0, 0.0, 0.0, 0.02]' in sensors
    assert sorted(os.listdir(tmp_path / "out")) == ["config_x1", "config_x100", "config_x1000", "config_x1_bias_acc", "config_x1_bias_gyro", "data", "inputs.txt", "runs"]
    assert sorted(os.listdir(tmp_path / "out" / "runs")) == sorted(f"R{k}.argv" for k in range(1, 19))
    assert subprocess.run(command, capture_output=True, env=env).returncode == 1  # the output exists


@BASH4
def test_failed_inputs_make_no_run(tmp_path):
    _, base, env = shell_setup(tmp_path, speed=1.0)  # no gap time is fast enough
    result = subprocess.run(shell_command("R", tmp_path, base), capture_output=True, text=True, env=env)
    assert result.returncode != 0 and "no gap time with speed above" in result.stderr
    assert "--init-pose" not in result.stdout and "== R1" not in result.stdout and "gaps:" not in result.stdout
    shutil.rmtree(tmp_path / "out")
    (tmp_path / "base" / "replay_args.json").write_text(json.dumps({"argv": ["replay", "--data", "/x", "--data", "/y"], "data": str(tmp_path / "data"),
                                                                     "config": str(tmp_path / "config"), "map": str(tmp_path / "m")}))
    result = subprocess.run(shell_command("O", tmp_path, base), capture_output=True, text=True, env=env)
    assert result.returncode != 0 and "--data 2 times" in result.stderr and "== O1" not in result.stdout


STUB = """#!/bin/bash
# stub replay: O1 finishes, O2 stops (frames, no summary.json, exit 1), O3 fails before any frame (exit 2)
while [ "$#" -gt 0 ]; do [ "$1" = --out ] && out="$2"; shift; done
mkdir -p "$out"
case "$(basename "$out")" in
  O1) printf 'stamp_ns,result,frame_id,state\n1,estimated,1,TRACKING\n' > "$out/frames.csv"; echo '{}' > "$out/summary.json"; exit 0 ;;
  O2) printf 'stamp_ns,result,frame_id,state\n1,estimated,1,LOST\n' > "$out/frames.csv"; exit 1 ;;
  *) exit 2 ;;
esac
"""


@BASH4
def test_exit_codes_recorded(tmp_path):
    _, base, env = shell_setup(tmp_path)
    tool = tmp_path / "build" / "tools" / "glim_localization_replay"
    tool.parent.mkdir(parents=True)
    tool.write_text(STUB)
    tool.chmod(0o755)
    env = {**env, "DRY_RUN": "0", "BIAS_EVAL_BUILD_DIR": str(tmp_path / "build")}
    result = subprocess.run(shell_command("O", tmp_path, base), capture_output=True, text=True, env=env)
    assert result.returncode == 0, result.stdout + result.stderr
    runs = json.load(open(tmp_path / "out" / "summary.json"))["runs"]
    assert [(runs[r]["replay_exit"], runs[r]["complete"]) for r in ("O1", "O2", "O3")] == [(0, True), (1, False), (2, False)]
    assert runs["O3"]["evaluate_exit"] is None and all(isinstance(runs[r]["evaluate_exit"], int) for r in ("O1", "O2"))
    text = (tmp_path / "out" / "summary.tsv").read_text()
    assert "\nO2\tnone\tx100\tno\tno\t1\t" in text and "\nO3\tnone\tx1000\tno\tno\t2\t-\tno\t" in text
    assert "runs not finished (replay exit, summary.json or evaluate): " in text and "void check O1 frames: VOID" in text
    assert "settle 0" in (tmp_path / "out" / "inputs.txt").read_text()
