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
    return {"ate_trans_rmse_m": ate, "results": {"estimated": est}, "states": states or {"TRACKING": est}, "bias_end": bias}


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


def write_run(root, rid, ate, bias_x, states, tum_x=0.0):
    run = root / "runs" / rid
    run.mkdir(parents=True)
    errors = {name: {"rmse": ate} for name in ("ate_trans_m", "ate_rot_deg", "rpe_trans_m")}
    (run / "eval.json").write_text(json.dumps({"errors": errors}))
    rows = ["stamp_ns,result,frame_id,state"] + [f"{k},estimated,{k},{s}" for k, s in enumerate(states)] + ["99,dropped,99,"]
    (run / "frames.csv").write_text("\n".join(rows) + "\n")
    (run / "bias.csv").write_text(f"stamp_ns,{','.join(b.CHANNELS)}\n0,9,9,9,9,9,9\n1,{bias_x},0,0,0,0,0\n")
    (run / "traj_localization.txt").write_text("".join(f"{t / 10} {tum_x} 0 0 0 0 0 1\n" for t in range(30)))


def test_summary(tmp_path, capsys):
    out = tmp_path / "out"
    for k, (rid, *_rest) in enumerate(b.table("R")):
        write_run(out, rid, 0.33 if rid != "R11" else 0.4, 0.1 if rid in ("R4", "R11") else 0.0, ["TRACKING"] * 3, 0.5)
    for name, x in (("base", 9.0), ("acc", 9.2), ("gyro", 9.0)):
        (tmp_path / name).mkdir(exist_ok=True)
        gyro = 0.02 if name == "gyro" else 0.0
        (tmp_path / name / "imu.csv").write_text(f"h\n1,{x},0,0,0,0,{gyro}\n2,{x},0,0,0,0,{gyro}\n")
        if name != "base":
            shutil.copytree(tmp_path / name, out / "data" / name)
    for name in ("gap_none", "gap_acc"):
        (out / "data" / name / "points").mkdir(parents=True)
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
    text = (out / "summary.tsv").read_text()
    assert "R4\tacc\tx1\tno\tno\t0.3300\t0.3300\t0.3300\t3\tTRACKING:3\tdropped:1 estimated:3\t0.500\t-" in text
    assert "R13\tnone\tx1\tno\tyes\t" in text and "void check imu.csv acc offset: ok" in text and text in capsys.readouterr().out


@pytest.mark.skipif(subprocess.run(["bash", "-c", "declare -A a && realpath -m /x/y"], capture_output=True).returncode != 0, reason="needs bash 4 and GNU realpath")
def test_dry_run(tmp_path):
    data = tmp_path / "data"
    (data / "points").mkdir(parents=True)
    for k in range(200):
        (data / "points" / f"{(10 + k) * 10**9:019d}.bin").write_text("")
    (tmp_path / "gt.txt").write_text("".join(f"{10 + t / 10} {3 * t / 10} 0 0 0 0 0 1\n" for t in range(2000)))
    shutil.copytree(os.path.join(HERE, "..", "..", "glim_localization", "config"), tmp_path / "config", ignore=shutil.ignore_patterns("gpu", "mapping_cpu"))
    (tmp_path / "base").mkdir()
    argv = ["replay", "--data", str(data), "--config", str(tmp_path / "config"), "--map", "m", "--out", "o", "--init-pose", "1"]
    (tmp_path / "base" / "replay_args.json").write_text(json.dumps({"argv": argv, "data": str(data), "config": str(tmp_path / "config")}))
    env = {**os.environ, "GLIM_LOC_PYTHON": sys.executable, "DRY_RUN": "1", "GAP_TIMES": "60 100 140"}
    command = ["bash", os.path.join(HERE, "..", "bias_offset_eval.sh"), "R", str(tmp_path / "base"), str(tmp_path / "gt.txt"), str(tmp_path / "out")]
    result = subprocess.run(command, capture_output=True, text=True, env=env)
    assert result.returncode == 0, result.stdout + result.stderr
    replays = [line for line in result.stdout.splitlines() if line.startswith("+ ") and "--init-pose" in line]
    assert len(replays) == 18
    assert f"--data {data} --config {tmp_path}/out/config_x1 --map m --out {tmp_path}/out/runs/R1 --init-pose 1" in replays[0]
    assert f"--data {tmp_path}/out/data/acc --config {tmp_path}/out/config_x1_bias_acc " in replays[10]
    assert f"--data {tmp_path}/out/data/gap_acc --config {tmp_path}/out/config_x1000 " in replays[17]
    assert "--offset acc_x=0.2" in result.stdout and "--offset gyro_z=0.02" in result.stdout
    assert "gaps: --drop-frames 60:5 --drop-frames 100:10 --drop-frames 140:5" in result.stdout
    sensors = (tmp_path / "out" / "config_x1_bias_gyro" / "config_sensors.json").read_text()
    assert '"imu_bias": [0.0, 0.0, 0.0, 0.0, 0.0, 0.02]' in sensors
    assert sorted(os.listdir(tmp_path / "out")) == ["config_x1", "config_x100", "config_x1000", "config_x1_bias_acc", "config_x1_bias_gyro", "data", "inputs.txt", "runs"]
    assert subprocess.run(command, capture_output=True, env=env).returncode == 1  # the output exists
