"""Tests of sim/scripts/stall_probe.py with no replay: the stall rule on fake frames.csv rows, the derived config, the void
and reading rules, and the whole run against fake replay and evaluation."""
import json
import os
import sys

import pytest

REPO = os.path.join(os.path.dirname(__file__), "..", "..")
sys.path.insert(0, os.path.join(REPO, "sim", "scripts"))
import stall_probe as sp  # noqa: E402

CPU = sp.CONFIG_FILE
CONFIG = ('{\n  "odometry_estimation": {\n    "use_keyframes": false,\n    "smoother_lag": 5.0,\n    "isam2_relinearize_skip": 1,\n'
          '    "lru_thresh": 100,\n    "num_threads": 2\n  }\n}\n')


def frame(time, result="estimated"):
    return {"result": result, "t_odometry_ms": str(time), "state": "TRACKING"}


def test_stall_rule():
    rows = [frame(0.0, "skipped_no_imu")] + [frame(10.0)] * 9 + [frame(100.0), frame(100.1)] + [frame(10.0)] * 8
    out = sp.stall_rows(rows)
    assert out["stall_rows"] == [11] and out["num_stalls"] == 1  # above, not at, 10 times the median of 10.0
    assert (out["median_ms"], out["max_ms"]) == (10.0, 100.1)
    assert sp.stall_rows([frame(0.0, "skipped_no_imu")])["median_ms"] is None
    # skipped frames neither enter the median nor can be stalls
    assert sp.stall_rows([frame(1.0)] * 3 + [frame(99.0, "skipped_no_imu")] * 9)["num_stalls"] == 0


@pytest.mark.parametrize("key,value,text", [
    ("smoother_lag", 3.0, '"smoother_lag": 3.0'), ("lru_thresh", 50, '"lru_thresh": 50'),
    ("isam2_relinearize_skip", 10, '"isam2_relinearize_skip": 10')])
def test_derive_config_changes_only_the_one_key(tmp_path, key, value, text):
    (tmp_path / "src").mkdir()
    (tmp_path / "src" / CPU).write_text(CONFIG)
    (tmp_path / "src" / "config_odometry_localization_gpu.json").write_text(CONFIG)
    info = sp.derive_config(str(tmp_path / "src"), str(tmp_path / "dst"), (key, value))
    one = CONFIG.replace('"num_threads": 2', '"num_threads": 1')
    new = (tmp_path / "dst" / CPU).read_text()
    assert text in new and (tmp_path / "dst" / "config_odometry_localization_gpu.json").read_text() == one
    assert sum(a != b for a, b in zip(one.splitlines(), new.splitlines())) == 1 and len(one.splitlines()) == len(new.splitlines())
    assert info["change"]["key"] == key and info["change"]["new"] == value
    assert info["change"]["old"] in ("5.0", "100", "1")


def test_derive_config_refuses_a_value_that_changes_nothing_and_a_missing_key(tmp_path):
    (tmp_path / "src").mkdir()
    (tmp_path / "src" / CPU).write_text(CONFIG)
    with pytest.raises(RuntimeError, match="already"):
        sp.derive_config(str(tmp_path / "src"), str(tmp_path / "dst"), ("smoother_lag", 5.0))
    with pytest.raises(RuntimeError, match="found 0 times"):
        sp.derive_config(str(tmp_path / "src"), str(tmp_path / "dst"), ("no_such_key", 5.0))
    assert sp.derive_config(str(tmp_path / "src"), str(tmp_path / "dst"), None)["change"] is None


def test_void_arm():
    assert sp.void_reason(("lru_thresh", 50), CONFIG)
    assert sp.void_reason(("lru_thresh", 50), CONFIG.replace("false", "true")) is None
    assert sp.void_reason(("smoother_lag", 3.0), CONFIG) is None and sp.void_reason(None, CONFIG) is None


def arm(name, rows, verdict="pass"):
    return {"change": sp.ARMS[name], "verdict": verdict, "reasons": ["x"], "stall_rows": rows,
            "void": sp.void_reason(sp.ARMS[name], CONFIG)}


BASE = [100, 150, 201]


def everything(**other):
    arms = {name: arm(name, list(BASE)) for name in sp.ARMS}
    arms.update(other)
    return arms


def test_reading_names_the_one_key_that_moves_the_rows():
    out = sp.reading(everything(lag_3=arm("lag_3", [60, 90]), lag_8=arm("lag_8", [160])))
    assert out["reading"] == "follows" and out["moved"] == {"smoother_lag": ["lag_3", "lag_8"]}
    assert out["void"] == ["lru_50", "lru_1000"] and out["same"] == ["skip_10"]
    # one arm of a key moving the rows is enough to be named, and both are reported
    out = sp.reading(everything(lag_3=arm("lag_3", [60])))
    assert out["reading"] == "follows" and out["moved"] == {"smoother_lag": ["lag_3"]} and "lag_8" in out["same"]


def test_reading_several_none_and_incomplete():
    assert sp.reading(everything(lag_3=arm("lag_3", [60]), skip_10=arm("skip_10", [7])))["reading"] == "several"
    assert sp.reading(everything())["reading"] == "none"
    arms = everything()
    del arms["skip_10"]
    assert sp.reading(arms)["reading"] == "incomplete"
    assert sp.reading({"base_a": arm("base_a", BASE)})["reading"] == "incomplete"


def test_reading_stops():
    assert sp.reading(everything(base_b=arm("base_b", [100])))["reading"] == "stop"
    assert sp.reading(everything(base_a=arm("base_a", BASE, "miss")))["reading"] == "stop"
    # a void arm whose rows differ from the base shows that the rows vary without a reason
    assert sp.reading(everything(lru_50=arm("lru_50", [1])))["reading"] == "stop"


def test_an_arm_that_breaks_tracking_is_not_read_as_a_stall_key():
    out = sp.reading(everything(lag_3=arm("lag_3", [60], "miss")))
    assert out["reading"] == "none" and out["broken"] == ["lag_3"]


def recording(tmp_path):
    out = tmp_path / "rec"
    for sub in ("dataset", "config", "map"):
        (out / sub).mkdir(parents=True)
    (out / "dataset" / "traj_gt.txt").write_text("# t x y z qx qy qz qw\n0.0 4 4 1 0 0 0 1\n0.1 4 4 1 0 0 0 1\n")
    (out / "dataset" / "meta.json").write_text("{}")
    (out / "record.json").write_text("{}")
    (out / "map" / "tile").write_text("x")
    (out / "config" / CPU).write_text(CONFIG)
    (out / "run").mkdir()
    return out


def stub(calls, stalls, bad=()):
    """A fake `ms.run`: the replay writes frames.csv with stalls(config text) and the evaluation writes eval.json."""
    def run(cmd, log, timeout):
        calls.append(cmd)
        if "--data" in cmd:
            dest = cmd[cmd.index("--out") + 1]
            config = open(os.path.join(cmd[cmd.index("--config") + 1], CPU)).read()
            os.makedirs(dest)
            rows = stalls(config, sum("--data" in c for c in calls))
            with open(os.path.join(dest, "frames.csv"), "w") as handle:
                handle.write("result,t_odometry_ms,state\n")
                handle.writelines(f"estimated,{200.0 if i in rows else 10.0},TRACKING\n" for i in range(40))
            for name, text in (("summary.json", '{"tracking_ratio": 1.0, "wall_seconds": 1.0}'), ("traj_localization.txt", "t")):
                open(os.path.join(dest, name), "w").write(text)
        else:
            dest = cmd[cmd.index("--out") + 1]
            os.makedirs(dest)
            error = 1.0 if any(b in dest for b in bad) else 0.01
            json.dump({"errors": {"ate_trans_m": {"max": error, "rmse": error}, "ate_rot_deg": {"max": 0.1}}, "incomplete": False},
                      open(os.path.join(dest, "eval.json"), "w"))
        open(log, "w").close()
        return 0
    return run


def test_whole_run_replays_once_per_arm_and_records_the_provenance(tmp_path, monkeypatch, capsys):
    out, calls = recording(tmp_path), []
    monkeypatch.setattr(sp.ms, "run", stub(calls, lambda text, n: [10, 20] if "5.0" in text else [6, 30]))
    monkeypatch.setenv("STALL_PROBE_IMAGE", "img")
    monkeypatch.setenv("STALL_PROBE_LOAD", "1 2 3")
    arms = list(sp.ARMS)
    assert sp.main([str(out), arms[0], "--build-dir", str(tmp_path / "b")]) == 0
    assert sp.main([str(out), *arms[1:], "--build-dir", str(tmp_path / "b")]) == 0
    results = json.loads((out / "stall_probe" / "results.json").read_text())
    assert results["reading"]["reading"] == "follows" and results["reading"]["moved"] == {"smoother_lag": ["lag_3", "lag_8"]}
    assert results["arms"]["lru_50"]["void"] and results["arms"]["lru_1000"]["void"] and not results["arms"]["lag_3"]["void"]
    assert results["provenance"]["image"] == "img" and results["arms"]["base_a"]["host_load"] == "1 2 3"
    assert len(results["provenance"]["dataset_sha256"]) == 64 and results["provenance"]["stall_factor"] == 10.0
    replays = [c for c in calls if "--data" in c]
    assert len(replays) == len(arms)
    first = replays[0]
    assert first[first.index("--init-pose") + 1:] == ["4", "4", "1", "0", "0", "0", "1"]
    assert first[first.index("--map") + 1] == str(out / "map") and first[first.index("--data") + 1] == str(out / "dataset")
    evaluation = next(c for c in calls if "--est" in c)
    for flag, value in (("--settle", "3"), ("--max-trans", "0.05"), ("--max-rot-deg", "1")):
        assert evaluation[evaluation.index(flag) + 1] == value
    # an arm that has a result is never replayed again
    assert sp.main([str(out), "lag_3"]) == 3 and len([c for c in calls if "--data" in c]) == len(arms)
    capsys.readouterr()
    assert sp.main([str(out)]) == 0 and "| lag_8 | smoother_lag = 8.0 |" in capsys.readouterr().out


def test_no_arm_runs_before_two_equal_bases(tmp_path, monkeypatch):
    out, calls = recording(tmp_path), []
    monkeypatch.setattr(sp.ms, "run", stub(calls, lambda text, n: [10, n]))  # the rows change on every replay
    assert sp.main([str(out), "lag_3"]) == 3 and not calls
    assert sp.main([str(out), "base_a"]) == 0
    assert sp.main([str(out), "lag_3"]) == 3
    assert sp.main([str(out), "base_b", "lag_3"]) == 3
    results = json.loads((out / "stall_probe" / "results.json").read_text())
    assert set(results["arms"]) == {"base_a", "base_b"} and results["reading"]["reading"] == "stop"


def test_a_recording_that_is_not_the_yards_is_refused(tmp_path):
    out = recording(tmp_path)
    (out / "dataset" / "traj_gt.txt").write_text("0.0 3 3 1 0 0 0 1\n")
    assert sp.main([str(out), "base_a"]) == 2
