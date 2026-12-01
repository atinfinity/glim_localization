"""Wrong initial poses of the benchmark: sim/scripts/bench_init.py, its callers and compare_methods.py --offsets."""
import json
import os
import shutil
import subprocess
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "sim", "scripts"))
import bench_init  # noqa: E402
from test_bench_maps import REPO, harness, rec, session, short  # noqa: E402,F401  (fixtures)

ROW = ["10.5", "-2.25", "1.0", "0.1", "0.2", "0.3", "0.9273618495495704"]


def test_the_cases_are_those_of_the_scenarios_and_move_the_same_way():
    pytest.importorskip("scipy")
    import numpy as np
    import scenarios

    known = {c["name"]: c for c in scenarios.offset_cases()}
    for name, (dx, dy, yaw) in bench_init.CASES.items():
        c = dict(dict.fromkeys(("dx", "dy", "dz", "yaw_deg", "roll_deg"), 0.0), **known[name])
        if name != "exact":
            assert (c["dx"], c["dy"], c["yaw_deg"], c["dz"], c["roll_deg"]) == (dx, dy, yaw, 0.0, 0.0)
        pose = scenarios.offset_pose(np.array([float(v) for v in ROW[:3]]), np.array([float(v) for v in ROW[3:]]),
                                     *(c[k] for k in ("dx", "dy", "dz", "yaw_deg", "roll_deg")))
        p, q = pose[:3], np.asarray(pose[3:])
        mine = [float(v) for v in bench_init.offset_row(ROW, name)]
        assert mine == pytest.approx(list(p) + list(np.sign(np.dot(mine[3:], q)) * q))
    assert bench_init.offset_row(ROW, "exact") == ROW  # the text itself


def test_check_puts_the_control_first_and_refuses_the_rest(capsys):
    assert bench_init.check("all") == list(bench_init.CASES)
    assert bench_init.check("yaw_30,x_2,exact,x_2") == ["exact", "yaw_30", "x_2"]
    for bad in ("", "x_2,", "x_3", "X_2", "../x", "x_2 y_1", "all,x_2"):
        assert bench_init.main(["check", bad]) == 2
    assert bench_init.main(["check"]) == 2


def drop_maps(rec):
    shutil.rmtree(rec / "bench" / "maps")


def test_guard_never_mixes_sessions(tmp_path):
    def code(*args):
        return bench_init.main(["guard", str(tmp_path), *args])

    bench = tmp_path / "bench"
    bench.mkdir()
    assert code("glim", "1") == 0 and code("glim", "1", "x_2") == 0
    assert code("glim", "1", "x_9") == 2 and code("other", "1") == 2 and code("glim", "0") == 2 and code("glim", "../1") == 2
    (bench / "host.json").write_text('{"init_offsets": ["exact", "x_2"]}')
    assert code("glim", "1", "x_2") == 0 and code("glim", "1", "y_1") == 2 and code("glim", "1") == 2
    (bench / "host.json").write_text('{"runs": 3}')  # a session without offsets
    assert code("glim", "1") == 0 and code("glim", "1", "exact") == 2
    (bench / "host.json").unlink()
    for name in ("glim", "lidarloc_noimu", "maps"):
        (bench / name).mkdir()
        assert code("glim", "1", "x_2") == 2 and code("glim", "1") == 0
        (bench / name).rmdir()
    (bench / "offsets").mkdir()
    assert code("glim", "1") == 2 and code("glim", "1", "x_2") == 0


# ---- what each method is given ----
def given_glim(tmp_path, case, gpu=False):
    if not (tmp_path / "config").exists():
        shutil.copytree(os.path.join(REPO, "glim_localization", "config"), tmp_path / "config",
                        ignore=lambda d, names: [n for n in names if not n.endswith(".json")])
        (tmp_path / "traj_gt.txt").write_text("# stamp pose\n0.5 " + " ".join(ROW) + "\n1.5 0 0 0 0 0 0 1\n")
    run = tmp_path / f"run_{case}_{gpu}"
    tool = [sys.executable, os.path.join(REPO, "sim", "scripts", "ros_config.py"), str(tmp_path), str(run / "config")]
    subprocess.run(tool + (["--gpu"] if gpu else []) + (["--init-offset", case] if case else []), check=True)
    return run


def given_ndt(tmp_path, case, monkeypatch):
    import types

    pytest.importorskip("numpy")
    try:
        import yaml  # noqa: F401
    except ImportError:  # not in every environment: block style, as the real one
        monkeypatch.setitem(sys.modules, "yaml", types.SimpleNamespace(
            safe_load=json.load, safe_dump=lambda data, handle, sort_keys: handle.write(
                "".join(f"    {k}: {v}\n" for k, v in data["/**"]["ros__parameters"].items()))))
    sys.modules.pop("bench_params", None)
    import bench_params

    monkeypatch.setattr(bench_params, "first_cloud_frame", lambda *a: "lidar")
    (tmp_path / "default.yaml").write_text(json.dumps({"/**": {"ros__parameters": {}}}))
    (tmp_path / "map_export.pcd").write_bytes(b"FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nPOINTS 1\nDATA binary\n" + bytes(12))
    run = tmp_path / f"ndt_{case}"
    monkeypatch.setattr(sys, "argv", ["x", str(tmp_path / "default.yaml"), str(tmp_path), "bag", str(run / "params")]
                        + (["--init-offset", case] if case else []))
    bench_params.main()
    return run


@pytest.mark.parametrize("case", list(bench_init.CASES))
def test_every_method_is_given_the_same_pose_and_it_is_read_back(tmp_path, monkeypatch, case):
    runs = {"glim": given_glim(tmp_path, case), "glim_gpu": given_glim(tmp_path, case, gpu=True),
            "lidarloc": given_ndt(tmp_path, case, monkeypatch), "lidarloc_noimu": given_ndt(tmp_path, case, monkeypatch)}
    want = [float(v) for v in bench_init.offset_row(ROW, case)]
    for method, run in runs.items():
        assert bench_init.main(["ref", case, method, str(run)]) == 0
        ref = json.loads((run / "init_ref.json").read_text())
        assert ref["case"] == case and ref["pose"] == pytest.approx(want, abs=1e-9)
        assert bench_init.check_ref(str(run), case, ROW) is None
        for other in set(bench_init.CASES) - {case}:
            assert bench_init.check_ref(str(run), other, ROW)
            ref_of_other = dict(ref, case=other)  # the name of another case with this pose
            (run / "init_ref.json").write_text(json.dumps(ref_of_other))
            assert "not given" in bench_init.check_ref(str(run), other, ROW)
            (run / "init_ref.json").write_text(json.dumps(ref))
        (run / "init_ref.json").write_text(json.dumps(dict(ref, case="y_2")))  # the right pose, filed under another case
        assert "is of y_2" in bench_init.check_ref(str(run), case, ROW)
        os.remove(run / "init_ref.json")
        assert bench_init.check_ref(str(run), case, ROW)


def test_exact_and_no_option_write_the_same_files(tmp_path, monkeypatch):
    for gpu in (False, True):
        plain, exact = given_glim(tmp_path, None, gpu), given_glim(tmp_path, "exact", gpu)
        files = sorted(p.relative_to(plain) for p in plain.rglob("*") if p.is_file())
        assert files and all((plain / f).read_bytes() == (exact / f).read_bytes() for f in files)
    plain, exact = given_ndt(tmp_path, None, monkeypatch), given_ndt(tmp_path, "exact", monkeypatch)
    for f in ("localization.yaml", "overrides.json"):
        a, b = ((run / "params" / f).read_text().replace(run.name, "run") for run in (plain, exact))
        assert a == b and "moved" not in a
    moved = json.loads((given_ndt(tmp_path, "y_1", monkeypatch) / "params" / "overrides.json").read_text())
    assert "moved by the initial offset y_1" in json.dumps(moved)


def test_a_config_without_one_initial_pose_is_a_failure(tmp_path):
    run = given_glim(tmp_path, "x_2")
    path = run / "config" / "config_odometry_localization_cpu.json"
    path.write_text(path.read_text().replace("init_T_world_imu", "other"))
    assert bench_init.main(["ref", "x_2", "glim", str(run)]) == 1 and not (run / "init_ref.json").exists()


# ---- argv of bench_run.sh and sim_benchmark.sh ----
def writes_pose(harness, method):
    """The python3 of the harness only logs the tools' arguments; write what `ref` reads."""
    path = harness.repo.parent / "bin" / "python3"
    text = path.read_text()
    odo = '"$3/config_odometry_localization_cpu.json"'
    text = text.replace('mkdir -p "$3"; echo', f'mkdir -p "$3"; echo \'"init_T_world_imu": [2,0,0,0,0,0,1]\' > {odo}; echo')
    yaml = "".join(f"    initial_pose_{k}: {v}\\n" for k, v in zip(bench_init.FIELDS, (2.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)))
    path.write_text(text.replace('mkdir -p "$dest"; echo', f'mkdir -p "$dest"; printf \'{yaml}\' > "$dest/localization.yaml"; echo'))


@pytest.mark.parametrize("method,file,before", [("glim", "ros_config", []), ("lidarloc", "bench_params", ["--map", "{rec}/map_export.pcd"]),
                                                ("lidarloc_noimu", "bench_params", ["--map", "{rec}/map_export.pcd", "--no-imu"])])
def test_bench_run_passes_the_case_on_and_records_the_pose(rec, harness, method, file, before):  # noqa: F811
    drop_maps(rec)
    writes_pose(harness, method)
    args = rec.parent / "stubs" / f"{file}.args"
    done, base = harness(method, offset="x_2")
    assert done.returncode == 0, done.stderr
    before = [b.format(rec=rec) for b in before]
    assert args.read_text().split() == before + ["--init-offset", "x_2"]
    assert base == rec / "bench" / "offsets" / "x_2" / method / "run1" and (base / "resources.json").exists()
    assert json.loads((base / "init_ref.json").read_text()) == {"case": "x_2", "pose": [2, 0, 0, 0, 0, 0, 1]}
    done, _ = harness(method)  # a run without an offset in this directory
    assert done.returncode == 2 and not (rec / "bench" / method).exists()
    shutil.rmtree(rec / "bench" / "offsets")
    done, base = harness(method)
    assert done.returncode == 0 and args.read_text().split() == before and not (base / "init_ref.json").exists()
    kept = (base / "resources.json").read_text()
    done, _ = harness(method, offset="x_2")
    assert done.returncode == 2 and "without an initial offset" in done.stderr
    assert (base / "resources.json").read_text() == kept and not (rec / "bench" / "offsets").exists()


def test_bench_run_refuses_a_map_with_an_offset_and_an_unknown_case(rec, harness):  # noqa: F811
    for kwargs in ({"variant": "walls", "offset": "x_2"}, {"gt": rec / "traj_gt.txt", "offset": "x_2"}, {"offset": "x_9"}):
        done, _ = harness("glim", **kwargs)
        assert done.returncode == 2 and not (rec / "bench" / "offsets").exists()


def test_the_session_runs_every_case_with_every_method(session):  # noqa: F811
    done, log, stubs = session("t", "2", SIM_BENCH_INIT_OFFSETS="y_1", STUB_FAIL_ON="lidarloc 1 --init-offset y_1")
    assert done.returncode == 1 and "FAILED: lidarloc on y_1, run 1" in done.stderr
    runs = [line.split("/ws/out/t ")[1] for line in log if "bench_run.sh" in line]
    assert runs == [f"{m} {k} --init-offset {c}" for k in (1, 2) for c in ("exact", "y_1") for m in ("glim", "lidarloc", "lidarloc_noimu")]
    loads = [line.split("bench_maps.py")[1] for line in log if 'bench_maps.py "$@"' in line and " load " in line]
    assert len(loads) == 11 and " glim 1 exact " in loads[0]
    host = json.loads((stubs / "host.json").read_text())
    assert host["init_offsets"] == ["exact", "y_1"] and "variants" not in host
    assert (stubs / "compare_args.txt").read_text().split()[-1] == "--offsets"


def test_an_empty_list_is_the_session_without_offsets(session):  # noqa: F811
    _, plain, _ = session("t", "1")
    done, log, stubs = session("t", "1", SIM_BENCH_INIT_OFFSETS="")
    assert done.returncode == 0 and short(log) == short(plain) and not any("offset" in line for line in log)


@pytest.mark.parametrize("args,value", [(("t", "1"), "x_9"), (("t", "1"), "x_2,"), (("t", "1", "walls"), "x_2")])
def test_a_bad_list_or_maps_stop_before_anything_runs(session, args, value):  # noqa: F811
    done, log, _ = session(*args, SIM_BENCH_INIT_OFFSETS=value)
    assert done.returncode == 2 and log == []


# ---- compare_methods.py --offsets ----
MS = 1000000
METHODS = ("glim", "lidarloc")
RUNS = ("run1", "run2", "run3")


def bench_of(tmp_path, cases=("exact", "x_2"), bad=None, **host):
    """bad: {(case, method, run): kwargs for make_run}; 0.01 m per 0.01 s along x, 40 s of clouds."""
    import test_compare_methods as tc

    tc.write_gt(tmp_path / "gt.txt", 60)
    row = "0 0 1 0 0 0 1".split()
    for c in cases:
        for m in METHODS:
            for r in RUNS:
                run = tmp_path / "bench" / "offsets" / c / m / r
                tc.make_run(run, **dict({"n": 401}, **(bad or {}).get((c, m, r), {})))
                (run / "init_ref.json").write_text(json.dumps({"case": c, "pose": [float(v) for v in bench_init.offset_row(row, c)]}))
    loads = [tc.load_entry(c, m, r) for r in RUNS for c in cases for m in METHODS]
    tc.write_host(tmp_path, loads, **dict({"runs": 3, "methods": list(METHODS), "init_offsets": list(cases)}, **host))
    return ["--offsets", "--bench", str(tmp_path / "bench"), "--gt", str(tmp_path / "gt.txt")]


def report(tmp_path):
    return json.loads((tmp_path / "bench" / "benchmark_offsets.json").read_text())


def off_until(k, dx=2.0):
    """A pose that is dx off for the clouds before k."""
    return lambda i: (0.1 * i + (dx if i < k else 0.0), 0, 1, 0, 0, 0, 1)


@pytest.fixture
def compare():
    pytest.importorskip("evo")
    import compare_methods

    return compare_methods


def test_offsets_table_and_valid_session(tmp_path, compare, capsys):
    bad = {("x_2", "glim", "run1"): {"pose": off_until(5)}, ("x_2", "glim", "run3"): {"pose": off_until(90)},
           ("x_2", "lidarloc", "run1"): {"pose": off_until(999)}, ("x_2", "lidarloc", "run2"): {"pose": lambda i: None},
           ("x_2", "lidarloc", "run3"): {"pose": off_until(5), "node_exited": True}}
    assert compare.main(bench_of(tmp_path, bad=bad)) == 0
    out = capsys.readouterr().out
    assert "| x_2 | glim_localization | 3 | 3 recovered | 0.5 (0.0 to 9.0) | - | 0.00 | 0.816 |" in out
    assert "| x_2 | lidar_localization_ros2 NDT (IMU, default) | 3 | 1 wrong, 1 stopped, 1 no_pose | n/a [0 of 3 runs] | 40.0 (150) | n/a | 0.000 |" in out
    assert "| exact | glim_localization | 3 | 3 recovered | 0.0 | - | 0.00 | 1.000 |" in out and "Session: valid" in out
    found = report(tmp_path)
    assert found["session_valid"] is True and list(found["init_offsets"]) == ["exact", "x_2"]
    assert found["shifted_control"]["ok"] is True and found["shifted_control"]["recovery_shift_0p5m"] == "wrong"
    run = found["cells"]["x_2/lidarloc"]["runs"]["run1"]
    assert (run["recovery"], run["settled_at_s"]) == ("wrong", None) and run["final_error_m"] == pytest.approx(2.0)


@pytest.mark.parametrize("kwargs, want, settled", [
    ({"pose": off_until(250)}, "recovered", 25.0), ({"pose": off_until(251)}, "wrong", 25.1),
    ({"pose": lambda i: (0.1 * i + 0.1 - 1e-6, 0, 1, 0, 0, 0, 1)}, "recovered", 0.0),
    ({"pose": lambda i: (0.1 * i + 0.101, 0, 1, 0, 0, 0, 1)}, "wrong", None),
    ({"pose": lambda i: (0.1 * i, 0, 1, 0, 0, 0.0096, 0.99995)}, "wrong", None),  # 1.1 deg
    ({"pose": lambda i: (0.1 * i, 0, 1, 0, 0, 0.0078, 0.99997)}, "recovered", 0.0),  # 0.9 deg
    ({"pose": lambda i: off_until(5)(i) if i != 300 else (99, 0, 1, 0, 0, 0, 1)}, "wrong", 30.1),  # lost again later
    ({"pose": lambda i: None if i == 0 else (float("nan") if i < 9 else 0.1 * i, 0, 1, 0, 0, 0, 1)}, "recovered", 0.9),
    ({"pose": lambda i: None if i % 5 == 2 else off_until(5)(i)}, "incomplete", 0.5),
    ({"pose": lambda i: None if i < 100 else off_until(0)(i)}, "recovered", 10.0),
    ({"pose": lambda i: off_until(0)(i) if i < 391 else None}, "recovered", 0.0),  # the gap of 1.0 s is allowed
    ({"pose": lambda i: off_until(0)(i) if i < 390 else None}, "stopped", 0.0),
    ({"node_exited": True}, "stopped", 0.0), ({"pose": lambda i: off_until(0)(i) if i == 7 else None}, "no_pose", None)])
def test_the_recovery_of_a_run(tmp_path, compare, kwargs, want, settled):
    bad = {("x_2", "glim", "run1"): kwargs}
    assert compare.main(bench_of(tmp_path, bad=bad)) == 0
    run = report(tmp_path)["cells"]["x_2/glim"]["runs"]["run1"]
    assert run["recovery"] == want
    assert run["settled_at_s"] == (None if settled is None else pytest.approx(settled))


@pytest.mark.parametrize("pose, want, last, count, row", [
    (lambda i: off_until(5)(i) if i != 300 else (99, 0, 1, 0, 0, 0, 1), "wrong", 30.0, 1, "30.0 (1)"),  # a late single blip
    (off_until(999), "wrong", 40.0, 150, "40.0 (150)"),  # a wrong convergence
    (lambda i: None if i < 260 else off_until(0)(i), "wrong", None, 0, "none (0)"),  # a late first pose, none bad
    (off_until(251), "wrong", 25.0, 0, "25.0 (0)"), (off_until(252), "wrong", 25.1, 1, "25.1 (1)"),
    (off_until(5), "recovered", 0.4, 0, "-"), (off_until(0), "recovered", None, 0, "-")])
def test_a_late_blip_can_be_told_from_a_wrong_convergence(tmp_path, compare, capsys, pose, want, last, count, row):
    assert compare.main(bench_of(tmp_path, bad={("x_2", "glim", "run1"): {"pose": pose}})) == 0
    run = report(tmp_path)["cells"]["x_2/glim"]["runs"]["run1"]
    assert (run["recovery"], run["bad_after_25s"]) == (want, count)
    assert run["last_bad_s"] == (None if last is None else pytest.approx(last))
    line = next(x for x in capsys.readouterr().out.splitlines() if x.startswith("| x_2 | glim_localization |"))
    assert line.split(" | ")[5] == row


def test_a_shifted_control_that_is_not_wrong_fails_the_session(tmp_path, compare, capsys, monkeypatch):
    real = compare.recovery

    def blind(*args, shift=(0.0, 0.0, 0.0), **kwargs):
        return real(*args, **kwargs)  # does not see the shift

    args = bench_of(tmp_path)
    monkeypatch.setattr(compare, "recovery", blind)
    assert compare.main(args) == 1
    control = report(tmp_path)["shifted_control"]
    assert control["ok"] is False and control["recovery_shift_0p5m"] == "recovered"
    assert "Shifted control (glim, exact): FAILED" in capsys.readouterr().out


def test_a_run_with_another_pose_or_without_the_record_is_an_error(tmp_path, compare, capsys):
    args = bench_of(tmp_path)
    ref = tmp_path / "bench" / "offsets" / "x_2" / "lidarloc" / "run2" / "init_ref.json"
    ref.write_text(json.dumps({"case": "x_2", "pose": [2.001, 0, 1, 0, 0, 0, 1]}))
    assert compare.main(args) == 1
    assert "ERROR x_2/lidarloc/run2: init_ref.json" in capsys.readouterr().out
    assert report(tmp_path)["cells"]["x_2/lidarloc"]["runs"]["run2"]["recovery"] == "error"
    assert "NOT COMPLETE" in (tmp_path / "bench" / "benchmark_offsets.md").read_text()
    os.remove(ref)
    assert compare.main(args) == 1


def test_the_control_decides_and_a_missing_run_is_seen(tmp_path, compare):
    args = bench_of(tmp_path, bad={("exact", "lidarloc", "run1"): {"pose": off_until(999, 0.2)}})
    assert compare.main(args) == 3  # only `exact` decides
    assert report(tmp_path)["session_invalid_reasons"] == ["exact/lidarloc/run1: inaccurate"]
    args = bench_of(tmp_path)
    shutil.rmtree(tmp_path / "bench" / "offsets" / "x_2")  # a whole case that host.json lists
    assert compare.main(args) == 1 and "x_2/glim" in report(tmp_path)["cells"]
    args = bench_of(tmp_path, cases=("exact",), init_offsets=None)
    shutil.rmtree(tmp_path / "bench" / "offsets" / "x_2", ignore_errors=True)
    assert compare.main(args) == 3


def test_runs_of_two_kinds_in_one_bench_are_refused(tmp_path, compare, capsys):
    args = bench_of(tmp_path)
    assert compare.main(args) == 0
    for other in ("glim", "maps"):
        (tmp_path / "bench" / other).mkdir()
        assert compare.main(args) == 2 and not (tmp_path / "bench" / "benchmark_offsets.md").exists()
        (tmp_path / "bench" / other).rmdir()
    assert compare.main(args[1:]) == 2 and compare.main(["--maps"] + args[1:]) == 2
    args = bench_of(tmp_path, init_offsets=["exact"])  # a case that the session did not list
    assert compare.main(args) == 2 and "x_2" in capsys.readouterr().err
