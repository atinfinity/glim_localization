"""Wrong initial poses of the benchmark: sim/scripts/bench_init.py, its callers and compare_methods.py --offsets."""
import json
import os
import shutil
import subprocess
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "sim", "scripts"))
import bench_init  # noqa: E402
from test_bench_maps import REPO, harness, rec  # noqa: E402,F401  (fixtures)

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
