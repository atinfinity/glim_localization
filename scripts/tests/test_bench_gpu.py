import json
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "sim", "scripts"))
import bench_gpu  # noqa: E402


def stub_smi(monkeypatch, tmp_path, text):
    """nvidia-smi on PATH that prints text for every query, and no nvcc."""
    path = tmp_path / "bin" / "nvidia-smi"
    path.parent.mkdir(exist_ok=True)
    path.write_text(f"#!/bin/sh\nprintf '{text}'\n")
    path.chmod(0o755)
    monkeypatch.setenv("PATH", str(path.parent))


def test_a_sample_is_the_sum_over_the_gpus(monkeypatch, tmp_path):
    stub_smi(monkeypatch, tmp_path, "500, 3\\n120, 10\\n")
    assert bench_gpu.take_sample("run") == {"kind": "run", "source": "nvidia-smi", "memory_mib": 620, "utilization": 13}
    stub_smi(monkeypatch, tmp_path, "500, [N/A]\\n")
    assert bench_gpu.take_sample("run") == {"kind": "run", "source": "nvidia-smi", "memory_mib": 500, "utilization": None}


@pytest.mark.parametrize("text", ["", "[N/A], 3\\n", "No devices were found\\n"])
def test_a_sample_without_the_memory_is_an_error(monkeypatch, tmp_path, text):
    stub_smi(monkeypatch, tmp_path, text)
    assert bench_gpu.main(["sample", str(tmp_path / "samples")]) == 1


def test_the_sampler_writes_before_run_and_after(monkeypatch, tmp_path):
    handlers, slept = {}, []
    monkeypatch.setattr(bench_gpu.signal, "signal", lambda sig, handler: handlers.update({sig: handler}))
    monkeypatch.setattr(bench_gpu, "nvidia_smi", lambda query: [[str(len(slept)), "0"]])

    def sleep(seconds):
        slept.append(seconds)
        if len(slept) == 3:
            handlers[bench_gpu.signal.SIGTERM]()

    monkeypatch.setattr(bench_gpu.time, "sleep", sleep)
    bench_gpu.sample(str(tmp_path / "s"))
    rows = [json.loads(line) for line in open(tmp_path / "s")]
    assert [(r["kind"], r["memory_mib"]) for r in rows] == [("before", 0), ("run", 0), ("run", 1), ("run", 2), ("after", 3)]
    assert slept == [1.0] * 3


def run_dir(tmp_path, before=500, peak=900, after=510, samples=10, log="[INFO] odometry backend: gpu\n", kinds=None, utilization=3):
    rows = [("before", before)] + [("run", before)] * (samples - 1) + [("run", peak), ("after", after)]
    with open(tmp_path / "gpu_samples.jsonl", "w") as handle:
        for kind, memory in rows:
            if kinds is None or kind in kinds:
                handle.write(json.dumps({"kind": kind, "source": "nvidia-smi", "memory_mib": memory,
                                         "utilization": utilization}) + "\n")
    (tmp_path / "node.log").write_text(log)
    (tmp_path / "resources.json").write_text(json.dumps({"pid": 1}))
    return str(tmp_path)


def test_finish_adds_the_record_and_keeps_the_rest(tmp_path):
    assert bench_gpu.main(["finish", run_dir(tmp_path)]) == 0
    assert json.loads((tmp_path / "resources.json").read_text()) == {"pid": 1, "gpu": {
        "backend": "gpu", "source": "nvidia-smi", "before_mib": 500, "peak_mib": 900, "after_mib": 510, "peak_delta_mib": 400,
        "utilization_before": 3}}


@pytest.mark.parametrize("ok", [{"peak": 564}, {"after": 564}, {"after": 436}, {"utilization": 5}, {"utilization": 0}])
def test_finish_keeps_a_run_at_the_limits(tmp_path, ok):
    assert bench_gpu.main(["finish", run_dir(tmp_path, **ok)]) == 0


@pytest.mark.parametrize("bad, message", [
    ({"log": "odometry backend: cpu\n"}, "odometry backend"), ({"log": ""}, "odometry backend"),
    ({"peak": 563}, "rose by 63 MiB"), ({"samples": 9}, "9 GPU samples"),
    ({"utilization": 6}, "is 6 %"), ({"utilization": None}, "is None %"), ({"after": 565}, "another process"), ({"after": 435}, "another process"),
    ({"kinds": ("before", "run")}, "not complete"), ({"kinds": ("run", "after")}, "not complete")])
def test_each_rule_alone_removes_the_run(tmp_path, capsys, bad, message):
    assert bench_gpu.main(["finish", run_dir(tmp_path, **bad)]) == 1
    assert not (tmp_path / "resources.json").exists()
    assert message in capsys.readouterr().err


def test_host_adds_the_gpu_and_keeps_the_other_keys(monkeypatch, tmp_path):
    stub_smi(monkeypatch, tmp_path, "Some GPU, 1.2.3, 8192, 10, [N/A]\\n")
    (tmp_path / "bench").mkdir()
    (tmp_path / "bench" / "host.json").write_text(json.dumps({"cpu": "x", "images": {"a": "b"}}))
    assert bench_gpu.main(["host", str(tmp_path), "cuda", "sha256:abc", "a,b,c", "b=100,b=58,c=[N/A]"]) == 0
    assert json.loads((tmp_path / "bench" / "host.json").read_text()) == {"cpu": "x", "images": {"a": "b"}, "gpu": {
        "source": "nvidia-smi", "gpus": [{"name": "Some GPU", "driver_version": "1.2.3", "memory_total_mib": 8192, "memory_used_mib": 10,
                  "utilization_percent": None}],
        "cuda": None, "image": "cuda", "image_id": "sha256:abc", "allowed_processes": [
            {"name": "a", "seen": False, "used_memory_mib": None}, {"name": "b", "seen": True, "used_memory_mib": 158},
            {"name": "c", "seen": True, "used_memory_mib": None}]}}


# ---- a Jetson: nvidia-smi shows [N/A] for the memory; the load, the clock, the temperature and the memory come from sysfs ----
def fake_sysroot(tmp_path, load="0", meminfo=(8000000, 6000000), clock="1173000000", temp="45000", load_node=True):
    root = tmp_path / "sysroot"
    if load_node:
        (root / "sys/devices/platform/bus@0/17000000.gpu").mkdir(parents=True)
        (root / "sys/devices/platform/bus@0/17000000.gpu/load").write_text(load + "\n")
    (root / "sys/devices/platform/bus@0/17000000.bpmp").mkdir(parents=True, exist_ok=True)  # no load here
    (root / "sys/class/devfreq/17000000.gpu").mkdir(parents=True)
    for name, value in (("cur_freq", clock), ("min_freq", "306000000"), ("max_freq", "1173000000")):
        (root / "sys/class/devfreq/17000000.gpu" / name).write_text(value + "\n")
    for i, (kind, milli) in enumerate((("cpu-thermal", "70000"), ("gpu-thermal", temp))):
        zone = root / f"sys/class/thermal/thermal_zone{i}"
        zone.mkdir(parents=True)
        (zone / "type").write_text(kind + "\n")
        (zone / "temp").write_text(milli + "\n")
    (root / "proc").mkdir()
    (root / "proc/meminfo").write_text(f"MemTotal: {meminfo[0]} kB\nMemFree: 1 kB\nMemAvailable: {meminfo[1]} kB\n")
    return root


@pytest.fixture
def jetson(monkeypatch, tmp_path):
    stub_smi(monkeypatch, tmp_path, "[N/A], [N/A]\\n")
    root = fake_sysroot(tmp_path)
    monkeypatch.setattr(bench_gpu, "SYSROOT", str(root))
    return root


def test_tegra_is_chosen_only_for_na_memory_and_a_load_node(monkeypatch, tmp_path, jetson, capsys):
    sample = bench_gpu.take_sample("run")
    assert sample == {"kind": "run", "source": "tegra", "system_memory_mib": 1953, "gpu_load_permille": 0, "utilization": 0.0,
                      "gpu_clock_hz": 1173000000, "gpu_temp_c": 45.0}
    (jetson / "sys/devices/platform/bus@0/17000000.gpu/load").write_text("250\n")
    assert bench_gpu.take_sample("run")["utilization"] == 25.0
    # N/A memory without a load node: the nvidia-smi path and its error
    monkeypatch.setattr(bench_gpu, "SYSROOT", str(fake_sysroot(tmp_path / "other", load_node=False)))
    assert bench_gpu.main(["sample", str(tmp_path / "samples")]) == 1
    assert "invalid literal for int()" in capsys.readouterr().err  # the int() of the memory, as before
    # A number for the memory: nvidia-smi, even when a load node exists
    monkeypatch.setattr(bench_gpu, "SYSROOT", str(jetson))
    stub_smi(monkeypatch, tmp_path, "500, 3\\n")
    assert bench_gpu.take_sample("run")["source"] == "nvidia-smi"


def tegra_dir(tmp_path, loads=(0, 0, 40) + (0,) * 7, before_load=0, memory=(1000, 1800, 1010), log="[INFO] odometry backend: gpu\n",
              clocks=None, temps=None):
    rows = [("before", before_load)] + [("run", load) for load in loads] + [("after", 0)]
    last = len(rows) - 1
    with open(tmp_path / "gpu_samples.jsonl", "w") as handle:
        for i, (kind, load) in enumerate(rows):
            used = memory[0] if i == 0 else memory[2] if i == last else memory[1] if load else memory[0]
            handle.write(json.dumps({"kind": kind, "source": "tegra", "system_memory_mib": used, "gpu_load_permille": load,
                                     "utilization": load / 10.0, "gpu_clock_hz": 306000000 + 100 * i if clocks is None else clocks,
                                     "gpu_temp_c": 40.0 + i if temps is None else temps}) + "\n")
    (tmp_path / "node.log").write_text(log)
    (tmp_path / "resources.json").write_text(json.dumps({"pid": 1}))
    return str(tmp_path)


def test_tegra_evidence_is_the_log_and_a_load_above_zero(tmp_path):
    assert bench_gpu.main(["finish", tegra_dir(tmp_path)]) == 0
    assert json.loads((tmp_path / "resources.json").read_text()) == {"pid": 1, "gpu": {
        "backend": "gpu", "source": "tegra", "utilization_before": 0.0, "gpu_load_peak_percent": 4.0,
        "gpu_clock_min_hz": 306000100, "gpu_clock_max_hz": 306001000, "gpu_temp_max_c": 51.0,
        "system_memory_before_mib": 1000, "system_memory_peak_mib": 1800, "system_memory_after_mib": 1010,
        "system_memory_peak_delta_mib": 800}}


@pytest.mark.parametrize("ok", [{"memory": (1000, 1000, 1000)}, {"memory": (1000, 1000, 5000)}, {"memory": (5000, 100, 100)},
                               {"before_load": 50}, {"clocks": None, "temps": None}])
def test_tegra_memory_never_fails_a_run(tmp_path, ok):
    assert bench_gpu.main(["finish", tegra_dir(tmp_path, **ok)]) == 0


@pytest.mark.parametrize("bad, message", [
    ({"log": "odometry backend: cpu\n"}, "odometry backend"), ({"log": ""}, "odometry backend"),
    ({"loads": (0,) * 10}, "load of the run samples is 0"), ({"loads": (0, 0, 40)}, "3 GPU samples"),
    ({"before_load": 51}, "is 5.1 %")])  # 50 per mille (5 %) passes, see test_tegra_memory_never_fails_a_run
def test_tegra_each_rule_alone_removes_the_run(tmp_path, capsys, bad, message):
    assert bench_gpu.main(["finish", tegra_dir(tmp_path, **bad)]) == 1
    assert not (tmp_path / "resources.json").exists()
    assert message in capsys.readouterr().err


def test_a_load_only_before_the_run_is_no_proof(tmp_path):
    assert bench_gpu.main(["finish", tegra_dir(tmp_path, loads=(0,) * 10, before_load=50)]) == 1


def test_mixed_sources_are_refused(tmp_path, capsys):
    path = tegra_dir(tmp_path)
    rows = (tmp_path / "gpu_samples.jsonl").read_text().splitlines()
    rows[3] = json.dumps(dict(json.loads(rows[3]), source="nvidia-smi"))
    (tmp_path / "gpu_samples.jsonl").write_text("\n".join(rows) + "\n")
    assert bench_gpu.main(["finish", path]) == 1
    assert "sources" in capsys.readouterr().err


def test_host_on_a_jetson_does_not_fail_on_na_and_adds_the_facts(tmp_path, monkeypatch, jetson):
    stub_smi(monkeypatch, tmp_path, "Orin, 540.1, [N/A], [N/A], [N/A]\\n")
    (tmp_path / "bench").mkdir()
    (tmp_path / "bench" / "host.json").write_text(json.dumps({"cpu": "x"}))
    assert bench_gpu.main(["host", str(tmp_path), "cuda", "sha256:abc", "", ""]) == 0
    gpu = json.loads((tmp_path / "bench" / "host.json").read_text())["gpu"]
    assert gpu["gpus"] == [{"name": "Orin", "driver_version": "540.1", "memory_total_mib": None, "memory_used_mib": None,
                            "utilization_percent": None}]
    assert (gpu["source"], gpu["gpu_clock_min_hz"], gpu["gpu_clock_max_hz"], gpu["system_memory_total_mib"]) == (
        "tegra", 306000000, 1173000000, 7812)
