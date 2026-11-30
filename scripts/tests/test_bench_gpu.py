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
    assert bench_gpu.take_sample("run") == {"kind": "run", "memory_mib": 620, "utilization": 13}
    stub_smi(monkeypatch, tmp_path, "500, [N/A]\\n")
    assert bench_gpu.take_sample("run") == {"kind": "run", "memory_mib": 500, "utilization": None}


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
                handle.write(json.dumps({"kind": kind, "memory_mib": memory, "utilization": utilization}) + "\n")
    (tmp_path / "node.log").write_text(log)
    (tmp_path / "resources.json").write_text(json.dumps({"pid": 1}))
    return str(tmp_path)


def test_finish_adds_the_record_and_keeps_the_rest(tmp_path):
    assert bench_gpu.main(["finish", run_dir(tmp_path)]) == 0
    assert json.loads((tmp_path / "resources.json").read_text()) == {"pid": 1, "gpu": {
        "backend": "gpu", "before_mib": 500, "peak_mib": 900, "after_mib": 510, "peak_delta_mib": 400,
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
        "gpus": [{"name": "Some GPU", "driver_version": "1.2.3", "memory_total_mib": 8192, "memory_used_mib": 10,
                  "utilization_percent": None}],
        "cuda": None, "image": "cuda", "image_id": "sha256:abc", "allowed_processes": [
            {"name": "a", "seen": False, "used_memory_mib": None}, {"name": "b", "seen": True, "used_memory_mib": 158},
            {"name": "c", "seen": True, "used_memory_mib": None}]}}
