#!/usr/bin/env python3
"""GPU evidence of the benchmark method glim_gpu (scripts/sim_benchmark.sh with SIM_BENCH_GPU=1, docs/benchmark.md).

  bench_gpu.py sample <file>                      until SIGTERM
  bench_gpu.py finish <run dir>
  bench_gpu.py host   <out> <image> <image id> <allowed names> <allowed seen>

Runs in the CUDA image (service loc-cuda). Standard library and nvidia-smi only; no UUID or host name is stored.
- sample writes one JSON line per sample of the device (memory and utilization, the sum over the GPUs): `before` at
  the start (bench_run.sh waits for it, then starts the node), `run` at 1 Hz, and `after` at SIGTERM (bench_run.sh
  sends it when the node is gone).
- finish adds "gpu" to resources.json (device memory before, peak, after, peak minus before; utilization_before).
  It requires: node.log says `odometry backend: gpu`, the memory rose by MIN_RISE_MIB, at least MIN_SAMPLES samples,
  the memory after the run within MAX_DRIFT_MIB of before, and a utilization before of at most MAX_UTILIZATION.
  Otherwise it removes resources.json, so the run does not exist (exit 1).
- host adds "gpu" to bench/host.json (the GPUs, CUDA, the image, the processes of SIM_BENCH_GPU_ALLOW).
"""
import argparse
import csv
import json
import os
import re
import signal
import subprocess
import sys
import time

from bench_maps import write_json

MIN_RISE_MIB = 64  # less than a CUDA context
MAX_DRIFT_MIB = 64
MIN_SAMPLES = 10
MAX_UTILIZATION = 5  # percent, before the run


def nvidia_smi(query):
    """The rows of a --query-... of nvidia-smi."""
    out = subprocess.run(["nvidia-smi", query, "--format=csv,noheader,nounits"], check=True, timeout=30,
                         capture_output=True, text=True).stdout
    return list(csv.reader(out.splitlines(), skipinitialspace=True))


def number(text):
    """None for what the driver does not report ("[N/A]")."""
    return int(text) if text.strip().isdigit() else None


def take_sample(kind):
    rows = nvidia_smi("--query-gpu=memory.used,utilization.gpu")
    memory = [int(used) for used, _ in rows]  # without the memory there is no evidence: an error
    if not memory:
        raise RuntimeError("nvidia-smi shows no GPU")
    utilization = [number(u) for _, u in rows]
    return {"kind": kind, "memory_mib": sum(memory), "utilization": None if None in utilization else sum(utilization)}


def sample(path, interval=1.0):
    stop = []
    signal.signal(signal.SIGTERM, lambda *_: stop.append(True))
    with open(path, "w") as handle:
        def add(kind):
            handle.write(json.dumps(take_sample(kind)) + "\n")
            handle.flush()
        add("before")
        while not stop:
            add("run")
            time.sleep(interval)
        add("after")


def evidence(run_dir):
    """The "gpu" record of a run; RuntimeError when the run does not prove that the GPU module ran, alone."""
    with open(os.path.join(run_dir, "gpu_samples.jsonl")) as handle:
        rows = [json.loads(line) for line in handle]
    with open(os.path.join(run_dir, "node.log"), errors="replace") as handle:
        log = handle.read()
    kinds = [r["kind"] for r in rows]
    if kinds[:1] != ["before"] or kinds[-1:] != ["after"] or kinds.count("after") != 1:
        raise RuntimeError("the GPU samples are not complete")
    runs = rows[1:-1]
    before, after = rows[0]["memory_mib"], rows[-1]["memory_mib"]
    peak = max((r["memory_mib"] for r in runs), default=before)
    problems = []
    if not re.search(r"odometry backend: gpu\b", log):
        problems.append("node.log has no `odometry backend: gpu`")
    if peak - before < MIN_RISE_MIB:
        problems.append(f"the GPU memory rose by {peak - before} MiB (at least {MIN_RISE_MIB})")
    if len(runs) < MIN_SAMPLES:
        problems.append(f"{len(runs)} GPU samples (at least {MIN_SAMPLES})")
    if abs(after - before) > MAX_DRIFT_MIB:
        problems.append(f"the GPU memory is {before} MiB before and {after} MiB after the run: another process uses it")
    utilization = rows[0]["utilization"]
    if utilization is None or utilization > MAX_UTILIZATION:
        problems.append(f"the GPU utilization before the run is {utilization} % (at most {MAX_UTILIZATION})")
    if problems:
        raise RuntimeError("; ".join(problems))
    return {"backend": "gpu", "before_mib": before, "peak_mib": peak, "after_mib": after, "peak_delta_mib": peak - before,
            "utilization_before": utilization}


def finish(run_dir):
    path = os.path.join(run_dir, "resources.json")
    try:
        with open(path) as handle:
            data = json.load(handle)
        data["gpu"] = evidence(run_dir)
        write_json(path, data)
    except BaseException:
        if os.path.exists(path):
            os.remove(path)
        raise


def allowed_processes(allow, seen):
    """allow: name,name; seen: name=MiB,name=MiB (what the host's nvidia-smi listed; MiB may be "[N/A]")."""
    memory = {name: [] for name in allow.split(",") if name}
    for item in seen.split(",") if seen else []:
        name, used = item.split("=")
        memory[name].append(number(used))
    return [{"name": name, "seen": bool(m), "used_memory_mib": sum(m) if m and None not in m else None}
            for name, m in memory.items()]


def add_host(out, image, image_id, allow, seen):
    path = os.path.join(out, "bench", "host.json")
    with open(path) as handle:
        host = json.load(handle)
    gpus = [{"name": name, "driver_version": driver, "memory_total_mib": number(mem), "memory_used_mib": number(used),
             "utilization_percent": number(util)} for name, driver, mem, used, util in
            nvidia_smi("--query-gpu=name,driver_version,memory.total,memory.used,utilization.gpu")]
    try:
        nvcc = subprocess.run(["nvcc", "--version"], check=False, capture_output=True, text=True).stdout
    except OSError:
        nvcc = ""
    cuda = re.search(r"release ([\d.]+)", nvcc)
    host["gpu"] = {"gpus": gpus, "cuda": cuda.group(1) if cuda else None, "image": image, "image_id": image_id,
                   "allowed_processes": allowed_processes(allow, seen)}
    write_json(path, host)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="command", required=True)
    for name, names in (("sample", ["file"]), ("finish", ["run_dir"]), ("host", ["out", "image", "image_id", "allow", "seen"])):
        cmd = sub.add_parser(name)
        for arg in names:
            cmd.add_argument(arg)
    args = parser.parse_args(argv)
    try:
        if args.command == "sample":
            sample(args.file, float(os.environ.get("BENCH_GPU_INTERVAL", "1")))  # the variable is for tests
        elif args.command == "finish":
            finish(args.run_dir)
        else:
            add_host(args.out, args.image, args.image_id, args.allow, args.seen)
    except (OSError, RuntimeError, ValueError, KeyError, TypeError, AttributeError, subprocess.SubprocessError) as error:
        print(f"bench_gpu: FAIL: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
