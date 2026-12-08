#!/usr/bin/env python3
"""GPU evidence of the benchmark method glim_gpu (scripts/sim_benchmark.sh with SIM_BENCH_GPU=1, docs/benchmark.md).

  bench_gpu.py sample <file>                      until SIGTERM
  bench_gpu.py finish <run dir>
  bench_gpu.py host   <out> <image> <image id> <allowed names> <allowed seen>

Runs in the CUDA image (service loc-cuda, or dev-jetson on a Jetson). Standard library and nvidia-smi only; no UUID or
host name is stored. Two sources, recorded as "source" in every sample and in the "gpu" record:
- "nvidia-smi" (a desktop or server GPU): the device memory and utilization, the sum over the GPUs.
- "tegra" (a Jetson, whose nvidia-smi shows `[N/A]` for the memory): chosen automatically when the memory.used of
  nvidia-smi is not a number and a sysfs GPU load node (/sys/devices/platform/*/*.gpu/load, 0..1000) exists. The load
  is the utilization (per mille / 10), the memory is the SYSTEM memory used (MemTotal - MemAvailable of /proc/meminfo;
  the GPU shares it), and the GPU clock (devfreq cur_freq) and the gpu-thermal temperature are read as well.
- sample writes one JSON line per sample of the device: `before` at the start (bench_run.sh waits for it, then
  starts the node), `run` at 1 Hz, and `after` at SIGTERM (bench_run.sh sends it when the node is gone).
- finish adds "gpu" to resources.json. nvidia-smi: device memory before, peak, after, peak minus before;
  utilization_before. It requires: node.log says `odometry backend: gpu`, the memory rose by MIN_RISE_MIB, at least
  MIN_SAMPLES samples, the memory after the run within MAX_DRIFT_MIB of before, and a utilization before of at most
  MAX_UTILIZATION. tegra: the proof is node.log (`odometry backend: gpu`), a GPU load above 0 in at least one `run`
  sample, MIN_SAMPLES and the utilization before; the system memory (system_memory_*_mib), the GPU clock (min/max of
  the run samples) and the highest gpu-thermal temperature are REPORTED ONLY, never a condition.
  Otherwise it removes resources.json, so the run does not exist (exit 1).
- host adds "gpu" to bench/host.json (the GPUs, CUDA, the image, the processes of SIM_BENCH_GPU_ALLOW, the source and,
  on a Jetson, the GPU clock range).
"""
import argparse
import csv
import glob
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
SYSROOT = os.environ.get("BENCH_GPU_SYSROOT", "")  # prefix of /sys and /proc; the variable is for tests


def nvidia_smi(query):
    """The rows of a --query-... of nvidia-smi."""
    out = subprocess.run(["nvidia-smi", query, "--format=csv,noheader,nounits"], check=True, timeout=30,
                         capture_output=True, text=True).stdout
    return list(csv.reader(out.splitlines(), skipinitialspace=True))


def number(text):
    """None for what the driver does not report ("[N/A]")."""
    return int(text) if text.strip().isdigit() else None


def sysfs(pattern):
    """The paths of a glob below SYSROOT, sorted."""
    return sorted(glob.glob(SYSROOT + pattern))


def read_text(path):
    with open(path) as handle:
        return handle.read().strip()


def tegra_load_path():
    """The GPU load node of a Jetson (found by glob, the bus name differs), or None."""
    found = sysfs("/sys/devices/platform/*/*.gpu/load")
    return found[0] if found else None


def tegra_freq(name):
    """The devfreq entry of the GPU (its name ends in `.gpu`): cur_freq, min_freq or max_freq in Hz, or None."""
    for path in sysfs(f"/sys/class/devfreq/*.gpu/{name}"):
        try:
            return int(read_text(path))
        except (OSError, ValueError):
            pass
    return None


def tegra_temp_c():
    """The highest gpu-thermal temperature in Celsius, or None."""
    temps = []
    for zone in sysfs("/sys/class/thermal/thermal_zone*"):
        try:
            if read_text(os.path.join(zone, "type")) == "gpu-thermal":
                temps.append(int(read_text(os.path.join(zone, "temp"))) / 1000.0)
        except (OSError, ValueError):
            pass
    return max(temps) if temps else None


def system_memory_used_mib():
    """MemTotal - MemAvailable of /proc/meminfo in MiB (the Jetson GPU shares the system memory)."""
    values = {}
    for line in read_text(SYSROOT + "/proc/meminfo").splitlines():
        name, _, rest = line.partition(":")
        values[name] = int(rest.split()[0])  # kB
    return (values["MemTotal"] - values["MemAvailable"]) // 1024


def system_memory_total_mib():
    for line in read_text(SYSROOT + "/proc/meminfo").splitlines():
        if line.startswith("MemTotal:"):
            return int(line.split()[1]) // 1024
    return None


def is_tegra(rows):
    """A Jetson: the nvidia-smi memory is not a number and a GPU load node exists (else the nvidia-smi path and its error)."""
    return bool(rows) and any(number(used) is None for used, _ in rows) and tegra_load_path() is not None


def take_sample(kind):
    rows = nvidia_smi("--query-gpu=memory.used,utilization.gpu")
    if is_tegra(rows):
        load = int(read_text(tegra_load_path()))  # per mille; an unreadable node is an error, there is no evidence without it
        return {"kind": kind, "source": "tegra", "system_memory_mib": system_memory_used_mib(), "gpu_load_permille": load,
                "utilization": load / 10.0, "gpu_clock_hz": tegra_freq("cur_freq"), "gpu_temp_c": tegra_temp_c()}
    memory = [int(used) for used, _ in rows]  # without the memory there is no evidence: an error
    if not memory:
        raise RuntimeError("nvidia-smi shows no GPU")
    utilization = [number(u) for _, u in rows]
    return {"kind": kind, "source": "nvidia-smi", "memory_mib": sum(memory),
            "utilization": None if None in utilization else sum(utilization)}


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
    sources = {r.get("source") for r in rows}
    if len(sources) != 1 or sources - {"nvidia-smi", "tegra"}:
        raise RuntimeError(f"the GPU samples have the sources {sorted(map(str, sources))}")
    tegra = sources == {"tegra"}
    problems = []
    if not re.search(r"odometry backend: gpu\b", log):
        problems.append("node.log has no `odometry backend: gpu`")
    if len(runs) < MIN_SAMPLES:
        problems.append(f"{len(runs)} GPU samples (at least {MIN_SAMPLES})")
    utilization = rows[0]["utilization"]
    if utilization is None or utilization > MAX_UTILIZATION:
        problems.append(f"the GPU utilization before the run is {utilization} % (at most {MAX_UTILIZATION})")
    if tegra:
        record = tegra_record(rows, runs, problems)
    else:
        before, after = rows[0]["memory_mib"], rows[-1]["memory_mib"]
        peak = max((r["memory_mib"] for r in runs), default=before)
        if peak - before < MIN_RISE_MIB:
            problems.append(f"the GPU memory rose by {peak - before} MiB (at least {MIN_RISE_MIB})")
        if abs(after - before) > MAX_DRIFT_MIB:
            problems.append(f"the GPU memory is {before} MiB before and {after} MiB after the run: another process uses it")
        record = {"backend": "gpu", "source": "nvidia-smi", "before_mib": before, "peak_mib": peak, "after_mib": after,
                  "peak_delta_mib": peak - before, "utilization_before": utilization}
    if problems:
        raise RuntimeError("; ".join(problems))
    return record


def tegra_record(rows, runs, problems):
    """The record of a Jetson run. The load is the proof; memory, clock and temperature are reported only."""
    load = max((r["gpu_load_permille"] for r in runs), default=0)
    if load <= 0:
        problems.append("the GPU load of the run samples is 0 (above 0 in at least one)")
    before, after = rows[0]["system_memory_mib"], rows[-1]["system_memory_mib"]
    peak = max((r["system_memory_mib"] for r in runs), default=before)
    clocks = [r["gpu_clock_hz"] for r in runs if r.get("gpu_clock_hz") is not None]
    temps = [r["gpu_temp_c"] for r in rows if r.get("gpu_temp_c") is not None]
    return {"backend": "gpu", "source": "tegra", "utilization_before": rows[0]["utilization"], "gpu_load_peak_percent": load / 10.0,
            "gpu_clock_min_hz": min(clocks, default=None), "gpu_clock_max_hz": max(clocks, default=None),
            "gpu_temp_max_c": max(temps, default=None), "system_memory_before_mib": before, "system_memory_peak_mib": peak,
            "system_memory_after_mib": after, "system_memory_peak_delta_mib": peak - before}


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
    rows = nvidia_smi("--query-gpu=name,driver_version,memory.total,memory.used,utilization.gpu")
    gpus = [{"name": name, "driver_version": driver, "memory_total_mib": number(mem), "memory_used_mib": number(used),
             "utilization_percent": number(util)} for name, driver, mem, used, util in rows]
    try:
        nvcc = subprocess.run(["nvcc", "--version"], check=False, capture_output=True, text=True).stdout
    except OSError:
        nvcc = ""
    cuda = re.search(r"release ([\d.]+)", nvcc)
    host["gpu"] = {"gpus": gpus, "cuda": cuda.group(1) if cuda else None, "image": image, "image_id": image_id,
                   "allowed_processes": allowed_processes(allow, seen)}
    if is_tegra([(used, util) for _, _, _, used, util in rows]):  # a Jetson: its GPU is not in nvidia-smi's numbers
        host["gpu"].update({"source": "tegra", "gpu_clock_min_hz": tegra_freq("min_freq"), "gpu_clock_max_hz": tegra_freq("max_freq"),
                            "system_memory_total_mib": system_memory_total_mib()})
    else:
        host["gpu"]["source"] = "nvidia-smi"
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
