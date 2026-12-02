#!/usr/bin/env python3
"""Wrong initial poses of the benchmark (SIM_BENCH_INIT_OFFSETS of scripts/sim_benchmark.sh, docs/benchmark.md).

  bench_init.py check <list>                              print the cases, `exact` (the control) first
  bench_init.py guard <out> <method> <run> [case]         exit 2 when the run does not belong to this session
  bench_init.py ref   <case> <method> <run dir>           write init_ref.json: the pose the node was given

CASES are a fixed subset of the `offsets` suite of sim/scripts/scenarios.py, with its names, values and meaning: the
ground truth pose moved along world x and y and rotated about world z. The choice was made before any run
(docs/benchmark.md). `all` is the whole set. ros_config.py and bench_params.py (--init-offset) use offset_row for every
method; ref reads the pose back from the file the node is launched with, and scripts/compare_methods.py checks it.
Standard library only (runs in the dev and the baseline image and on the host). Exit 2: bad arguments or a mixed session.
"""
import json
import math
import os
import re
import sys

CASES = {  # name: (dx [m], dy [m], yaw [deg])
    "exact": (0.0, 0.0, 0.0),
    "x_0p5": (0.5, 0.0, 0.0),
    "x_2": (2.0, 0.0, 0.0),
    "y_1": (0.0, 1.0, 0.0),
    "yaw_30": (0.0, 0.0, 30.0),
    "cross_x0p5_yaw10": (0.5, 0.0, 10.0),
}
METHODS = ("glim", "glim_gpu", "glim_m2", "glim_r", "glim_k", "lidarloc", "lidarloc_noimu")
FIELDS = ("x", "y", "z", "qx", "qy", "qz", "qw")


class SetupError(Exception):
    """Bad arguments, or runs that do not belong together (exit 2)."""


def offset_row(row, case):
    """The 7 pose fields of a TUM row as text: unchanged for `exact`, else moved like scenarios.offset_pose."""
    if case not in CASES:
        raise SetupError(f"unknown initial offset {case!r} (known: {', '.join(CASES)})")
    if case == "exact":
        return list(row)
    dx, dy, yaw = CASES[case]
    x, y, z, qx, qy, qz, qw = (float(v) for v in row)
    s, c = math.sin(math.radians(yaw) / 2.0), math.cos(math.radians(yaw) / 2.0)
    return [repr(v) for v in (x + dx, y + dy, z, c * qx - s * qy, c * qy + s * qx, c * qz + s * qw, c * qw - s * qz)]


def check(text):
    names = list(CASES) if text == "all" else text.split(",")
    for name in names:
        if name not in CASES:
            raise SetupError(f"unknown initial offset {name!r} (known: all, {', '.join(CASES)})")
    return ["exact"] + [n for n in dict.fromkeys(names) if n != "exact"]


def guard(out, method, run, case=None):
    """Runs of different sessions never share a bench directory: a run with an offset is refused beside runs without one
    (and the other way round) and when host.json does not list its case."""
    if method not in METHODS or not re.fullmatch(r"[1-9][0-9]*", run):
        raise SetupError(f"bad method {method!r} or run {run!r}")
    bench = os.path.join(out, "bench")
    host = {}
    if os.path.exists(os.path.join(bench, "host.json")):
        with open(os.path.join(bench, "host.json")) as handle:
            host = json.load(handle)
    listed = host.get("init_offsets")
    if case is None:
        if listed or os.path.isdir(os.path.join(bench, "offsets")):
            raise SetupError(f"{bench} is a session with initial offsets: a run without one is refused")
        return
    offset_row(["0"] * 6 + ["1"], case)
    other = [n for n in ("maps",) + METHODS if os.path.isdir(os.path.join(bench, n))]
    if other:
        raise SetupError(f"{bench} has runs without an initial offset ({', '.join(other)}): a run with one is refused")
    if host and case not in (listed or []):
        raise SetupError(f"{case} is not an initial offset of this session ({bench}/host.json: {listed or 'none'})")


def written_pose(method, run_dir):
    """The initial pose in the file the node of the run is launched with."""
    if method.startswith("glim"):
        name = f"config_odometry_localization_{'gpu' if method == 'glim_gpu' else 'cpu'}.json"
        with open(os.path.join(run_dir, "config", name)) as handle:
            found = re.findall(r'"init_T_world_imu"\s*:\s*\[([^\]]*)\]', handle.read())
        values = found[0].split(",") if len(found) == 1 else []
    else:
        with open(os.path.join(run_dir, "params", "localization.yaml")) as handle:
            text = handle.read()
        found = [re.findall(rf"^ *initial_pose_{k}: *(\S+) *$", text, re.M) for k in FIELDS]
        values = [f[0] for f in found if len(f) == 1]
    if len(values) != 7:
        raise RuntimeError(f"{run_dir}: no single initial pose in the file the node is launched with")
    return [float(v) for v in values]


def write_ref(case, method, run_dir):
    pose = written_pose(method, run_dir)
    with open(os.path.join(run_dir, "init_ref.json"), "w") as handle:
        json.dump({"case": case, "pose": pose}, handle)
        handle.write("\n")


def check_ref(run_dir, case, row):
    """None, or why init_ref.json of a run is not the pose of the case. row: the 7 fields of the first ground truth row."""
    try:
        with open(os.path.join(run_dir, "init_ref.json")) as handle:
            ref = json.load(handle)
        found, want = [float(v) for v in ref["pose"]], [float(v) for v in offset_row(row, case)]
        if ref["case"] != case:
            return f"init_ref.json is of {ref['case']}, not {case}"
        sign = -1.0 if sum(a * b for a, b in zip(found[3:], want[3:])) < 0.0 else 1.0  # q and -q are one rotation
        if len(found) != 7 or not all(abs(a - b) <= 1e-6 for a, b in zip(found[:3] + [sign * v for v in found[3:]], want)):
            return f"init_ref.json: the node was not given the pose of {case}"
    except (OSError, ValueError, KeyError, TypeError) as error:
        return f"init_ref.json: {error!r}"
    return None


def main(argv=None):
    args = sys.argv[1:] if argv is None else argv
    try:
        if len(args) == 2 and args[0] == "check":
            print(",".join(check(args[1])))
        elif len(args) in (4, 5) and args[0] == "guard":
            guard(*args[1:])
        elif len(args) == 4 and args[0] == "ref":
            write_ref(*args[1:])
        else:
            raise SetupError("usage: check <list> | guard <out> <method> <run> [case] | ref <case> <method> <run dir>")
    except SetupError as error:
        print(f"bench_init: {error}", file=sys.stderr)
        return 2
    except (OSError, RuntimeError, ValueError) as error:
        print(f"bench_init: FAIL: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
