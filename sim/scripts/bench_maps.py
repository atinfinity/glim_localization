#!/usr/bin/env python3
"""Maps of the benchmark on changed maps (scripts/sim_benchmark.sh <out name> <runs> <maps>, docs/benchmark.md).

  bench_maps.py check   <out> <variants>      validate the names and the PCDs; print `variants=<list>`
  bench_maps.py prepare <out> <variants> [--compiler <map_compiler>]
  bench_maps.py paths   <out> <method> <run> [variant]
  bench_maps.py ref     <variant> <run dir>
  bench_maps.py count   <bag> <cloud topic>
  bench_maps.py finish  <run dir> <expected clouds> <node exited: 0|1>
  bench_maps.py load    <out> <method> <run> <variant> <load before> <load after> [--status <text>]
  bench_maps.py foreign <out> <name>...

<out> is the sim_eval.sh output directory; its scenarios/mapchange_maps/variants.json comes from
scripts/sim_scenarios.sh <name> mapchange. <variants> is a comma list of variant names of world_variant.py;
`same` is added when it is not in the list, as the control. Standard library only (runs in the dev and the
baseline image).
- check/prepare exit 2 when a name is unknown, a PCD does not match its sha256 in variants.json, or the `same`
  PCD is not byte-identical to <out>/map.pcd. prepare then compiles each PCD ONCE with the arguments of
  sim/scripts/localize.sh (plus --num-threads 1 and --export-pcd) into <out>/bench/maps/<v>/map/ (glim_localization)
  and map_export.pcd (the baselines: the same points) and writes map.json last. Nothing from an earlier prepare
  stays: a failure removes bench/maps.
- paths prints the map directory, the PCD and the run directory of a run: the recording's own without a variant.
- ref writes map_ref.json into a run directory (variant, export sha256, tree sha256 of the map directory) from
  the map the node was really given, read back from the run's launch.txt (glim: map_path:=<map dir>) or
  params/overrides.json (baseline: source_map, the PCD); the other file is the sibling of the same variant
  directory. scripts/compare_methods.py compares it with map.json.
- count prints the number of messages of a topic in the bag (rosbag2_py, imported only here).
- finish (every run) removes resources.json, which marks the run as existing, unless clouds.csv has exactly the
  expected number of clouds (exit 1; any error does the same), and sets "node_exited" in it when the node died
  during the playback (scripts/compare_methods.py: outcome `stopped`).
- load appends the load averages before and after a run to bench/host.json ("loads", every run of the session;
  <variant> is empty without maps and then null). With --status (a run that was not started: "not run: load")
  the entry has "status" and the loads are those of the last reading before it gave up (after: []).
- ref adds gt_sha256 and finish adds tile_warning to a run that got --gt (bench_run.sh).
- foreign writes the names of the unexpected (or missing) containers to host.json ("foreign_containers"), the
  reason the session stopped (scripts/bench_session.sh).
"""
import argparse
import hashlib
import json
import os
import re
import shlex
import shutil
import subprocess
import sys
import tempfile

NAME = re.compile(r"^[a-z][a-z0-9_]*$")
METHODS = ("glim", "glim_gpu", "lidarloc", "lidarloc_noimu")
COMPILER = "/ws/build/core/tools/map_compiler"
# localize.sh's arguments; --num-threads 1 is not needed for a reproducible compile since #106 (docs/maps.md)
COMPILER_ARGS = ["--grid-size", "50", "--voxel-size", "0.1", "--num-threads", "1", "--export-pcd"]
TILE_WARNING = "map tiles are within map_search_radius"  # the tile count warning in node.log


class SetupError(Exception):
    """Bad arguments or inputs (exit 2)."""


def sha256_file(path):
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def tree_sha256(root):
    """sha256 over the sorted relative paths and the file hashes of a directory."""
    digest = hashlib.sha256()
    for base, dirs, names in os.walk(root):
        dirs.sort()
        for name in sorted(names):
            path = os.path.join(base, name)
            digest.update(f"{os.path.relpath(path, root)}\0{sha256_file(path)}\n".encode())
    return digest.hexdigest()


def parse_variants(text):
    """The names of a comma list, `same` first when it was not given. Checked before they become paths."""
    names = text.split(",")
    for name in names:
        if not NAME.match(name):
            raise SetupError(f"bad variant name {name!r} (lowercase letters, digits and _)")
    return names if "same" in names else ["same"] + names


def check(out, text):
    """Validate the names and the PCDs; returns the list of names and the records of variants.json."""
    names = list(dict.fromkeys(parse_variants(text)))
    root = os.path.join(out, "scenarios", "mapchange_maps")
    try:
        with open(os.path.join(root, "variants.json")) as handle:
            records = json.load(handle)["variants"]
    except (OSError, ValueError, KeyError) as error:
        raise SetupError(f"{root}/variants.json: {error} (run scripts/sim_scenarios.sh <name> mapchange)")
    for name in names:
        if name not in records:
            raise SetupError(f"unknown variant {name!r} (known: {', '.join(sorted(records))})")
        pcd = os.path.join(root, name, "map.pcd")
        if not os.path.isfile(pcd):
            raise SetupError(f"{pcd} is missing")
        if sha256_file(pcd) != records[name]["map_sha256"]:
            raise SetupError(f"{pcd} does not match its sha256 in variants.json")
    if sha256_file(os.path.join(root, "same", "map.pcd")) != sha256_file(os.path.join(out, "map.pcd")):
        raise SetupError(f"the `same` PCD differs from {out}/map.pcd: variants.json is not of this recording")
    return names, records


def paths(out, method, run, variant=None):
    """map (glim_localization), export (the baselines' PCD) and run_dir of one run."""
    if method not in METHODS:
        raise SetupError(f"unknown method {method!r}")
    if not str(run).isdigit() or int(run) < 1:
        raise SetupError(f"bad run {run!r}")
    if variant is None:
        return {"map": os.path.join(out, "map"), "export": os.path.join(out, "map_export.pcd"),
                "run_dir": os.path.join(out, "bench", method, f"run{run}")}
    if not NAME.match(variant):
        raise SetupError(f"bad variant name {variant!r}")
    base = os.path.join(out, "bench", "maps", variant)
    return {"map": os.path.join(base, "map"), "export": os.path.join(base, "map_export.pcd"),
            "run_dir": os.path.join(base, method, f"run{run}")}


def prepare(out, text, compiler=COMPILER):
    maps = os.path.join(out, "bench", "maps")
    shutil.rmtree(maps, ignore_errors=True)  # first: whatever fails below, no earlier maps stay
    names, records = check(out, text)
    compiler_sha = sha256_file(compiler)
    try:
        for name in names:
            base = os.path.join(maps, name)
            os.makedirs(base)
            source = os.path.join(out, "scenarios", "mapchange_maps", name, "map.pcd")
            export = os.path.join(base, "map_export.pcd")
            with open(os.path.join(base, "map_compiler.log"), "w") as log:
                done = subprocess.run([compiler, source, os.path.join(base, "map")] + COMPILER_ARGS + [export],
                                      stdout=log, stderr=subprocess.STDOUT, check=False)
            if done.returncode != 0 or not os.path.isfile(export):
                with open(os.path.join(base, "map_compiler.log")) as log:
                    tail = "".join(log.readlines()[-15:])
                raise RuntimeError(f"map_compiler failed for {name} (exit {done.returncode}); its log "
                                   f"(removed with bench/maps):\n{tail}")
            write_json(os.path.join(base, "map.json"), {
                "variant": name, "removed": records[name]["removed"], "added": records[name]["added"],
                "source_pcd_sha256": sha256_file(source), "export_sha256": sha256_file(export),
                "map_tree_sha256": tree_sha256(os.path.join(base, "map")),
                "map_compiler_sha256": compiler_sha, "map_compiler_args": COMPILER_ARGS})
    except BaseException:
        shutil.rmtree(maps, ignore_errors=True)
        raise
    return names


def write_json(path, data):
    """Atomic: a reader never sees half a file."""
    handle, tmp = tempfile.mkstemp(dir=os.path.dirname(path), suffix=".tmp")
    with os.fdopen(handle, "w") as stream:
        json.dump(data, stream, indent=2)
        stream.write("\n")
    os.chmod(tmp, 0o644)  # mkstemp makes it private
    os.replace(tmp, path)


def written_map(run_dir):
    """(map directory, export PCD) the node of a run was given, read back from what was launched."""
    launch = os.path.join(run_dir, "launch.txt")
    if os.path.isfile(launch):
        with open(launch) as handle:
            tokens = shlex.split(handle.read())
        found = [t[len("map_path:="):] for t in tokens if t.startswith("map_path:=")]
        if len(found) > 1:
            raise RuntimeError(f"{launch}: more than one map_path:=")
        if found:  # glim_localization; the baseline gets its map through the parameter file
            return found[0], os.path.join(os.path.dirname(found[0]), "map_export.pcd")
    with open(os.path.join(run_dir, "params", "overrides.json")) as handle:
        source = json.load(handle)["source_map"]
    return os.path.join(os.path.dirname(source), "map"), source


def written_gt(run_dir):
    """sha256 of the reference that --gt gave the node (ros_config.py, bench_params.py), None without --gt."""
    for name in (os.path.join("config", "gt_ref.json"), os.path.join("params", "overrides.json")):
        path = os.path.join(run_dir, name)
        if os.path.isfile(path):
            with open(path) as handle:
                data = json.load(handle)
            data = data.get("gt") if name.endswith("overrides.json") else data
            return data["sha256"] if data else None
    return None


def tile_warning(run_dir):
    """Whether the tile count warning is in node.log of a run with --gt on a glim method; None for other runs."""
    path = os.path.join(run_dir, "config", "gt_ref.json")
    if not os.path.isfile(path):
        return None
    with open(os.path.join(run_dir, "node.log"), errors="replace") as handle:
        return TILE_WARNING in handle.read()


def write_ref(variant, run_dir):
    map_dir, export = written_map(run_dir)
    ref = {"variant": variant, "export_sha256": sha256_file(export), "map_tree_sha256": tree_sha256(map_dir)}
    gt = written_gt(run_dir)
    if gt is not None:
        ref["gt_sha256"] = gt
    write_json(os.path.join(run_dir, "map_ref.json"), ref)


def count_messages(bag, topic):
    import rosbag2_py

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    count = 0
    while reader.has_next():
        reader.read_next()
        count += 1
    return count


def finish(run_dir, expected, node_exited):
    """Keep resources.json (the run exists) only when every cloud of the bag was received."""
    resources = os.path.join(run_dir, "resources.json")
    try:
        with open(os.path.join(run_dir, "clouds.csv")) as handle:
            received = sum(1 for _ in handle) - 1
        if received != int(expected):
            raise RuntimeError(f"{run_dir}: the recorder got {received} clouds, the bag has {expected}")
        warned = tile_warning(run_dir)
        if node_exited == "1" or warned is not None:
            with open(resources) as handle:
                data = json.load(handle)
            if node_exited == "1":
                data["node_exited"] = True
            if warned is not None:
                data["tile_warning"] = warned
            write_json(resources, data)
    except BaseException:
        if os.path.exists(resources):
            os.remove(resources)
        raise


def update_host(out, change):
    path = os.path.join(out, "bench", "host.json")
    with open(path) as handle:
        host = json.load(handle)
    change(host)
    write_json(path, host)


def add_load(out, method, run, variant, before, after, status=None):
    entry = {"method": method, "run": int(run), "variant": variant or None, "before": before, "after": after}
    if status:
        entry["status"] = status
    update_host(out, lambda host: host.setdefault("loads", []).append(entry))


def add_foreign(out, names):
    update_host(out, lambda host: host.__setitem__("foreign_containers", list(names)))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="command", required=True)
    for name in ("check", "prepare"):
        cmd = sub.add_parser(name)
        cmd.add_argument("out")
        cmd.add_argument("variants")
        if name == "prepare":
            cmd.add_argument("--compiler", default=COMPILER)
    cmd = sub.add_parser("paths")
    cmd.add_argument("out")
    cmd.add_argument("method")
    cmd.add_argument("run")
    cmd.add_argument("variant", nargs="?")
    cmd = sub.add_parser("ref")
    cmd.add_argument("variant")
    cmd.add_argument("run_dir")
    cmd = sub.add_parser("count")
    cmd.add_argument("bag")
    cmd.add_argument("topic")
    cmd = sub.add_parser("finish")
    cmd.add_argument("run_dir")
    cmd.add_argument("expected")
    cmd.add_argument("node_exited", choices=("0", "1"))
    cmd = sub.add_parser("load")
    for arg in ("out", "method", "run", "variant", "before", "after"):
        cmd.add_argument(arg)
    cmd.add_argument("--status")
    cmd = sub.add_parser("foreign")
    cmd.add_argument("out")
    cmd.add_argument("names", nargs="+")
    args = parser.parse_args(argv)
    try:
        if args.command == "check":
            print("variants=" + ",".join(check(args.out, args.variants)[0]))
        elif args.command == "prepare":
            print("variants=" + ",".join(prepare(args.out, args.variants, args.compiler)))
        elif args.command == "paths":
            found = paths(args.out, args.method, args.run, args.variant)
            print(found["map"], found["export"], found["run_dir"], sep="\n")
        elif args.command == "ref":
            write_ref(args.variant, args.run_dir)
        elif args.command == "count":
            print(count_messages(args.bag, args.topic))
        elif args.command == "finish":
            finish(args.run_dir, args.expected, args.node_exited)
        elif args.command == "foreign":
            add_foreign(args.out, args.names)
        else:
            add_load(args.out, args.method, args.run, args.variant, args.before.split(), args.after.split(),
                     args.status)
    except SetupError as error:
        print(f"bench_maps: {error}", file=sys.stderr)
        return 2
    except (OSError, RuntimeError, ValueError, KeyError) as error:
        print(f"bench_maps: FAIL: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
