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
  bench_maps.py source  <prepared dir> [--source-pcd <pcd>]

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
- source writes source.json (hashes) into <out>/prepared_maps/<name>, a map made before the session, with <name>
  sdf (the map of the recording itself, then the control instead of `same`), dump (the map directory as GLIM wrote it)
  or dump_pcd (the export of dump, compiled). The directory holds map/, map_export.pcd, traj_gt.txt (the reference of
  the recording in the frame of the map) and, for the two dumps, map_frame.json. check exits 2 when a file is missing or
  does not match, the reference is not that of this recording, or dump_pcd was not compiled from the export of dump;
  prepare copies the files. They are not mixed with variant names. In such a session every map has traj_gt.txt,
  its sha256 and frame in map.json, check prints a second line `no_ndt=<the maps without an NDT run>`, and ref adds gt_sha256.
- foreign writes the names of the unexpected (or missing) containers to host.json ("foreign_containers"), the
  reason the session stopped (scripts/bench_session.sh).
"""
import argparse
import hashlib
import json
import math
import os
import re
import shlex
import shutil
import subprocess
import sys
import tempfile

NAME = re.compile(r"^[a-z][a-z0-9_]*$")
METHODS = ("glim", "glim_gpu", "glim_m2", "glim_r", "glim_k", "lidarloc", "lidarloc_noimu")
COMPILER = "/ws/build/core/tools/map_compiler"
# localize.sh's arguments; --num-threads 1 is not needed for a reproducible compile since #106 (docs/maps.md)
COMPILER_ARGS = ["--grid-size", "50", "--voxel-size", "0.1", "--num-threads", "1", "--export-pcd"]

PREPARED = {"sdf": "world", "dump": "map", "dump_pcd": "map"}  # the frame of their reference
NDT_AS = {"dump": "dump_pcd"}  # no NDT run on dump: its cloud would be that of dump_pcd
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
    if any(name in PREPARED for name in names):
        if not all(name in PREPARED for name in names):
            raise SetupError("prepared maps and world_variant.py variants are not mixed in a session")
        return names if "sdf" in names else ["sdf"] + names
    return names if "same" in names else ["same"] + names


def read_poses(path):
    """(stamp text, position, quaternion x y z w) of every row of a TUM file."""
    with open(path) as handle:
        rows = [line.split() for line in handle if line.strip() and not line.startswith("#")]
    if not rows or any(len(row) != 8 for row in rows):
        raise SetupError(f"{path}: not a TUM trajectory")
    try:
        poses = [(row[0], [float(v) for v in row[1:4]], [float(v) for v in row[4:]]) for row in rows]
    except ValueError as error:
        raise SetupError(f"{path}: {error}")
    if not all(math.isfinite(v) for _, p, q in poses for v in p + q):
        raise SetupError(f"{path}: a value is not finite")
    if any(abs(math.hypot(*q) - 1.0) > 1e-3 for _, _, q in poses):
        raise SetupError(f"{path}: a quaternion is not a unit quaternion")
    return poses


def quat_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return [aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz]


def quat_inv(q):
    n = sum(v * v for v in q)
    return [-q[0] / n, -q[1] / n, -q[2] / n, q[3] / n]


def read_frame(path):
    """(translation, quaternion x y z w) of T_map_world in map_frame.json (scripts/fit_map_frame.py)."""
    try:
        with open(path) as handle:
            entry = json.load(handle)["T_map_world"]
        t, q = ([float(v) for v in entry[key]] for key in ("translation", "quaternion_xyzw"))
    except (OSError, ValueError, KeyError, TypeError) as error:
        raise SetupError(f"{path}: no T_map_world with translation and quaternion_xyzw ({error!r})")
    if len(t) != 3 or len(q) != 4 or not all(math.isfinite(v) for v in t + q) or abs(math.hypot(*q) - 1.0) > 1e-3:
        raise SetupError(f"{path}: T_map_world is not a finite translation and a unit quaternion")
    return t, q


def check_moved(moved, original, frame):
    """Every pose of the reference `moved` is T_map_world (map_frame.json) * T_world_imu (the same row of `original`)
    within 1e-5 m and 1e-5 rad, the stamps are the same, and `moved` is not in the frame of `original`."""
    a, b, (shift, turn) = read_poses(moved), read_poses(original), read_frame(frame)
    if [row[0] for row in a] != [row[0] for row in b]:
        raise SetupError(f"{moved}: the stamps differ from {original}: not the reference of this recording")
    if a == b or (math.hypot(*shift) < 1e-5 and math.hypot(*turn[:3]) < 1e-5):
        raise SetupError(f"{moved}: not in the frame of the map (equal to {original})")

    def moved_by(p):
        return quat_mul(quat_mul(turn, p + [0.0]), quat_inv(turn))[:3]

    for (stamp, p, q), (_, p0, q0) in zip(a, b):
        off = math.dist(p, [x + y for x, y in zip(moved_by(p0), shift)])
        rest = quat_mul(quat_inv(quat_mul(turn, q0)), q)
        angle = 2.0 * math.atan2(math.hypot(*rest[:3]), abs(rest[3]))
        if not (off <= 1e-5 and angle <= 1e-5):
            raise SetupError(f"{moved}: not the reference of this recording after T_map_world of {frame} (at {stamp}: "
                             f"{off:.6f} m, {angle:.6f} rad)")


def hashes(base, name):
    """The hashes of a prepared map directory."""
    found = {"frame": PREPARED[name], "map_tree_sha256": tree_sha256(os.path.join(base, "map")),
             "export_sha256": sha256_file(os.path.join(base, "map_export.pcd")),
             "gt_sha256": sha256_file(os.path.join(base, "traj_gt.txt"))}
    if PREPARED[name] == "map":
        found["map_frame_sha256"] = sha256_file(os.path.join(base, "map_frame.json"))
    return found


def check_layout(base, name):
    """A dump is a dump (graph.txt or 000000/, no index: the node loads what GLIM wrote), the others are compiled."""
    index = os.path.isfile(os.path.join(base, "map", "map_index.json"))
    if index == (name == "dump") or count_submaps(os.path.join(base, "map")) in (None, 0):
        raise SetupError(f"{base}/map is not {'a GLIM dump' if name == 'dump' else 'a compiled map'}")


def write_source(base, source_pcd):
    name = os.path.basename(os.path.abspath(base))
    if name not in PREPARED:
        raise SetupError(f"{base}: the directory must be named {', '.join(PREPARED)}")
    if (source_pcd is None) != (name == "dump"):
        raise SetupError(f"{name}: --source-pcd (the PCD it was compiled from) is for sdf and dump_pcd, which need it")
    if os.path.exists(os.path.join(base, "source.json")):
        raise SetupError(f"{base}/source.json exists")
    try:
        check_layout(base, name)
        record = dict(variant=name, **hashes(base, name))
        if source_pcd:
            record["source_pcd_sha256"] = sha256_file(source_pcd)
    except OSError as error:
        raise SetupError(str(error))
    write_json(os.path.join(base, "source.json"), record)


def check_prepared(out, names):
    """{name: source.json} of the prepared maps of the list, checked against their files and the recording."""
    sources = {}
    for name in (n for n in names if n in PREPARED):
        base = os.path.join(out, "prepared_maps", name)
        try:
            with open(os.path.join(base, "source.json")) as handle:
                source = sources[name] = json.load(handle)
            check_layout(base, name)
            found = hashes(base, name)
        except (OSError, ValueError) as error:
            raise SetupError(f"{base}: {error} (bench_maps.py source)")
        wrong = [k for k, v in dict(found, variant=name).items() if source.get(k) != v]
        if wrong:
            raise SetupError(f"{base} does not match its source.json: {', '.join(wrong)}")
        gt, own = os.path.join(base, "traj_gt.txt"), os.path.join(out, "traj_gt.txt")
        if PREPARED[name] == "map":
            check_moved(gt, own, os.path.join(base, "map_frame.json"))
        elif found["gt_sha256"] != sha256_file(own):
            raise SetupError(f"{gt} differs from {own}")
    if "sdf" in sources and sources["sdf"].get("source_pcd_sha256") != sha256_file(os.path.join(out, "map.pcd")):
        raise SetupError(f"sdf was not compiled from {out}/map.pcd")
    for name, other in NDT_AS.items():
        if name not in sources:
            continue
        if other not in sources:
            raise SetupError(f"{name} needs {other} in the list (its NDT runs)")
        if sources[other].get("source_pcd_sha256") != sources[name]["export_sha256"]:
            raise SetupError(f"{other} was not compiled from the export of {name}")
        wrong = [k for k in ("gt_sha256", "map_frame_sha256") if sources[other][k] != sources[name][k]]
        if wrong:
            raise SetupError(f"{name} and {other} differ in {', '.join(wrong)}")
    return sources


def count_submaps(map_dir):
    """The submaps of a compiled map or a GLIM dump, None when it cannot be read."""
    try:
        if os.path.isfile(os.path.join(map_dir, "map_index.json")):
            with open(os.path.join(map_dir, "map_index.json")) as handle:
                return int(json.load(handle)["num_submaps"])
        if os.path.isfile(os.path.join(map_dir, "graph.txt")):
            with open(os.path.join(map_dir, "graph.txt")) as handle:
                key, value = handle.readline().split()[:2]
            return int(value) if key == "num_submaps:" else None
        return sum(1 for name in os.listdir(map_dir) if re.fullmatch(r"\d{6}", name))
    except (OSError, ValueError, KeyError):
        return None


def count_points(pcd):
    """POINTS of the header of a PCD, None when there is none."""
    with open(pcd, "rb") as handle:
        for _ in range(20):
            words = handle.readline().split()
            if words[:1] == [b"POINTS"]:
                return int(words[1])
    return None


def copy_prepared(given, base, source):
    """Copy a prepared map to bench/maps and write its map.json."""
    name = source["variant"]
    shutil.copytree(os.path.join(given, "map"), os.path.join(base, "map"))
    for file in ("map_export.pcd", "traj_gt.txt") + (("map_frame.json",) if PREPARED[name] == "map" else ()):
        shutil.copy(os.path.join(given, file), base)
    found = hashes(base, name)
    write_json(os.path.join(base, "map.json"), {
        "variant": name, "removed": [], "added": [], "export_sha256": found["export_sha256"],
        "map_tree_sha256": found["map_tree_sha256"], "frame": found["frame"], "gt_sha256": found["gt_sha256"],
        "submaps": count_submaps(os.path.join(base, "map")), "points": count_points(os.path.join(base, "map_export.pcd")),
        "source": source, **({"ndt_as": NDT_AS[name]} if name in NDT_AS else {})})


def check(out, text):
    """Validate the names and the maps; returns the list of names, the records of variants.json and those of the
    prepared maps (one of the two is empty)."""
    names = list(dict.fromkeys(parse_variants(text)))
    sources = check_prepared(out, names)
    if sources:
        return names, {}, sources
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
    return names, records, sources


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
    if variant in NDT_AS and method.startswith("lidarloc"):
        raise SetupError(f"no {method} run on {variant}: it would be the one on {NDT_AS[variant]}")
    base = os.path.join(out, "bench", "maps", variant)
    return {"map": os.path.join(base, "map"), "export": os.path.join(base, "map_export.pcd"),
            "run_dir": os.path.join(base, method, f"run{run}")}


def prepare(out, text, compiler=COMPILER):
    maps = os.path.join(out, "bench", "maps")
    shutil.rmtree(maps, ignore_errors=True)  # first: whatever fails below, no earlier maps stay
    names, records, sources = check(out, text)
    compiler_sha = sha256_file(compiler)
    try:
        for name in names:
            base = os.path.join(maps, name)
            os.makedirs(base)
            if name in sources:
                copy_prepared(os.path.join(out, "prepared_maps", name), base, sources[name])
                continue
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
    cmd = sub.add_parser("source")
    cmd.add_argument("base")
    cmd.add_argument("--source-pcd")
    cmd = sub.add_parser("foreign")
    cmd.add_argument("out")
    cmd.add_argument("names", nargs="+")
    args = parser.parse_args(argv)
    try:
        if args.command == "check":
            names, _, sources = check(args.out, args.variants)
            print("variants=" + ",".join(names))
            if sources:
                print("no_ndt=" + ",".join(n for n in names if n in NDT_AS))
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
        elif args.command == "source":
            write_source(args.base, args.source_pcd)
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
