#!/usr/bin/env python3
"""Write the config of glim_localization_node (R2) for the Gazebo bag.

  ros_config.py <out dir> <dest dir> [--map-cloud-voxel V] [--gpu] [--gt <tum>] [--init-offset <case>] [--arm <arm>]

The config of sim/scripts/localize.sh (<out>/config: the shipped CPU config with the rig extrinsic) with
the R2 config_ros.json, the sim topics and the initial pose, which is the ground truth at the first frame
(<out>/traj_gt.txt). The gpu_lidar clouds have no time field: a global shutter LiDAR. <dest> is replaced.
--map-cloud-voxel sets the ~/map voxel (the shipped value when not given). --gpu adds the shipped gpu/config.json, which
selects the GPU odometry (config_path = <dest>/gpu), and sets the initial pose in that odometry config. --gt takes the
initial pose from another reference (one in the frame of the map) and writes its path and sha256 to <dest>/gt_ref.json.
--init-offset moves the initial pose (a case of bench_init.py, the wrong initial poses of the benchmark).
--arm sets map_max_submaps and points_qos to one row of ARMS (the scan loss arms of #159, CPU odometry only) and writes
<dest>/arm_ref.json: the arm and the two values read back from the written files.
Every key ending in num_threads gets its shipped value: localize.sh sets them to 1 in <out>/config outside the room.
Used by sim/scripts/ros_localize.sh
(the RViz2 capture) and sim/scripts/bench_run.sh (the benchmark). Standard library only.
"""
import argparse
import hashlib
import json
import os
import re
import shutil
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import bench_init  # noqa: E402

# The scan loss arms (docs/benchmark.md, "Scan loss arms"): the two settings of each, fixed before any run. S is the
# shipped config; the others change one thing each.
SENSOR_DATA = {"profile": "sensor_data"}
ARMS = {
    "S": {"map_max_submaps": 5, "points_qos": SENSOR_DATA},
    "M2": {"map_max_submaps": 2, "points_qos": SENSOR_DATA},
    "R": {"map_max_submaps": 5, "points_qos": {"profile": "sensor_data", "reliability": "reliable", "depth": 5}},
    "K": {"map_max_submaps": 5, "points_qos": {"profile": "sensor_data", "history": "keep_last", "depth": 20}},
}
ARM_METHODS = {"glim_m2": "M2", "glim_r": "R", "glim_k": "K"}  # the bench methods (bench_run.sh) of the arms
SUBMAPS_KEY = r'"map_max_submaps": (\d+)'
QOS_KEY = r'"points_qos": (\{[^{}]*\})'
THREAD_KEY = re.compile(r'"([^"\n]*num_threads)"(\s*:\s*)(-?\d+)')  # as in scenarios.py


def shipped_threads(dest, shipped):
    """Set every *num_threads key of the config files in dest to its value in the shipped config."""
    for name in sorted(n for n in os.listdir(dest) if n.endswith(".json")):
        with open(os.path.join(dest, name)) as handle:
            text = handle.read()
        if not THREAD_KEY.search(text):
            continue
        values = {}
        if os.path.isfile(os.path.join(shipped, name)):
            with open(os.path.join(shipped, name)) as handle:
                values = {m.group(1): m.group(3) for m in THREAD_KEY.finditer(handle.read())}

        def value(match, name=name, values=values):
            if match.group(1) not in values:
                sys.exit(f"ros_config: {name} has {match.group(1)}, the shipped config does not (an old recording: run "
                         "scripts/sim_eval.sh again)")
            return f'"{match.group(1)}"{match.group(2)}{values[match.group(1)]}'

        text = THREAD_KEY.sub(value, text)
        with open(os.path.join(dest, name), "w") as handle:
            handle.write(text)


def arm_ref(dest, odometry):
    """The arm settings as written: map_max_submaps of the odometry file and points_qos of config_ros.json."""
    found = {}
    for key, name, pattern in (("map_max_submaps", odometry, SUBMAPS_KEY), ("points_qos", "config_ros.json", QOS_KEY)):
        with open(os.path.join(dest, name)) as handle:
            values = re.findall(pattern, handle.read())
        if len(values) != 1:
            sys.exit(f"ros_config: {name} has {len(values)} {key}, not one")
        found[key] = json.loads(values[0])
    return found


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("out", help="the sim_eval.sh output directory (config, traj_gt.txt)")
    parser.add_argument("dest", help="the config directory to write (replaced)")
    parser.add_argument("--map-cloud-voxel", type=float, help="~/map voxel [m]")
    parser.add_argument("--gpu", action="store_true", help="the GPU odometry config, in <dest>/gpu")
    parser.add_argument("--gt", help="the reference (TUM, default <out>/traj_gt.txt)")
    parser.add_argument("--init-offset", choices=bench_init.CASES, default="exact", help="a wrong initial pose (default: none)")
    parser.add_argument("--arm", choices=list(ARMS), help="the settings of a scan loss arm (CPU odometry)")
    args = parser.parse_args()
    if args.arm and args.gpu:
        parser.error("--arm is for the CPU odometry")

    repo_root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    shutil.rmtree(args.dest, ignore_errors=True)
    shutil.copytree(os.path.join(args.out, "config"), args.dest)
    shipped_threads(args.dest, os.path.join(repo_root, "glim_localization", "config"))
    shutil.copy(os.path.join(repo_root, "glim_localization_ros2", "config", "r2", "config_ros.json"), args.dest)
    odometry = "config_odometry_localization_cpu.json"
    if args.gpu:
        odometry = "config_odometry_localization_gpu.json"
        if not os.path.isfile(os.path.join(args.dest, odometry)):
            sys.exit(f"ros_config: {args.out}/config has no {odometry} (an old recording: run scripts/sim_eval.sh again)")
        os.makedirs(os.path.join(args.dest, "gpu"))
        shutil.copy(os.path.join(repo_root, "glim_localization", "config", "gpu", "config.json"), os.path.join(args.dest, "gpu"))

    with open(args.gt or os.path.join(args.out, "traj_gt.txt"), "rb") as handle:
        data = handle.read()
    row = next(line for line in data.decode().splitlines() if line.strip() and not line.startswith("#")).split()
    pose = ", ".join(bench_init.offset_row(row[1:8], args.init_offset))
    if args.gt:  # what the node really starts from, read back by bench_maps.py ref
        with open(os.path.join(args.dest, "gt_ref.json"), "w") as handle:
            json.dump({"file": args.gt, "sha256": hashlib.sha256(data).hexdigest()}, handle)
    edits = {
        "config_ros.json": [(r'"imu_topic": "[^"]*"', '"imu_topic": "/sim_eval/imu"'),
                            (r'"points_topic": "[^"]*"', '"points_topic": "/sim_eval/lidar/points"')],
        "config_sensors.json": [(r'"global_shutter_lidar": \w+', '"global_shutter_lidar": true')],
        odometry: [
            (r'"map_path": "[^"]*",', '"map_path": "",\n    "init_T_world_imu": [' + pose + "],")],
    }
    if args.map_cloud_voxel is not None:
        edits["config_ros.json"].append((r'"map_cloud_voxel": [0-9.]+', f'"map_cloud_voxel": {args.map_cloud_voxel}'))
    if args.arm:
        arm = ARMS[args.arm]
        edits[odometry].append((SUBMAPS_KEY, f'"map_max_submaps": {arm["map_max_submaps"]}'))
        edits["config_ros.json"].append((QOS_KEY, '"points_qos": ' + json.dumps(arm["points_qos"])))
    for name, subs in edits.items():
        path = os.path.join(args.dest, name)
        with open(path) as handle:
            text = handle.read()
        for pattern, repl in subs:
            text, n = re.subn(pattern, repl, text, count=1)
            assert n == 1, (name, pattern)
        with open(path, "w") as handle:
            handle.write(text)
    if args.arm:  # what the node really gets, read back from the files (scripts/compare_methods.py checks it)
        with open(os.path.join(args.dest, "arm_ref.json"), "w") as handle:
            json.dump(dict(arm=args.arm, **arm_ref(args.dest, odometry)), handle)


if __name__ == "__main__":
    main()
