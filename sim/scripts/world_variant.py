#!/usr/bin/env python3
"""World variants for the map change scenarios (docs/sim_eval.md, "Map changes"; issue 9, Step 2).

The recording is never re-recorded: a changed world is the same scans against another map. "An object in the world
but not in the map" is a model removed from the map's world file, and "in the map but not in the world" is a box
added to it, so both directions are changes of the map side. This tool writes one world SDF per variant from the
world of the recording (models removed by exact name, boxes appended from a table) and samples each with sdf2map,
with the arguments of scripts/sim_eval.sh, so that the variant `same` (nothing changed) must give the very PCD of the
recording.

  world_variant.py build --base sim/worlds/sim_eval_room.sdf --out <dir> [--model-path sim/models]
  world_variant.py list

`build` writes <dir>/<variant>/world.sdf, map.pcd and sdf2map.log, and <dir>/variants.json (the hashes of the base
world, every world and every PCD, the sdf2map binary and its arguments, what each variant removed and added). It runs
in the simulation image (sdf2map, ROS 2) and uses only the standard library. Exit codes: 0 ok, 1 sampling failed, 2 bad
arguments or world.
"""
import argparse
import hashlib
import json
import os
import subprocess
import sys
import xml.etree.ElementTree as ET

# The objects of the world: the island, three pillars, the rotated box, the low box and the corner block
OBJECTS = ("island", "pillar_a", "pillar_b", "pillar_c", "rotated_box", "low_box", "corner_block")

# Boxes that exist only in the map, on the sight lines of the recorded path (sim/worlds/sim_eval_room.sdf, the ground
# truth of a recording): name, centre x, centre y, size x, size y, size z (axis aligned, standing on the ground). Each
# is 1 m to 3 m large, at least 1.7 m from the path, inside the room and clear of every object of the world.
ADDED_BOXES = (
    ("added_1", 18.0, 3.5, 2.0, 2.0, 3.0),   # ahead of the end of the east slalom
    ("added_2", 20.5, 8.5, 3.0, 1.5, 3.0),   # east of the north leg
    ("added_3", 11.0, 12.5, 2.0, 2.0, 2.5),  # between the island and the west leg
    ("added_4", 7.0, 11.0, 1.5, 3.0, 3.0),   # beside the last south leg
    ("added_5", 7.5, 6.5, 1.0, 1.0, 2.0),    # near the start
    ("added_6", 6.0, 18.2, 2.0, 1.5, 2.5),   # north of the west leg
)

# name -> (models to remove, boxes to add). `walls_only_two` keeps the ground, the south and the west wall.
VARIANTS = {
    "same": ((), ()),
    "no_island": (("island",), ()),
    "no_objects": (OBJECTS, ()),
    "added6": ((), ADDED_BOXES),
    "no_objects_added6": (OBJECTS, ADDED_BOXES),
    "no_east_wall": (("wall_east",), ()),
    "walls_only_two": (("wall_north", "wall_east") + OBJECTS, ()),
}

# sdf2map arguments of scripts/sim_eval.sh. `--exclude` is a regex search over model names: anchored, so that only
# the model "rig" (the sensor, which the LiDAR does not see) is left out of the map.
EXCLUDE_REGEX = "^rig$"
SDF2MAP_FIXED = ("--exclude", EXCLUDE_REGEX, "--no-download", "--density", "400", "--voxel", "0.05", "--seed", "42")


def removable(world, name):
    """The <model> elements of the world with exactly this name (not a substring, not a pattern)."""
    return [m for m in world.findall("model") if m.get("name") == name]


def box_model(name, cx, cy, sx, sy, sz):
    model = ET.Element("model", name=name)
    ET.SubElement(model, "static").text = "true"
    ET.SubElement(model, "pose").text = f"{cx:g} {cy:g} {sz / 2:g} 0 0 0"
    link = ET.SubElement(model, "link", name="link")
    for kind in ("collision", "visual"):
        element = ET.SubElement(link, kind, name=kind)
        box = ET.SubElement(ET.SubElement(element, "geometry"), "box")
        ET.SubElement(box, "size").text = f"{sx:g} {sy:g} {sz:g}"
    return model


def apply_variant(text, remove, add):
    """The world SDF text with the models of `remove` taken out (each must exist exactly once) and the boxes of `add`
    appended. Returns (new text, names removed, names added). The text is parsed and written again also for no change,
    so that `same` takes the same path as every other variant."""
    root = ET.fromstring(text)
    world = root.find("world")
    if world is None:
        raise ValueError("the SDF has no <world>")
    removed = []
    for name in remove:
        found = removable(world, name)
        if len(found) != 1:
            raise ValueError(f"model {name!r} found {len(found)} times in the world (expected once)")
        world.remove(found[0])
        removed.append(name)
    added = []
    for box in add:
        if removable(world, box[0]):
            raise ValueError(f"model {box[0]!r} exists already in the world")
        world.append(box_model(*box))
        added.append(box[0])
    ET.indent(root)
    return ET.tostring(root, encoding="unicode") + "\n", removed, added


def model_volumes(text):
    """The solid models of a world SDF as {name: {"kind": "box"|"cylinder", "centre": [x, y, z], "yaw": rad,
    "dims": [sx, sy, sz] | [radius, length]}}, from the <pose> of the model and the first visual geometry of its link.
    Models without a box or cylinder (the ground plane, the rig include) are left out. Roll and pitch must be 0."""
    world = ET.fromstring(text).find("world")
    if world is None:
        raise ValueError("the SDF has no <world>")
    volumes = {}
    for model in world.findall("model"):
        geometry = model.find("link/visual/geometry")
        if geometry is None:
            continue
        pose = [float(v) for v in (model.findtext("pose") or "0 0 0 0 0 0").split()]
        if len(pose) != 6 or pose[3] or pose[4]:
            raise ValueError(f"model {model.get('name')!r}: only a pose with roll = pitch = 0 is supported")
        if geometry.find("box") is not None:
            kind, dims = "box", [float(v) for v in geometry.findtext("box/size").split()]
        elif geometry.find("cylinder") is not None:
            kind = "cylinder"
            dims = [float(geometry.findtext("cylinder/radius")), float(geometry.findtext("cylinder/length"))]
        else:
            continue
        volumes[model.get("name")] = {"kind": kind, "centre": pose[:3], "yaw": pose[5], "dims": dims}
    return volumes


def sha256_file(path):
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for block in iter(lambda: handle.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def pcd_points(path):
    """The POINTS count of a PCD header."""
    with open(path, "rb") as handle:
        for _ in range(20):
            line = handle.readline().decode("ascii", "replace").strip()
            if line.startswith("POINTS"):
                return int(line.split()[1])
    raise ValueError(f"{path}: no POINTS line in the header")


def sdf2map_binary():
    prefix = subprocess.run(["ros2", "pkg", "prefix", "sdf2map"], capture_output=True, text=True, check=True).stdout.strip()
    path = os.path.join(prefix, "lib", "sdf2map", "sdf2map")
    if not os.path.isfile(path):
        raise RuntimeError(f"{path} is missing")
    return path


def build(args):
    with open(args.base) as handle:
        base_text = handle.read()
    os.makedirs(args.out, exist_ok=True)
    binary = sdf2map_binary()
    info = {"base_world": args.base, "base_world_sha256": sha256_file(args.base), "sdf2map_path": binary,
            "sdf2map_sha256": sha256_file(binary), "sdf2map_args": list(SDF2MAP_FIXED) + ["--model-path", args.model_path],
            "code_commit": os.environ.get("SIM_SCENARIOS_COMMIT"), "image_id": os.environ.get("SIM_SCENARIOS_SIM_IMAGE"),
            "variants": {}}
    failed = []
    for name, (remove, add) in VARIANTS.items():
        directory = os.path.join(args.out, name)
        os.makedirs(directory, exist_ok=True)
        world_path = os.path.join(directory, "world.sdf")
        pcd_path = os.path.join(directory, "map.pcd")
        if os.path.exists(pcd_path):
            os.remove(pcd_path)  # sdf2map must write it anew; a stale file cannot pass for a result
        text, removed, added = apply_variant(base_text, remove, add)
        with open(world_path, "w") as handle:
            handle.write(text)
        cmd = ["ros2", "run", "sdf2map", "sdf2map", "--input", world_path, "--output", pcd_path,
               "--model-path", args.model_path, *SDF2MAP_FIXED]
        with open(os.path.join(directory, "sdf2map.log"), "w") as log:
            rc = subprocess.run(cmd, stdout=log, stderr=subprocess.STDOUT).returncode
        entry = {"removed": removed, "added": added, "world_sha256": sha256_file(world_path), "sdf2map_exit": rc,
                 "map_sha256": None, "map_points": None}
        if rc == 0 and os.path.isfile(pcd_path):
            entry["map_sha256"] = sha256_file(pcd_path)
            entry["map_points"] = pcd_points(pcd_path)
        if entry["map_sha256"] is None or not entry["map_points"]:
            failed.append(name)
        info["variants"][name] = entry
        print(f"world_variant: {name}: removed {len(removed)}, added {len(added)}, sdf2map exit {rc}, "
              f"{entry['map_points']} points")
    with open(os.path.join(args.out, "variants.json"), "w") as handle:
        json.dump(info, handle, indent=2)
        handle.write("\n")
    if failed:
        sys.stderr.write(f"FAIL: sdf2map gave no map for {', '.join(failed)}\n")
        return 1
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="command", required=True)
    b = sub.add_parser("build", help="write the worlds and sample their maps")
    b.add_argument("--base", required=True, help="the world SDF of the recording")
    b.add_argument("--out", required=True)
    b.add_argument("--model-path", default="sim/models")
    sub.add_parser("list", help="print the variants")
    args = parser.parse_args(sys.argv[1:] if argv is None else argv)
    if args.command == "list":
        for name, (remove, add) in VARIANTS.items():
            print(f"{name}: remove {', '.join(remove) or '-'}; add {', '.join(b[0] for b in add) or '-'}")
        return 0
    if not os.path.isfile(args.base):
        sys.stderr.write(f"error: {args.base} is missing\n")
        return 2
    try:
        return build(args)
    except (ValueError, RuntimeError, subprocess.CalledProcessError, ET.ParseError) as error:
        sys.stderr.write(f"error: {error}\n")
        return 2


if __name__ == "__main__":
    sys.exit(main())
