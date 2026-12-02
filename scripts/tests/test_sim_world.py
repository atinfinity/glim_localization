"""Tests of the world selection (sim/scripts/sim_world.sh, SIM_WORLD) and of the second world (sim/worlds/sim_eval_yard.sdf)
with no simulator: the default stays the room, an unknown world is refused before anything runs, and the yard has the
profile length and the sensor model of the room, a clear path and the designed size."""
import math
import os
import re
import stat
import subprocess
import sys
import xml.etree.ElementTree as ET

import pytest

REPO = os.path.join(os.path.dirname(__file__), "..", "..")
HELPER = os.path.join(REPO, "sim", "scripts", "sim_world.sh")
WORLDS = os.path.join(REPO, "sim", "worlds")
ROOM = os.path.join(WORLDS, "sim_eval_room.sdf")
YARD = os.path.join(WORLDS, "sim_eval_yard.sdf")
MESH = os.path.join(WORLDS, "sim_eval_yard_mesh.sdf")
LOOP = os.path.join(WORLDS, "sim_eval_yard_loop.sdf")
sys.path.insert(0, os.path.join(REPO, "sim", "scripts"))
import loop_world  # noqa: E402
import mesh_piece  # noqa: E402


def env_without_world(**extra):
    env = {k: v for k, v in os.environ.items() if k != "SIM_WORLD"}
    env.update(extra)
    return env


def select(**extra):
    """(return code, sim_world, one_thread, stderr) of sim_world_select in a fresh bash."""
    script = f'source "{HELPER}"; sim_world_select || exit 1; if sim_world_one_thread; then t=1; else t=0; fi; echo "$sim_world $t"'
    done = subprocess.run(["bash", "-c", script], capture_output=True, text=True, env=env_without_world(**extra))
    return done.returncode, done.stdout.split(), done.stderr


def test_the_default_is_the_room_with_the_shipped_threads():
    assert select()[:2] == (0, ["sim_eval_room", "0"])
    assert select(SIM_WORLD="")[:2] == (0, ["sim_eval_room", "0"])  # an empty variable is unset
    assert select(SIM_WORLD="sim_eval_room")[:2] == (0, ["sim_eval_room", "0"])


def test_the_yard_is_selected_and_runs_with_one_thread():
    assert select(SIM_WORLD="sim_eval_yard")[:2] == (0, ["sim_eval_yard", "1"])


@pytest.mark.parametrize("name", ["room", "sim_eval_yard ", "../worlds/sim_eval_room", "SIM_EVAL_YARD", "sim_eval_yard.sdf"])
def test_an_unknown_world_is_refused(name):
    code, out, err = select(SIM_WORLD=name)
    assert code == 1 and out == [] and "unknown SIM_WORLD" in err and "sim_eval_room sim_eval_yard" in err


def test_every_world_file_is_selectable_and_named_like_its_file():
    files = sorted(f[:-4] for f in os.listdir(WORLDS) if f.endswith(".sdf"))
    known = subprocess.run(["bash", "-c", f'source "{HELPER}"; echo "${{SIM_WORLDS[*]}}"'], capture_output=True, text=True).stdout.split()
    assert sorted(known) == sorted(files + ["sim_eval_yard_loop_1h"])  # the 3600 s loop has no file: loop_world.py generates it
    for name in files:  # record.sh drives /world/<name>/control with the selected name
        assert ET.parse(os.path.join(WORLDS, name + ".sdf")).getroot().find("world").get("name") == name


def code_lines(path):
    return [l for l in open(os.path.join(REPO, path)).read().splitlines() if not l.lstrip().startswith("#")]


@pytest.mark.parametrize("path", ["sim/scripts/record.sh", "scripts/sim_eval.sh", "sim/scripts/localize.sh"])
def test_the_scripts_take_the_world_from_the_helper(path):
    code = "\n".join(code_lines(path))
    assert "sim_world.sh" in code and "sim_world_select" in code
    assert "sim_eval_room" not in code and "sim_eval_yard" not in code


def test_record_and_the_map_step_use_the_selected_world_and_name():
    record = "\n".join(code_lines("sim/scripts/record.sh"))
    assert 'world="$(sim_world_sdf)"' in record and 'world_name="${sim_world}"' in record
    assert "--input $(sim_world_sdf)" in "\n".join(code_lines("scripts/sim_eval.sh"))
    localize = "\n".join(code_lines("sim/scripts/localize.sh"))
    assert localize.count("--num-threads") == 1 and "sim_world_one_thread" in localize
    assert "SIM_WORLD" in open(os.path.join(REPO, "docker", "sim", "compose.yaml")).read()


def test_an_unknown_world_stops_the_scripts_before_anything_runs(tmp_path):
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    marker = tmp_path / "called"
    for tool in ("docker", "cmake", "ros2", "gz"):
        path = bin_dir / tool
        path.write_text(f'#!/bin/sh\necho {tool} >> "{marker}"\nexit 9\n')
        path.chmod(path.stat().st_mode | stat.S_IEXEC)
    env = env_without_world(SIM_WORLD="nowhere", PATH=f"{bin_dir}:{os.environ['PATH']}", GLIM_LOC_PYTHON="/nonexistent")
    for argv, code in ((["sim/scripts/record.sh", str(tmp_path / "rec")], 1), (["scripts/sim_eval.sh", "x"], 2),
                       (["sim/scripts/localize.sh", str(tmp_path / "loc")], 2)):
        done = subprocess.run(["bash", os.path.join(REPO, argv[0]), *argv[1:]], capture_output=True, text=True, env=env, cwd=tmp_path)
        assert done.returncode == code and "unknown SIM_WORLD" in done.stderr, (argv, done.stderr)
    assert not marker.exists() and not (tmp_path / "rec").exists() and not (tmp_path / "loc").exists()
    assert not os.path.exists(os.path.join(REPO, "out", "x"))


# --- the world files ---------------------------------------------------------------------------------------------

def world(path):
    return ET.parse(path).getroot().find("world")


def motion(path):
    plugin = world(path).find("include").find("plugin")
    segments = [(float(s.get("duration")), float(s.get("v0")), float(s.get("v1")), s.get("w"), float(s.get("w_amp", 0)),
                 float(s.get("w_cycles", 1))) for s in plugin.findall("segment")]
    return plugin, segments


def test_the_yard_has_the_profile_length_rig_and_physics_of_the_room():
    room_plugin, room = motion(ROOM)
    yard_plugin, yard = motion(YARD)
    assert sum(s[0] for s in room) == sum(s[0] for s in yard) == 60
    # one rig model, so one sensor model (sim/models/sim_eval_rig), and the same plugin settings
    for path in (ROOM, YARD):
        include = world(path).find("include")
        assert include.find("uri").text == "model://sim_eval_rig" and include.find("name").text == "rig"
    for key in ("joint_x", "joint_y", "joint_yaw", "pose_link", "pose_topic", "pose_rate"):
        assert room_plugin.find(key).text == yard_plugin.find(key).text
    for path in (ROOM, YARD):
        physics = world(path).find("physics")
        assert physics.find("max_step_size").text == "0.001" and physics.find("real_time_factor").text == "0"
    assert [p.get("filename") for p in world(ROOM).findall("plugin")] == [p.get("filename") for p in world(YARD).findall("plugin")]


def test_the_yard_is_faster_and_turns_at_least_twice():
    _, room = motion(ROOM)
    _, yard = motion(YARD)
    assert max(max(s[1], s[2]) for s in yard) > max(max(s[1], s[2]) for s in room)
    turns = [s for s in yard if s[3] == "bump" and s[4] * s[0] / 2 > math.radians(80)]
    assert len(turns) >= 2


def integrate(segments, x, y, dt=0.01):
    """The ScriptedMotion path (sim/plugins/scripted_motion): (x, y) every dt, from the segments."""
    yaw = 0.0
    points = [(x, y)]
    for duration, v0, v1, shape, amp, cycles in segments:
        for k in range(int(round(duration / dt))):
            s = k * dt / duration
            v = v0 + (v1 - v0) * (1 - math.cos(math.pi * s)) / 2
            w = {None: 0.0, "sine": amp * math.sin(2 * math.pi * cycles * s), "bump": amp * (1 - math.cos(2 * math.pi * s)) / 2}[shape]
            yaw += w * dt
            x += v * math.cos(yaw) * dt
            y += v * math.sin(yaw) * dt
            points.append((x, y))
    return points


def footprints(path):
    """(name, xmin, xmax, ymin, ymax, smaller side) of every model but the ground, by the bounding square of its pose and size."""
    out = []
    for model in world(path).findall("model"):
        if model.get("name") == "ground":
            continue
        pose = [float(v) for v in model.find("pose").text.split()]
        geometry = model.find("link/collision/geometry")
        if geometry.find("mesh") is not None:  # the bounding square of the mesh (pose = identity)
            (x0, x1), (y0, y1), _ = mesh_piece.bounds()
            out.append((model.get("name"), x0, x1, y0, y1, min(x1 - x0, y1 - y0)))
            continue
        if geometry.find("box") is not None:
            sx, sy, _ = (float(v) for v in geometry.find("box/size").text.split())
            half_x = (abs(sx * math.cos(pose[5])) + abs(sy * math.sin(pose[5]))) / 2
            half_y = (abs(sx * math.sin(pose[5])) + abs(sy * math.cos(pose[5]))) / 2
            side = min(sx, sy)
        else:
            half_x = half_y = side = float(geometry.find("cylinder/radius").text)
            side *= 2
        out.append((model.get("name"), pose[0] - half_x, pose[0] + half_x, pose[1] - half_y, pose[1] + half_y, side))
    return out


def test_the_yard_path_is_inside_the_free_space_and_clear_of_every_piece():
    plugin, segments = motion(YARD)
    start = [float(v) for v in world(YARD).find("include/pose").text.split()]
    points = integrate(segments, start[0], start[1])
    assert all(1.0 < x < 59.0 and 1.0 < y < 39.0 for x, y in points)
    for name, x0, x1, y0, y1, _ in footprints(YARD):
        gap = min(math.hypot(max(x0 - x, 0, x - x1), max(y0 - y, 0, y - y1)) for x, y in points)
        assert gap > 2.0, (name, gap)
    # the path covers a leg east, one north (beside the open area) and one west
    xs, ys = [p[0] for p in points], [p[1] for p in points]
    assert max(xs) > 40 and max(ys) > 30 and xs[-1] < 10


def test_the_yard_is_larger_than_the_room_with_thick_walls_and_an_open_area():
    boxes = {b[0]: b for b in footprints(YARD)}
    assert all(boxes[w][5] >= 2.5 for w in ("wall_south", "wall_north", "wall_west", "wall_east"))
    solid = [b for n, b in boxes.items() if n.startswith(("block", "wall_piece"))]
    assert len(solid) >= 4 and all(b[5] >= 2.5 for b in solid)
    inner = (boxes["wall_east"][1] - boxes["wall_west"][2], boxes["wall_north"][3] - boxes["wall_south"][4])
    assert inner == (60.0, 40.0)
    room = {b[0]: b for b in footprints(ROOM)}
    assert inner[0] * inner[1] > 3 * (room["wall_east"][1] - room["wall_west"][2]) * (room["wall_north"][3] - room["wall_south"][4])
    # one open area: no piece other than the perimeter east of x = 44
    assert all(b[1] > 0 and b[2] < 44 for n, b in boxes.items() if n != "mesh_piece" and (not n.startswith("wall_") or n.startswith("wall_piece")))
    # the farthest wall corner from the start is beyond the 50 m range of the LiDAR
    start = [float(v) for v in world(YARD).find("include/pose").text.split()]
    assert max(math.hypot(x - start[0], y - start[1]) for x in (0, 60) for y in (0, 40)) > 50
    # the models are unique, and the ground covers the walls
    names = [m.get("name") for m in world(YARD).findall("model")]
    assert len(names) == len(set(names))
    assert re.search(r"<size>70 50</size>", open(YARD).read())


# --- the yard with a mesh piece (issue 131) ----------------------------------------------------------------------

def test_the_mesh_world_is_the_yard_plus_one_mesh_model():
    yard, mesh = world(YARD), world(MESH)
    assert mesh.get("name") == "sim_eval_yard_mesh"
    assert ET.tostring(yard.find("include")) == ET.tostring(mesh.find("include"))
    assert [ET.tostring(m) for m in yard.findall("model")] == [ET.tostring(m) for m in mesh.findall("model") if m.get("name") != "mesh_piece"]
    piece = next(m for m in mesh.findall("model") if m.get("name") == "mesh_piece")
    assert [u.text for u in piece.iter("uri")] == [f"file:///ws/out/sim_meshes/{mesh_piece.NAME}"] * 2  # collision and visual
    assert piece.find("static").text == "true"


def test_the_mesh_piece_is_a_closed_outward_thick_non_box_solid_clear_of_the_path():
    tris = mesh_piece.triangles()
    assert len(tris) == 16  # two fans of 3 and two triangles on each of the 5 sides
    edges = {}
    for t in tris:
        for a, b in zip(t, t[1:] + t[:1]):
            edges[(a, b)] = edges.get((a, b), 0) + 1
    assert all(edges.get((b, a)) == c for (a, b), c in edges.items())  # closed: every edge is used once each way
    cx = sum(p[0] for t in tris for p in t) / (3 * len(tris))
    cy = sum(p[1] for t in tris for p in t) / (3 * len(tris))
    for t in tris:  # outward: the normal points away from the centre
        n = mesh_piece.normal(t)
        mx, my, mz = (sum(p[k] for p in t) / 3 for k in range(3))
        assert n[0] * (mx - cx) + n[1] * (my - cy) + n[2] * (mz - 1.0) > 0
    assert any(0.1 < abs(mesh_piece.normal(t)[2]) < 0.99 for t in tris)  # one face neither horizontal nor vertical
    (x0, x1), (y0, y1), (z0, z1) = mesh_piece.bounds()
    assert min(x1 - x0, y1 - y0) >= 2.5 and z0 == 0.0 and z1 > 2.0  # thicker than the 2 m voxel
    plugin, segments = motion(MESH)
    start = [float(v) for v in world(MESH).find("include/pose").text.split()]
    points = integrate(segments, start[0], start[1])
    feet = {f[0]: f for f in footprints(MESH)}
    _, a0, a1, b0, b1, _ = feet["mesh_piece"]
    assert min(math.hypot(max(a0 - x, 0, x - a1), max(b0 - y, 0, y - b1)) for x, y in points) > 2.0
    assert a1 < 59.0 and all(f[2] < 44 for n, f in feet.items() if n != "mesh_piece" and (not n.startswith("wall_") or n.startswith("wall_piece")))


def test_the_script_writes_an_ascii_stl_with_the_same_facets(tmp_path):
    script = os.path.join(REPO, "sim", "scripts", "mesh_piece.py")
    done = subprocess.run([sys.executable, script, "write", str(tmp_path / "m")], capture_output=True, text=True)
    assert done.returncode == 0 and "triangles 16" in done.stdout
    text = (tmp_path / "m" / mesh_piece.NAME).read_text()
    assert text.startswith("solid yard_piece") and text.count("facet normal") == 16 and text.count("vertex") == 48
    assert subprocess.run([sys.executable, script], capture_output=True).returncode == 2


def prepare(world_name, tmp_path, python_stub=None, errexit=False):
    """Run sim_world_prepare in a copy of the scripts whose /ws/out is replaced by tmp_path; python_stub is the body of a
    fake python3 put first on the PATH. Prints "after" when the shell goes on (errexit: as record.sh does, with set -e)."""
    scripts = tmp_path / "s"
    scripts.mkdir(exist_ok=True)
    (scripts / "mesh_piece.py").write_text(open(os.path.join(REPO, "sim", "scripts", "mesh_piece.py")).read())
    helper = open(HELPER).read().replace("/ws/out/sim_meshes", str(tmp_path / "meshes"))
    (scripts / "sim_world.sh").write_text(helper)
    env = env_without_world(SIM_WORLD=world_name)
    if python_stub is not None:
        (tmp_path / "bin").mkdir(exist_ok=True)
        stub = tmp_path / "bin" / "python3"
        stub.write_text("#!/bin/bash\n" + python_stub + "\n")
        stub.chmod(0o755)
        env["PATH"] = f"{tmp_path / 'bin'}:{env['PATH']}"
    head = "set -e; " if errexit else ""
    return subprocess.run(["bash", "-c", f'{head}source "{scripts}/sim_world.sh"; sim_world_select; sim_world_prepare; echo after'],
                          capture_output=True, text=True, env=env)


def test_prepare_writes_the_stl_only_for_the_mesh_world(tmp_path):
    assert prepare("sim_eval_yard", tmp_path).returncode == 0 and not (tmp_path / "meshes").exists()
    done = prepare("sim_eval_yard_mesh", tmp_path)
    assert done.returncode == 0 and (tmp_path / "meshes" / mesh_piece.NAME).stat().st_size > 1000
    assert "sim_world_prepare" in "\n".join(code_lines("sim/scripts/record.sh"))


def test_prepare_failures_are_not_swallowed(tmp_path):
    # the script fails (a stubbed python3): the function fails, and under set -e (record.sh) nothing after it runs
    done = prepare("sim_eval_yard_mesh", tmp_path, python_stub="exit 1", errexit=True)
    assert done.returncode == 1 and "after" not in done.stdout
    assert "after" in prepare("sim_eval_yard_mesh", tmp_path, python_stub="exit 1").stdout  # and returns, so the code is the function's
    (tmp_path / "meshes").mkdir(exist_ok=True)  # a stale STL from an earlier run must not hide the failure
    (tmp_path / "meshes" / mesh_piece.NAME).write_text("solid stale\n")
    assert prepare("sim_eval_yard_mesh", tmp_path, python_stub="exit 1", errexit=True).returncode == 1
    (tmp_path / "meshes" / mesh_piece.NAME).unlink()
    # the script succeeds without writing the STL: sdf2map would only warn, so the function refuses
    done = prepare("sim_eval_yard_mesh", tmp_path, python_stub="exit 0", errexit=True)
    assert done.returncode == 1 and "after" not in done.stdout and "missing or empty" in done.stderr
    (tmp_path / "meshes" / mesh_piece.NAME).write_text("")  # an empty file is as bad
    assert "missing or empty" in prepare("sim_eval_yard_mesh", tmp_path, python_stub="exit 0").stderr


def test_record_calls_the_prepare_hook_after_the_selection():
    lines = code_lines("sim/scripts/record.sh")
    assert "set -euo pipefail" in lines  # a failing hook stops the script
    assert lines.count("sim_world_prepare") == 1 and lines.index("sim_world_prepare") == lines.index("sim_world_select || exit 1") + 1


def test_the_mesh_model_stays_at_the_world_origin():
    piece = next(m for m in world(MESH).findall("model") if m.get("name") == "mesh_piece")
    assert [float(v) for v in piece.find("pose").text.split()] == [0.0] * 6  # the STL holds world coordinates
    assert not piece.findall("link/pose") and not list(piece.iter("scale"))


def test_the_footprint_is_at_least_2_5_m_wide_in_every_direction():
    pts = mesh_piece.FOOTPRINT
    widths = []
    for (x0, y0), (x1, y1) in zip(pts, pts[1:] + pts[:1]):  # convex: the least width is across an edge
        length = math.hypot(x1 - x0, y1 - y0)
        widths.append(max(abs((x1 - x0) * (y - y0) - (y1 - y0) * (x - x0)) / length for x, y in pts))
    assert min(widths) >= 2.5, widths


def test_the_written_stl_has_its_normals_and_winding_outward(tmp_path):
    subprocess.run([sys.executable, os.path.join(REPO, "sim", "scripts", "mesh_piece.py"), "write", str(tmp_path)], check=True,
                   capture_output=True)
    facets, normal = [], None
    for line in (tmp_path / mesh_piece.NAME).read_text().splitlines():
        words = line.split()
        if words[:2] == ["facet", "normal"]:
            normal, verts = [float(v) for v in words[2:]], []
        elif words[:1] == ["vertex"]:
            verts.append([float(v) for v in words[1:]])
        elif words[:1] == ["endfacet"]:
            facets.append((normal, verts))
    assert len(facets) == 16
    cx = sum(v[0] for _, vs in facets for v in vs) / 48
    cy = sum(v[1] for _, vs in facets for v in vs) / 48
    for stated, (a, b, c) in facets:
        u, w = [b[i] - a[i] for i in range(3)], [c[i] - a[i] for i in range(3)]
        cross = [u[1] * w[2] - u[2] * w[1], u[2] * w[0] - u[0] * w[2], u[0] * w[1] - u[1] * w[0]]
        norm = math.sqrt(sum(v * v for v in cross))
        assert sum(cross[i] / norm * stated[i] for i in range(3)) > 0.999  # the winding gives the stated normal
        mid = [(a[i] + b[i] + c[i]) / 3 for i in range(3)]
        assert cross[0] * (mid[0] - cx) + cross[1] * (mid[1] - cy) + cross[2] * (mid[2] - 1.0) > 0  # and it points outward


def test_the_mesh_world_is_selected_with_one_thread():
    assert select(SIM_WORLD="sim_eval_yard_mesh")[:2] == (0, ["sim_eval_yard_mesh", "1"])


# --- the yard with a closed-loop run (issue 80) ------------------------------------------------------------------

LAP_SEGMENTS = 8  # four straights and four turns


def loop_laps(path=LOOP):
    """(segments before the loop, the laps as lists of LAP_SEGMENTS segments, segments after)."""
    _, segments = motion(path)
    first = next(i for i, s in enumerate(segments) if s[3] == "bump")
    prefix = first - 1  # the first segment of a lap is the short straight before the first turn
    n_laps = (len(segments) - prefix - 2) // LAP_SEGMENTS
    laps = [segments[prefix + k * LAP_SEGMENTS: prefix + (k + 1) * LAP_SEGMENTS] for k in range(n_laps)]
    return segments[:prefix], laps, segments[prefix + n_laps * LAP_SEGMENTS:]


def test_the_loop_world_is_the_yard_with_another_run():
    yard, loop = world(YARD), world(LOOP)
    assert loop.get("name") == "sim_eval_yard_loop"
    assert [ET.tostring(m) for m in yard.findall("model")] == [ET.tostring(m) for m in loop.findall("model")]
    assert ET.tostring(yard.find("physics")) == ET.tostring(loop.find("physics"))
    yard_plugin, _ = motion(YARD)
    loop_plugin, segments = motion(LOOP)
    for key in ("joint_x", "joint_y", "joint_yaw", "pose_link", "pose_topic", "pose_rate"):
        assert yard_plugin.find(key).text == loop_plugin.find(key).text
    assert world(LOOP).find("include/uri").text == "model://sim_eval_rig"
    assert sum(s[0] for s in segments) == pytest.approx(600.0, abs=1e-6)  # SIM_DURATION=600 runs all of it


def test_the_loop_has_thirteen_identical_laps_of_four_straights_and_four_turns():
    before, laps, after = loop_laps()
    assert len(laps) == 13 and all(lap == laps[0] for lap in laps)
    assert [s[3] for s in laps[0]] == [None, "bump"] * 4 and all(s[1] == s[2] == 2 for s in laps[0])
    for turn in laps[0][1::2]:  # each turn is 90 degrees to the left (w_amp * duration / 2)
        assert turn[4] * turn[0] / 2 == pytest.approx(math.pi / 2, abs=1e-4)
    assert [s[:3] for s in before] == [(2, 0, 0), (3, 0, 2)] and [s[:3] for s in after] == [(5, 2, 0), (1.1, 0, 0)]


def test_the_loop_closes_within_5_cm_per_lap_and_keeps_2_m_from_every_piece():
    plugin, segments = motion(LOOP)
    before, laps, _ = loop_laps()
    start = [float(v) for v in world(LOOP).find("include/pose").text.split()]
    points = integrate(segments, start[0], start[1])
    t0 = sum(s[0] for s in before)
    lap_s = sum(s[0] for s in laps[0])
    ends = [points[int(round((t0 + k * lap_s) / 0.01))] for k in range(len(laps) + 1)]
    assert all(math.hypot(e[0] - ends[0][0], e[1] - ends[0][1]) < 0.05 for e in ends)
    assert all(1.0 < x < 59.0 and 1.0 < y < 39.0 for x, y in points)
    for name, x0, x1, y0, y1, _ in footprints(LOOP):
        gap = min(math.hypot(max(x0 - x, 0, x - x1), max(y0 - y, 0, y - y1)) for x, y in points[::10])
        assert gap > 2.0, (name, gap)
    # it is a loop: the lap spans more than 15 m both ways, and the run is not the yard's path
    xs, ys = [p[0] for p in points], [p[1] for p in points]
    assert max(xs) - min(xs) > 15 and max(ys) - min(ys) > 30


def test_the_generated_hour_world_is_the_loop_for_3600_s_and_the_600_s_world_is_unchanged(tmp_path):
    base = open(LOOP).read()
    same, laps = loop_world.generate(base, "sim_eval_yard_loop", 600)
    assert same == base and laps == 13                       # the generator reproduces the shipped world byte for byte
    path = tmp_path / "hour.sdf"
    path.write_text(loop_world.generate(base, "sim_eval_yard_loop_1h", 3600)[0])
    assert world(str(path)).get("name") == "sim_eval_yard_loop_1h"
    assert [ET.tostring(m) for m in world(LOOP).findall("model")] == [ET.tostring(m) for m in world(str(path)).findall("model")]
    _, segments = motion(str(path))
    assert sum(s[0] for s in segments) == pytest.approx(3600.0, abs=1e-6)
    before, laps_, after = loop_laps(str(path))
    assert len(laps_) == 79 and len(before) == 2 and len(after) == 2 and after[-1][0] == pytest.approx(11.3)  # the spare 10.2 s are held at the end
    assert all(lap == laps_[0] for lap in laps_) and laps_[0] == loop_laps()[1][0]
    start = [float(v) for v in world(str(path)).find("include/pose").text.split()]
    points = integrate(segments, start[0], start[1])
    t0, lap_s = sum(s[0] for s in before), sum(s[0] for s in laps_[0])
    ends = [points[int(round((t0 + k * lap_s) / 0.01))] for k in range(len(laps_) + 1)]
    assert all(math.hypot(e[0] - ends[0][0], e[1] - ends[0][1]) < 0.05 for e in ends)   # 79 laps, every one closed
    for name, x0, x1, y0, y1, _ in footprints(str(path)):
        assert min(math.hypot(max(x0 - x, 0, x - x1), max(y0 - y, 0, y - y1)) for x, y in points[::10]) > 2.0, name
    for bad in (50.0, 20.0):
        with pytest.raises(ValueError):
            loop_world.generate(base, "x", bad)


def test_prepare_writes_the_hour_world_of_3600_s_from_the_shipped_loop(tmp_path):
    scripts, worlds = tmp_path / "sim" / "scripts", tmp_path / "sim" / "worlds"
    scripts.mkdir(parents=True)
    worlds.mkdir()
    (worlds / "sim_eval_yard_loop.sdf").write_text(open(LOOP).read())
    (scripts / "loop_world.py").write_text(open(os.path.join(REPO, "sim", "scripts", "loop_world.py")).read())
    (scripts / "sim_world.sh").write_text(open(HELPER).read().replace("/ws/out", str(tmp_path / "out")))
    done = subprocess.run(["bash", "-c", f'source "{scripts}/sim_world.sh"; sim_world_select && sim_world_prepare && echo "$(sim_world_sdf)"'],
                          capture_output=True, text=True, env=env_without_world(SIM_WORLD="sim_eval_yard_loop_1h"))
    generated = tmp_path / "out" / "sim_worlds" / "sim_eval_yard_loop_1h.sdf"
    assert done.returncode == 0 and done.stdout.strip() == str(generated), done
    assert sum(s[0] for s in motion(str(generated))[1]) == pytest.approx(3600.0, abs=1e-6) and world(str(generated)).get("name") == "sim_eval_yard_loop_1h"


def test_the_hour_world_is_selected_by_name_and_its_sdf_is_the_generated_one():
    out = subprocess.run(["bash", "-c", f'source "{HELPER}"; SIM_WORLD=sim_eval_yard_loop_1h; sim_world_select && sim_world_sdf; '
                          f'SIM_WORLD=sim_eval_yard_loop; sim_world_select && sim_world_sdf'], capture_output=True, text=True, env=env_without_world())
    assert out.stdout.split() == ["/ws/out/sim_worlds/sim_eval_yard_loop_1h.sdf", "sim/worlds/sim_eval_yard_loop.sdf"], out


# --- localize.sh and the compose pass-through, run with stubs ----------------------------------------------------

def run_localize(tmp_path, world):
    """Run a copy of localize.sh with stubs for the Python and the two binaries; returns the logged command lines."""
    root = tmp_path / "repo"
    (root / "sim" / "scripts").mkdir(parents=True)
    (root / "glim_localization" / "config").mkdir(parents=True)
    (root / "glim_localization" / "config" / "config_sensors.json").write_text("{}")
    for name in ("localize.sh", "sim_world.sh"):
        text = open(os.path.join(REPO, "sim", "scripts", name)).read()
        (root / "sim" / "scripts" / name).write_text(text.replace("build_dir=/ws/build/core", f"build_dir={tmp_path}/core"))
    log = tmp_path / "log"
    log.write_text("")
    gen = f'#!/bin/bash\nl="$(basename "$0")"; for a in "$@"; do l="$l <$a>"; done; echo "$l" >> {log}\n'
    (tmp_path / "core" / "tools").mkdir(parents=True)
    for tool in ("map_compiler", "glim_localization_replay"):
        (tmp_path / "core" / "tools" / tool).write_text(gen)
    fakepy = tmp_path / "fakepy"
    fakepy.write_text(gen + 'case "$2" in *sim_duration*) echo 60;; esac\n'
                      'if [ "$1" = -c ] && [[ "$2" == *one_thread* ]]; then /bin/mkdir -p "$5"; fi\n'
                      'if [ "$1" = - ]; then /bin/cat > /dev/null; fi\nexit 0\n')
    for path in [fakepy, *(tmp_path / "core" / "tools").iterdir()]:
        path.chmod(0o755)
    out = tmp_path / "o"
    (out / "bag").mkdir(parents=True)
    for name in ("traj_gt.txt", "map.pcd"):
        (out / name).write_text("")
    env = env_without_world(GLIM_LOC_PYTHON=str(fakepy))
    if world is not None:
        env["SIM_WORLD"] = world
    done = subprocess.run(["bash", str(root / "sim" / "scripts" / "localize.sh"), str(out)], capture_output=True, text=True,
                          env=env, stdin=subprocess.DEVNULL, timeout=60)
    assert done.returncode == 0, done.stderr
    return log.read_text().splitlines()


@pytest.mark.parametrize("world", [None, "", "sim_eval_room"])
def test_localize_keeps_the_shipped_threads_in_the_room(tmp_path, world):
    lines = run_localize(tmp_path, world)
    assert any(l.startswith("map_compiler") for l in lines)
    assert not any("--num-threads" in l for l in lines) and not any("one_thread_config" in l for l in lines)


def test_localize_uses_one_thread_in_the_yard(tmp_path):
    lines = run_localize(tmp_path, "sim_eval_yard")
    compiler = next(l for l in lines if l.startswith("map_compiler"))
    assert "<--num-threads> <1>" in compiler and compiler.index("--num-threads") < compiler.index("--export-pcd")
    assert sum("one_thread_config" in l for l in lines) == 1
    assert any(l.startswith("glim_localization_replay") for l in lines)


def test_compose_passes_sim_world_to_both_services():
    section = None
    seen = {}
    for line in open(os.path.join(REPO, "docker", "sim", "compose.yaml")):
        match = re.match(r"^  ([a-z_-]+):\s*$", line)
        if match:
            section = match.group(1)
        if re.match(r"^      - SIM_WORLD\s*$", line):
            seen[section] = True
    assert seen.get("sim") and seen.get("loc")


# --- the yard for building a map with GLIM (issue 147) -----------------------------------------------------------------

YARD_MAP = os.path.join(WORLDS, "sim_eval_yard_map.sdf")


def test_the_map_world_is_the_yard_with_another_run_and_is_selected_with_one_thread():
    yard, mapped = world(YARD), world(YARD_MAP)
    assert mapped.get("name") == "sim_eval_yard_map"
    assert [ET.tostring(m) for m in yard.findall("model")] == [ET.tostring(m) for m in mapped.findall("model")]
    assert ET.tostring(yard.find("physics")) == ET.tostring(mapped.find("physics"))
    yard_plugin, _ = motion(YARD)
    map_plugin, segments = motion(YARD_MAP)
    for key in ("joint_x", "joint_y", "joint_yaw", "pose_link", "pose_topic", "pose_rate"):
        assert yard_plugin.find(key).text == map_plugin.find(key).text
    assert mapped.find("include/uri").text == "model://sim_eval_rig"
    assert sum(s[0] for s in segments) == pytest.approx(205.4, abs=1e-6)  # SIM_DURATION=205
    assert select(SIM_WORLD="sim_eval_yard_map")[:2] == (0, ["sim_eval_yard_map", "1"])


def map_laps():
    """(the two segments before the loop, the full first lap, the second lap without its closing straight, the spur and rest)."""
    _, segments = motion(YARD_MAP)
    n = 10  # a lap is ten segments: straight, slalom, turn, straight, turn, straight, turn, straight, turn, straight
    return segments[:2], segments[2:2 + n], segments[2 + n:2 + 2 * n - 1], segments[2 + 2 * n - 1:]


def test_the_map_world_drives_a_lap_then_leaves_the_loop_for_a_ramp_and_a_rest():
    before, lap1, lap2, spur = map_laps()
    assert [s[:3] for s in before] == [(2, 0, 0), (4, 0, 1.5)]
    assert lap2 == lap1[:-1] and all(s[1] == s[2] == 1.5 for s in lap1)
    turns = [s for s in lap1 if s[3] == "bump"]
    assert len(turns) == 4 and all(s[4] < 0 and abs(s[4]) * s[0] / 2 == pytest.approx(math.pi / 2, abs=1e-3) for s in turns)  # right turns of 90 deg
    assert sum(s[0] for s in lap1) == pytest.approx(83.88, abs=1e-6)
    assert [s[:3] for s in spur[1:]] == [(8, 1.5, 0), (20, 0, 0)]  # a ramp of 8 s (6 m) to rest, then 20 s of rest
    assert spur[0][3] == "bump" and spur[0][4] < 0 and abs(spur[0][4]) * spur[0][0] / 2 == pytest.approx(math.radians(135), abs=1e-3)
    assert sum(s[0] for s in motion(YARD_MAP)[1]) == pytest.approx(205.4, abs=1e-6)  # SIM_DURATION=205


def test_the_map_world_starts_at_least_1_m_from_the_origin_closes_the_first_lap_and_keeps_2_m_from_every_piece():
    _, segments = motion(YARD_MAP)
    before, lap1, _, _ = map_laps()
    start = [float(v) for v in world(YARD_MAP).find("include/pose").text.split()]
    assert math.hypot(start[0], start[1]) >= 1.0
    points = integrate(segments, start[0], start[1])
    t0, lap_s = sum(s[0] for s in before), sum(s[0] for s in lap1)
    a, b = points[int(round(t0 / 0.01))], points[int(round((t0 + lap_s) / 0.01))]
    assert math.hypot(a[0] - b[0], a[1] - b[1]) < 0.05
    assert all(1.0 < x < 59.0 and 1.0 < y < 39.0 for x, y in points)
    for name, x0, x1, y0, y1, _ in footprints(YARD_MAP):
        gap = min(math.hypot(max(x0 - x, 0, x - x1), max(y0 - y, 0, y - y1)) for x, y in points[::5])
        assert gap > 2.0, (name, gap)


def test_the_map_world_ends_at_rest_far_from_the_yard_lap_and_drives_2_3_m_of_the_start_straight_a_third_time():
    _, segments = motion(YARD_MAP)
    start = [float(v) for v in world(YARD_MAP).find("include/pose").text.split()]
    points = integrate(segments, start[0], start[1])
    _, yard_segments = motion(YARD)
    yard_start = [float(v) for v in world(YARD).find("include/pose").text.split()]
    bench = integrate(yard_segments, yard_start[0], yard_start[1])[::10]
    far = lambda p: min(math.hypot(p[0] - x, p[1] - y) for x, y in bench)
    assert far(points[-1]) >= 5.0                                  # the end point is beyond the reach of the ground returns (4.5 m)
    assert all(points[-k] == points[-1] for k in (1, 100, 1999))   # at rest at the end point
    # The second lap is shortened, not removed: it joins the start straight again and the spur leaves it after about 2.3 m
    # (x 7.2 to 9.5, y within 0.15 m of the straight), a third pass over a stretch that the first two laps drove.
    # Its turn swings out less than 5 m east of the leave point, so the straight is not driven to its end (x = 23).
    before, lap1, lap2, spur = map_laps()
    spur_points = points[int(round(sum(s[0] for s in before + lap1 + lap2) / 0.01)):]
    later = points[int(round(sum(s[0] for s in before + lap1 + lap2[:-1]) / 0.01)):]  # the last turn of the second lap and the spur
    third = [x for x, y in later if abs(y - start[1]) < 0.15 and x >= 7.2]
    assert third and 2.1 < max(third) - 7.2 < 2.5, max(third) - 7.2
    assert max(x for x, _ in spur_points) < spur_points[0][0] + 5.0 and min(y for _, y in spur_points) < start[1] - 8


def test_the_map_path_covers_the_yard_lap_within_one_metre():
    _, yard_segments = motion(YARD)
    yard_start = [float(v) for v in world(YARD).find("include/pose").text.split()]
    _, segments = motion(YARD_MAP)
    start = [float(v) for v in world(YARD_MAP).find("include/pose").text.split()]
    bench = integrate(yard_segments, yard_start[0], yard_start[1])[::50]
    path = integrate(segments, start[0], start[1])[::10]
    far = max(min(math.hypot(a - x, b - y) for x, y in path) for a, b in bench)
    assert far < 1.0, far  # the ground returns of the LiDAR reach about 4.5 m, so the map holds every point of the lap


# --- the corridor and its control (issue 145) --------------------------------------------------------------------

CORRIDOR = os.path.join(WORLDS, "sim_eval_corridor.sdf")
CORRIDOR_FEAT = os.path.join(WORLDS, "sim_eval_corridor_feat.sdf")
RIG = os.path.join(REPO, "sim", "models", "sim_eval_rig", "model.sdf")
# Phase B of the corridor, by the IMU x of the ground truth (docs/sim_eval.md, "Corridor"): written down before the
# first recording, and checked here against the geometry and the LiDAR range, not fitted to any data.
PHASE_B = (72.4, 179.9)


def lidar():
    """(x offset of the LiDAR in the IMU frame, its maximum range), from the rig model."""
    sensor = next(s for s in ET.parse(RIG).getroot().iter("sensor") if s.get("type") == "gpu_lidar")
    return float(sensor.find("pose").text.split()[0]), float(sensor.find("lidar/range/max").text)


def solids(path):
    """name -> (xmin, xmax, ymin, ymax) of every model that is not a ground plane (boxes are axis-aligned here or bounded by
    their rotated square, cylinders by their square)."""
    out = {}
    for model in world(path).findall("model"):
        geometry = model.find("link/collision/geometry")
        if geometry.find("plane") is not None:
            continue
        pose = [float(v) for v in model.find("pose").text.split()]
        if geometry.find("box") is not None:
            sx, sy, _ = (float(v) for v in geometry.find("box/size").text.split())
            half_x = (abs(sx * math.cos(pose[5])) + abs(sy * math.sin(pose[5]))) / 2
            half_y = (abs(sx * math.sin(pose[5])) + abs(sy * math.cos(pose[5]))) / 2
        else:
            half_x = half_y = float(geometry.find("cylinder/radius").text)
        out[model.get("name")] = (pose[0] - half_x, pose[0] + half_x, pose[1] - half_y, pose[1] + half_y)
    return out


def corridor_path(path):
    _, segments = motion(path)
    start = [float(v) for v in world(path).find("include/pose").text.split()]
    return segments, integrate(segments, start[0], start[1])


def gap(box, x, y):
    x0, x1, y0, y1 = box
    return math.hypot(max(x0 - x, 0, x - x1), max(y0 - y, 0, y - y1))


def test_the_corridor_worlds_are_selected_with_one_thread_and_share_the_rig_and_physics_of_the_room():
    for name in ("sim_eval_corridor", "sim_eval_corridor_feat"):
        assert select(SIM_WORLD=name)[:2] == (0, [name, "1"])
    room_plugin, _ = motion(ROOM)
    for path in (CORRIDOR, CORRIDOR_FEAT):
        plugin, _ = motion(path)
        for key in ("joint_x", "joint_y", "joint_yaw", "pose_link", "pose_topic", "pose_rate"):
            assert plugin.find(key).text == room_plugin.find(key).text
        assert world(path).find("include/uri").text == "model://sim_eval_rig"
        assert ET.tostring(world(path).find("physics")) == ET.tostring(world(ROOM).find("physics"))
        assert [p.get("filename") for p in world(path).findall("plugin")] == [p.get("filename") for p in world(ROOM).findall("plugin")]


def test_the_corridor_profile_is_124_s_a_turn_in_place_then_straight_east_with_a_speed_dip_inside_phase_b():
    segments, points = corridor_path(CORRIDOR)
    assert sum(s[0] for s in segments) == 124  # SIM_DURATION=124
    assert [s[:3] for s in segments] == [(2, 0, 0), (8, 0, 0), (3, 0, 2), (51, 2, 2), (4, 2, 1), (10, 1, 1), (4, 1, 2), (36, 2, 2), (2, 2, 0), (4, 0, 0)]
    # one turn, in place at the start (the gyro check of check_data.py needs a yaw rate above 0.3 rad/s): 360 deg, peak 1.57 rad/s
    turn = segments[1]
    assert turn[3] == "bump" and turn[4] * turn[0] / 2 == pytest.approx(2 * math.pi, abs=1e-6) and turn[4] > 0.3
    assert all(s[3] is None for i, s in enumerate(segments) if i != 1)  # yaw 0 again after the turn, for the rest of the path
    assert all(abs(y) < 0.01 for _, y in points)  # the integrated turn leaves a yaw of 2 pi up to the step error
    at = lambda t: points[int(round(t / 0.01))][0]
    assert at(0) == at(10) == 5 and at(13) == pytest.approx(8, abs=0.03)  # integrate() lags by one step of 0.01 s
    dip = (at(64), at(82))  # from the start of the slow-down to the end of the speed-up
    assert dip == (pytest.approx(110, abs=0.03), pytest.approx(132, abs=0.03))
    assert PHASE_B[0] < dip[0] and dip[1] < PHASE_B[1]
    assert points[-1][0] == pytest.approx(206, abs=0.03) and all(points[-k] == points[-1] for k in (1, 200, 399))
    assert points[-1][0] > PHASE_B[1] + 25  # at rest in phase C for the last 4 s


def test_the_corridor_is_4_m_wide_with_thick_plain_walls_and_the_ground_under_every_wall():
    boxes = solids(CORRIDOR)
    south, north, end = boxes["corridor_south"], boxes["corridor_north"], boxes["corridor_end"]
    assert (south[3], north[2]) == (-2.0, 2.0) and south[2] == -4.5 and north[3] == 4.5
    assert south[:2] == north[:2] == (22.5, 230.0) and end[:2] == (230.0, 232.5) and end[2] <= -4.5 and end[3] >= 4.5
    # the mouth: the lobby east wall leaves y -2..2 open, from x 20 to 22.5
    assert boxes["wall_east_south"] == (20.0, 22.5, -6.0, -2.0) and boxes["wall_east_north"] == (20.0, 22.5, 2.0, 6.0)
    text = open(CORRIDOR).read()
    assert re.search(r"<pose>127.5 0 0 0 0 0</pose>", text) and re.search(r"<size>210 9</size>", text)  # x 22.5..232.5, y -4.5..4.5
    assert re.search(r"<pose>10 0 0 0 0 0</pose>", text) and re.search(r"<size>25 17</size>", text)    # x -2.5..22.5, y -8.5..8.5
    names = [m.get("name") for m in world(CORRIDOR).findall("model")]
    assert len(names) == len(set(names))


@pytest.mark.parametrize("path,clearance", [(CORRIDOR, 2.0), (CORRIDOR_FEAT, 1.5)])
def test_the_corridor_path_keeps_its_clearance_to_every_piece(path, clearance):
    _, points = corridor_path(path)
    for name, box in solids(path).items():
        g = min(gap(box, x, y) for x, y in points[::10])
        assert g >= clearance - 0.01, (name, g)


def test_phase_b_sees_only_the_two_side_walls_and_its_bounds_follow_from_the_geometry_and_the_range():
    offset, max_range = lidar()
    assert (offset, max_range) == (0.10, 50.0)
    boxes = solids(CORRIDOR)
    walls = ("corridor_south", "corridor_north")
    mouth, end = boxes["corridor_south"][0], boxes["corridor_end"][0]
    assert PHASE_B == (round(mouth + max_range - offset, 3), round(end - max_range - offset, 3))
    _, points = corridor_path(CORRIDOR)
    in_b = [(x + offset, y) for x, y in points if PHASE_B[0] < x < PHASE_B[1]]
    assert len(in_b) > 100 * 50
    for name, box in boxes.items():
        if name in walls:  # the side walls: their ends (the mouth and the end) are out of range
            assert all(x - box[0] > max_range and box[1] - x > max_range for x, _ in in_b)
        else:
            assert all(gap(box, x, y) > max_range for x, y in in_b), name
    # tight: just outside B the mouth or the end wall is within range
    assert gap((mouth, mouth, -2, 2), PHASE_B[0] - 0.01 + offset, 0) < max_range
    assert gap(boxes["corridor_end"], PHASE_B[1] + 0.01 + offset, 0) < max_range


def test_the_control_is_the_corridor_plus_21_pillars_every_10_m_alternating_on_the_inner_wall_faces():
    plain, feat = world(CORRIDOR), world(CORRIDOR_FEAT)
    assert feat.get("name") == "sim_eval_corridor_feat"
    same = lambda e: ET.tostring(e).strip()  # without the whitespace after the element
    plain_models = [same(m) for m in plain.findall("model")]
    feat_models = feat.findall("model")
    assert [same(m) for m in feat_models[:len(plain_models)]] == plain_models
    for key in ("physics", "include", "scene", "gravity"):
        assert same(plain.find(key)) == same(feat.find(key))
    pillars = feat_models[len(plain_models):]
    assert len(pillars) == 21
    boxes = solids(CORRIDOR_FEAT)
    for k, model in enumerate(pillars):
        assert model.get("name") == f"corridor_pillar_{k:02d}"
        assert model.find("link/collision/geometry/box/size").text == "0.5 0.5 3"
        x0, x1, y0, y1 = boxes[model.get("name")]
        assert (x0 + x1) / 2 == 25 + 10 * k
        assert (y0, y1) == ((1.5, 2.0) if k % 2 == 0 else (-2.0, -1.5))  # on the inner face, 0.5 m into the corridor


# --- fast rotation (issue 145) -----------------------------------------------------------------------------------

SPIN = os.path.join(WORLDS, "sim_eval_yard_spin.sdf")
SPIN_RATES = (0.5, 1.0, 2.0, 3.0)  # the peak yaw rate of each step [rad/s], in the order of the run
SPIN_STEP = ("stop", "spin", "hold", "start", "shake", "cruise")  # the six segments of a step


def spin_phases(segments):
    """name -> (start, end) [s] of every segment of the run by simulation time: P0 (the first three), then
    <kind><k> for step k = 1..4 and kind in SPIN_STEP, then stop5 and end."""
    names = ["p0_hold", "p0_start", "p0_cruise"] + [f"{kind}{k}" for k in range(1, 5) for kind in SPIN_STEP] + ["stop5", "end"]
    assert len(names) == len(segments)
    out, t = {}, 0.0
    for name, s in zip(names, segments):
        out[name] = (t, t + s[0])
        t += s[0]
    return out


def test_the_spin_world_is_the_yard_with_another_run_selected_with_one_thread():
    assert select(SIM_WORLD="sim_eval_yard_spin")[:2] == (0, ["sim_eval_yard_spin", "1"])
    yard, spin = world(YARD), world(SPIN)
    assert spin.get("name") == "sim_eval_yard_spin"
    assert [ET.tostring(m) for m in yard.findall("model")] == [ET.tostring(m) for m in spin.findall("model")]  # the same map
    assert ET.tostring(yard.find("physics")) == ET.tostring(spin.find("physics"))
    assert [p.get("filename") for p in yard.findall("plugin")] == [p.get("filename") for p in spin.findall("plugin")]
    for key in ("uri", "name", "pose"):
        assert yard.find("include/" + key).text == spin.find("include/" + key).text
    yard_plugin, _ = motion(YARD)
    spin_plugin, _ = motion(SPIN)
    for key in ("joint_x", "joint_y", "joint_yaw", "pose_link", "pose_topic", "pose_rate"):
        assert yard_plugin.find(key).text == spin_plugin.find(key).text


def test_the_spin_run_is_a_ladder_of_four_rates_with_a_full_turn_and_a_shake_each_in_105_s():
    _, segments = motion(SPIN)
    assert sum(s[0] for s in segments) == pytest.approx(105.0, abs=1e-6)  # SIM_DURATION=105 runs all of it
    assert segments[:3] == [(2, 0, 0, None, 0, 1), (2, 0, 1, None, 0, 1), (3, 1, 1, None, 0, 1)]
    for k, rate in enumerate(SPIN_RATES):
        stop, spin, hold, start, shake, cruise = segments[3 + 6 * k: 9 + 6 * k]
        assert [s[1:4] for s in (stop, hold, start, cruise)] == [(1, 0, None), (0, 0, None), (0, 1, None), (1, 1, None)]
        assert (stop[0], hold[0], start[0], cruise[0]) == (1, 4, 1, 3)
        # a spin in place: peak rate A, one full turn (w_amp * duration / 2)
        assert spin[1:5] == (0, 0, "bump", rate) and spin[4] * spin[0] / 2 == pytest.approx(2 * math.pi, abs=1e-6)
        # a shake at 1 m/s: a sine of amplitude A, two whole cycles in 2 s (zero net yaw), left first in steps 1 and 3
        assert shake == (2, 1, 1, "sine", rate if k % 2 == 0 else -rate, 2)
    assert segments[27][:4] == (1, 1, 0, None) and segments[28][1:4] == (0, 0, None) and len(segments) == 29


def test_the_spin_phases_by_time():
    """The phase table that the rule of the progress entry (2026-12-02-sim-rotation) uses, written down here."""
    ph = spin_phases(motion(SPIN)[1])
    expect = {"spin1": (8.0, 33.1327), "shake1": (38.1327, 40.1327), "cruise1": (40.1327, 43.1327),
              "spin2": (44.1327, 56.6991), "shake2": (61.6991, 63.6991), "cruise2": (63.6991, 66.6991),
              "spin3": (67.6991, 73.9823), "shake3": (78.9823, 80.9823), "cruise3": (80.9823, 83.9823),
              "spin4": (84.9823, 89.1711), "shake4": (94.1711, 96.1711), "cruise4": (96.1711, 99.1711), "end": (100.1711, 105.0)}
    for name, (t0, t1) in expect.items():
        assert ph[name] == (pytest.approx(t0, abs=1e-4), pytest.approx(t1, abs=1e-4)), name
    for k in range(1, 5):
        assert ph[f"hold{k}"][1] - ph[f"hold{k}"][0] == 4 and ph[f"hold{k}"][0] == ph[f"spin{k}"][1]


def test_the_spin_path_stays_in_the_structured_part_and_keeps_2_m_from_every_piece():
    _, segments = motion(SPIN)
    start = [float(v) for v in world(SPIN).find("include/pose").text.split()]
    points = integrate(segments, start[0], start[1])
    xs, ys = [p[0] for p in points], [p[1] for p in points]
    # east along y = 4, shifted sideways by the shakes, west of the open area (x > 44 m)
    assert 4 <= min(xs) and max(xs) < 34 and 3 < min(ys) and max(ys) < 5
    for name, x0, x1, y0, y1, _ in footprints(SPIN):
        g = min(math.hypot(max(x0 - x, 0, x - x1), max(y0 - y, 0, y - y1)) for x, y in points[::10])
        assert g > 2.0, (name, g)
    # every spin is in place
    ph = spin_phases(segments)
    for k in range(1, 5):
        t0, t1 = ph[f"spin{k}"]
        a, b = points[int(round(t0 / 0.01))], points[int(round(t1 / 0.01)) - 1]
        assert math.hypot(a[0] - b[0], a[1] - b[1]) < 1e-3


# The run against the IMU gates of sim/scripts/check_data.py, before any recording (the corridor's first recording
# failed its gyro gate by design). The rig model of a 1 ms physics step: the joint velocities of the profile at t,
# the yaw read before the step; the IMU at the yaw axis (so a spin adds no centripetal force) with the rig's noise.
# `lag_ms` shifts the IMU samples against their stamps, the one unknown of a recording.

def rig_model(segments, x0, y0, lag_ms=0, seed=1, duration=None):
    """(imu rows [t, acc xyz, gyro xyz] at 200 Hz, ground truth rows [t, x y z, qx qy qz qw] at 100 Hz), like the dataset."""
    import random
    dt = 0.001
    total = duration if duration is not None else sum(s[0] for s in segments)
    starts = [sum(s[0] for s in segments[:i]) for i in range(len(segments))]

    def profile(t):  # (v, dv/dt, w) as in ScriptedMotion::Profile
        for (d, v0, v1, shape, amp, cycles), t0 in zip(segments, starts):
            if t0 <= t < t0 + d:
                s = (t - t0) / d
                v = v0 + (v1 - v0) * 0.5 * (1 - math.cos(math.pi * s))
                dv = (v1 - v0) * 0.5 * math.pi * math.sin(math.pi * s) / d
                w = {None: 0.0, "bump": amp * 0.5 * (1 - math.cos(2 * math.pi * s)), "sine": amp * math.sin(2 * math.pi * cycles * s)}[shape]
                return v, dv, w
        return 0.0, 0.0, 0.0

    n = int(round(total / dt))
    x, y, yaw = x0, y0, 0.0
    poses, rates = [], []
    for i in range(n + 1 + max(lag_ms, 0)):
        poses.append((x, y, yaw))
        v, dv, w = profile(i * dt)
        rates.append((v, dv, w))
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
        yaw += w * dt
    rng = random.Random(seed)
    imu = []
    for ms in [1] + list(range(5, n + 1, 5)):
        v, dv, w = rates[max(ms + lag_ms, 0)]
        imu.append([ms * dt, dv + rng.gauss(0, 0.02), v * w + rng.gauss(0, 0.02), 9.80665 + rng.gauss(0, 0.02),
                    rng.gauss(0, 0.002), rng.gauss(0, 0.002), w + rng.gauss(0, 0.002)])
    gt = [[ms * dt, poses[ms][0], poses[ms][1], 1.0, 0.0, 0.0, math.sin(poses[ms][2] / 2), math.cos(poses[ms][2] / 2)]
          for ms in range(0, n + 1, 10)]
    return imu, gt


def check_imu_of(path, lag_ms=0):
    pytest.importorskip("scipy")
    import numpy as np
    import check_data
    _, segments = motion(path)
    start = [float(v) for v in world(path).find("include/pose").text.split()]
    imu, gt = rig_model(segments, start[0], start[1], lag_ms)
    return check_data.check_imu(np.array(imu), np.array(gt), 2.0, 200.0, 100.0)


def test_the_rig_model_reproduces_the_imu_checks_of_the_room_recordings():
    """The recordings so far have a gyro z rmse of 0.0005 to 0.0007 rad/s (room 0.0007, yard and corridor 0.0005) and a
    horizontal acc rmse of 0.0062 to 0.0064 m/s^2. On the room's run the model gives that for a lag of -2 to -1 ms or of -5.5 to -4 ms (the check's even-length moving averages
    shift the IMU and the ground truth by different half windows, so the model's best lag is not 0)."""
    for lag_ms in (-5, -2, -1):
        result = check_imu_of(ROOM, lag_ms)
        assert result["ok"]
        assert 0.0003 < result["gyro_z"]["rmse_rad_s"] < 0.0009 and 0.0058 < result["horizontal_acc"]["rmse_m_s2"] < 0.0068
    assert check_imu_of(ROOM, 4)["gyro_z"]["rmse_rad_s"] > 0.0015  # outside those lags the room would not match


@pytest.mark.parametrize("lag_ms", [-8, -5, -2, -1, 0, 2, 4])
def test_the_spin_run_passes_the_imu_checks_from_8_ms_before_to_4_ms_after_the_lags_of_the_room(lag_ms):
    result = check_imu_of(SPIN, lag_ms)
    assert result["ok"] and result["gyro_z"]["gt_max_abs_rad_s"] > 2.9 and result["horizontal_acc"]["gt_max_m_s2"] > 2.5


def test_the_spin_run_would_fail_the_gyro_check_with_a_lag_6_ms_beyond_the_room():
    """The margin is finite: the test above would catch a run whose rates or reversals were too fast for check_data."""
    assert not check_imu_of(SPIN, 6)["gyro_z"]["ok"]
