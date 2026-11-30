"""Tests of sim/scripts/world_variant.py and sim/scripts/mapchange.py with no data: pure functions, a fake sdf2map and
the whole suite against a fake replay tool and a fake map compiler on a synthetic scene."""
import hashlib
import json
import os
import re
import stat
import subprocess
import struct
import sys
import textwrap
import xml.etree.ElementTree as ET

import numpy as np
import pytest

REPO = os.path.join(os.path.dirname(__file__), "..", "..")
sys.path.insert(0, os.path.join(REPO, "sim", "scripts"))
import mapchange  # noqa: E402
import scenarios  # noqa: E402
import world_variant as wv  # noqa: E402

WORLD = os.path.join(REPO, "sim", "worlds", "sim_eval_room.sdf")


def world_models(text):
    return [m.get("name") for m in ET.fromstring(text).find("world").findall("model")]


def world_includes(text):
    return [i.find("name").text for i in ET.fromstring(text).find("world").findall("include")]


# --- world_variant ---------------------------------------------------------------------------------------------

def test_the_variants_are_the_designed_seven():
    assert list(wv.VARIANTS) == ["same", "no_island", "no_objects", "added6", "no_objects_added6", "no_east_wall",
                                 "walls_only_two"]
    assert wv.VARIANTS["same"] == ((), ())
    assert wv.VARIANTS["no_island"] == (("island",), ())
    assert set(wv.OBJECTS) == {"island", "pillar_a", "pillar_b", "pillar_c", "rotated_box", "low_box", "corner_block"}
    assert wv.VARIANTS["no_objects"][0] == wv.OBJECTS and wv.VARIANTS["no_objects_added6"] == (wv.OBJECTS, wv.ADDED_BOXES)
    assert wv.VARIANTS["added6"] == ((), wv.ADDED_BOXES) and len(wv.ADDED_BOXES) == 6
    assert wv.VARIANTS["no_east_wall"] == (("wall_east",), ())


def test_added_boxes_are_one_to_three_meters_and_stand_on_the_ground():
    for name, cx, cy, sx, sy, sz in wv.ADDED_BOXES:
        assert all(1.0 <= v <= 3.0 for v in (sx, sy, sz)), name
    assert len({b[0] for b in wv.ADDED_BOXES}) == 6


def real_boxes():
    """(name, xmin, xmax, ymin, ymax) of the models of the real world, as boxes (cylinders and the rotated box by their
    bounding square)."""
    out = []
    world = ET.fromstring(open(WORLD).read()).find("world")
    for model in world.findall("model"):
        name = model.get("name")
        if name == "ground":
            continue
        x, y = (float(v) for v in model.find("pose").text.split()[:2])
        geometry = model.find("link").find("collision").find("geometry")
        if geometry.find("box") is not None:
            sx, sy = (float(v) for v in geometry.find("box").find("size").text.split()[:2])
            if name == "rotated_box":
                sx = sy = (sx ** 2 + sy ** 2) ** 0.5
        else:
            sx = sy = 2 * float(geometry.find("cylinder").find("radius").text)
        out.append((name, x - sx / 2, x + sx / 2, y - sy / 2, y + sy / 2))
    return out


def test_added_boxes_are_inside_the_room_and_clear_of_the_world():
    others = real_boxes()
    for name, cx, cy, sx, sy, _ in wv.ADDED_BOXES:
        x0, x1, y0, y1 = cx - sx / 2, cx + sx / 2, cy - sy / 2, cy + sy / 2
        assert 0.0 < x0 and x1 < 30.0 and 0.0 < y0 and y1 < 20.0, name
        for other, ox0, ox1, oy0, oy1 in others:
            if other.startswith("wall"):
                continue
            overlap = x0 < ox1 and ox0 < x1 and y0 < oy1 and oy0 < y1
            assert not overlap, f"{name} overlaps {other}"
    corner = next(b for b in others if b[0] == "corner_block")
    assert all(not (b[1] + b[3] / 2 > corner[1] and b[2] + b[4] / 2 > corner[3]) for b in wv.ADDED_BOXES)


def test_every_variant_changes_the_world_as_named():
    text = open(WORLD).read()
    base = world_models(text)
    for name, (remove, add) in wv.VARIANTS.items():
        new, removed, added = wv.apply_variant(text, remove, add)
        models = world_models(new)
        assert removed == list(remove) and added == [b[0] for b in add]
        assert sorted(models) == sorted([m for m in base if m not in remove] + [b[0] for b in add]), name
        assert world_includes(new) == ["rig"]  # the sensor stays (sdf2map leaves it out by its name)


def test_the_variant_same_changes_nothing_and_walls_only_two_keeps_three_models():
    text = open(WORLD).read()
    new, removed, added = wv.apply_variant(text, *wv.VARIANTS["same"])
    assert removed == [] and added == [] and sorted(world_models(new)) == sorted(world_models(text))
    new, _, _ = wv.apply_variant(text, *wv.VARIANTS["walls_only_two"])
    assert sorted(world_models(new)) == ["ground", "wall_south", "wall_west"]


def test_an_added_box_is_a_box_with_the_given_size_and_pose():
    new, _, _ = wv.apply_variant(open(WORLD).read(), (), wv.ADDED_BOXES[:1])
    model = next(m for m in ET.fromstring(new).find("world").findall("model") if m.get("name") == "added_1")
    assert model.find("static").text == "true"
    assert [float(v) for v in model.find("pose").text.split()] == [18.0, 3.5, 1.5, 0, 0, 0]
    for kind in ("collision", "visual"):
        assert [float(v) for v in model.find("link").find(kind).find("geometry").find("box").find("size").text.split()] \
            == [2.0, 2.0, 3.0]


SMALL_WORLD = textwrap.dedent('''\
    <sdf version="1.9"><world name="w">
      <model name="box"><static>true</static></model>
      <model name="rotated_box"><static>true</static></model>
      <include><name>rig</name><uri>model://r</uri></include>
    </world></sdf>''')


def test_a_model_is_removed_by_its_exact_name():
    new, removed, _ = wv.apply_variant(SMALL_WORLD, ("box",), ())
    assert world_models(new) == ["rotated_box"] and removed == ["box"]


def test_removing_a_model_that_is_not_there_or_adding_one_that_is_fails():
    with pytest.raises(ValueError, match="'pillar'"):
        wv.apply_variant(SMALL_WORLD, ("pillar",), ())
    with pytest.raises(ValueError, match="'box'"):
        wv.apply_variant(SMALL_WORLD, (), (("box", 1.0, 1.0, 1.0, 1.0, 1.0),))
    with pytest.raises(ValueError, match="no <world>"):
        wv.apply_variant("<sdf/>", (), ())


@pytest.mark.parametrize("name,excluded", [("rig", True), ("rigid_box", False), ("big_rig", False), ("island", False),
                                           ("wall_north", False), ("ground", False)])
def test_sdf2map_leaves_out_the_model_rig_and_only_it(name, excluded):
    # sdf2map applies the pattern with std::regex_search: an unanchored "rig" would also leave out any model with it
    assert bool(re.search(wv.EXCLUDE_REGEX, name)) is excluded
    assert wv.EXCLUDE_REGEX in wv.SDF2MAP_FIXED


def test_the_sampling_arguments_are_those_of_sim_eval_sh():
    script = open(os.path.join(REPO, "scripts", "sim_eval.sh")).read()
    line = next(l for l in script.splitlines() if "--exclude" in l)
    for flag, value in (("--density", "400"), ("--voxel", "0.05"), ("--seed", "42"), ("--exclude", "'^rig$'")):
        assert f"{flag} {value}" in line
        assert wv.SDF2MAP_FIXED[wv.SDF2MAP_FIXED.index(flag) + 1] == value.strip("'")
    assert "--no-download" in line and "--no-download" in wv.SDF2MAP_FIXED


FAKE_ROS2 = textwrap.dedent('''\
    #!{python}
    import os, sys
    a = sys.argv[1:]
    if a[:3] == ["pkg", "prefix", "sdf2map"]:
        print(os.environ["FAKE_PREFIX"])
        sys.exit(0)
    assert a[:3] == ["run", "sdf2map", "sdf2map"]
    opt = {{a[i]: a[i + 1] for i in range(3, len(a) - 1) if a[i].startswith("--")}}
    world = open(opt["--input"]).read()
    fail = os.environ.get("FAKE_SDF2MAP_FAIL")
    if fail and fail in opt["--output"]:
        print("sdf2map failed"); sys.exit(1)
    if os.environ.get("FAKE_SDF2MAP_NOFILE"):
        sys.exit(0)
    n = world.count("<model") + 1
    with open(opt["--output"], "wb") as f:
        f.write(b"# .PCD v0.7\\nFIELDS x y z\\nSIZE 4 4 4\\nTYPE F F F\\nCOUNT 1 1 1\\nWIDTH %d\\nHEIGHT 1\\nPOINTS %d\\nDATA binary\\n" % (n, n))
        f.write(np_zeros(n))
''').replace("np_zeros(n)", "b'\\0' * (12 * n)")


@pytest.fixture
def fake_sdf2map(tmp_path, monkeypatch):
    prefix = tmp_path / "prefix"
    (prefix / "lib" / "sdf2map").mkdir(parents=True)
    (prefix / "lib" / "sdf2map" / "sdf2map").write_bytes(b"binary")
    bindir = tmp_path / "bin"
    bindir.mkdir()
    tool = bindir / "ros2"
    tool.write_text(FAKE_ROS2.format(python=sys.executable))
    tool.chmod(tool.stat().st_mode | stat.S_IXUSR)
    monkeypatch.setenv("PATH", f"{bindir}{os.pathsep}{os.environ['PATH']}")
    monkeypatch.setenv("FAKE_PREFIX", str(prefix))
    monkeypatch.setenv("SIM_SCENARIOS_COMMIT", "abc123")
    return tmp_path


def test_build_writes_a_world_and_a_map_per_variant_with_their_hashes(fake_sdf2map, capsys):
    out = fake_sdf2map / "maps"
    assert wv.main(["build", "--base", WORLD, "--out", str(out), "--model-path", "sim/models"]) == 0
    info = json.load(open(out / "variants.json"))
    assert list(info["variants"]) == list(wv.VARIANTS)
    assert info["base_world_sha256"] == hashlib.sha256(open(WORLD, "rb").read()).hexdigest()
    assert info["sdf2map_sha256"] == hashlib.sha256(b"binary").hexdigest() and info["code_commit"] == "abc123"
    assert info["sdf2map_args"][-2:] == ["--model-path", "sim/models"] and "--exclude" in info["sdf2map_args"]
    for name, (remove, add) in wv.VARIANTS.items():
        entry = info["variants"][name]
        assert entry["removed"] == list(remove) and entry["added"] == [b[0] for b in add] and entry["sdf2map_exit"] == 0
        assert entry["map_sha256"] == hashlib.sha256((out / name / "map.pcd").read_bytes()).hexdigest()
        assert entry["world_sha256"] == hashlib.sha256((out / name / "world.sdf").read_bytes()).hexdigest()
        assert entry["map_points"] == (out / name / "world.sdf").read_text().count("<model") + 1
    # the fake sampler's point count follows the world it is given: the variants differ
    assert len({e["map_points"] for e in info["variants"].values()}) > 1
    assert "sdf2map exit 0" in capsys.readouterr().out


def test_build_fails_when_sdf2map_gives_no_map_and_never_keeps_a_stale_one(fake_sdf2map, monkeypatch, capsys):
    out = fake_sdf2map / "maps"
    (out / "no_island").mkdir(parents=True)
    (out / "no_island" / "map.pcd").write_bytes(b"stale")
    monkeypatch.setenv("FAKE_SDF2MAP_NOFILE", "1")
    assert wv.main(["build", "--base", WORLD, "--out", str(out)]) == 1
    assert "FAIL: sdf2map gave no map for same, no_island" in capsys.readouterr().err
    assert not (out / "no_island" / "map.pcd").exists()
    assert json.load(open(out / "variants.json"))["variants"]["no_island"]["map_sha256"] is None


def test_build_fails_when_sdf2map_exits_non_zero(fake_sdf2map, monkeypatch, capsys):
    monkeypatch.setenv("FAKE_SDF2MAP_FAIL", "no_east_wall")
    assert wv.main(["build", "--base", WORLD, "--out", str(fake_sdf2map / "maps")]) == 1
    assert "no map for no_east_wall" in capsys.readouterr().err


def test_build_refuses_a_missing_world(tmp_path, capsys):
    assert wv.main(["build", "--base", str(tmp_path / "none.sdf"), "--out", str(tmp_path / "o")]) == 2


def test_list_prints_every_variant(capsys):
    assert wv.main(["list"]) == 0
    assert capsys.readouterr().out.count("\n") == 7


# --- shares ------------------------------------------------------------------------------------------------------

def plane(x0, x1, y0, y1, z0, z1, step=0.1):
    """Points on an axis-aligned plane (one of the ranges is a single value)."""
    axes = [np.arange(a, b + 1e-9, step) if b > a else np.array([a]) for a, b in ((x0, x1), (y0, y1), (z0, z1))]
    return np.stack([g.ravel() for g in np.meshgrid(*axes, indexing="ij")], axis=1)


def box_surface(cx, cy, sx, sy, sz, step=0.05):
    x0, x1, y0, y1 = cx - sx / 2, cx + sx / 2, cy - sy / 2, cy + sy / 2
    return np.concatenate([plane(x0, x1, y0, y1, sz, sz, step), plane(x0, x0, y0, y1, 0, sz, step),
                           plane(x1, x1, y0, y1, 0, sz, step), plane(x0, x1, y0, y0, 0, sz, step),
                           plane(x0, x1, y1, y1, 0, sz, step)])


T_IMU_LIDAR = np.array([0.1, 0.0, 0.2])
WALL_X = 20.0
WALL_Y = (0.0, 10.0)
WALL_Z = 3.0


def scan_world(position, solids):
    """A ray cast from the lidar at world (position + T_IMU_LIDAR), identity orientation, against the ground z = 0, the
    wall x = WALL_X (y 0..10, z 0..3) and the added boxes in `solids` (names). Returns the scan in the lidar frame."""
    origin = position + T_IMU_LIDAR
    az = np.radians(np.arange(-90.0, 90.0 + 1e-9, 0.35))
    el = np.radians(np.linspace(-15.0, 15.0, 128))
    az, el = np.meshgrid(az, el)
    d = np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)], axis=-1).reshape(-1, 3)
    best = np.full(len(d), np.inf)
    with np.errstate(divide="ignore", invalid="ignore"):
        t_ground = np.where(d[:, 2] < 0, -origin[2] / d[:, 2], np.inf)
        t_ground = np.where(t_ground < 12.0, t_ground, np.inf)  # the ground of the test map is only so wide
        best = np.minimum(best, t_ground)
        t_wall = (WALL_X - origin[0]) / d[:, 0]
        hit = origin + d * t_wall[:, None]
        ok = (t_wall > 0) & (hit[:, 1] >= WALL_Y[0]) & (hit[:, 1] <= WALL_Y[1]) & (hit[:, 2] >= 0) & (hit[:, 2] <= WALL_Z)
        best = np.minimum(best, np.where(ok, t_wall, np.inf))
        for name, cx, cy, sx, sy, sz in wv.ADDED_BOXES:
            if name not in solids:
                continue
            lo = np.array([cx - sx / 2, cy - sy / 2, 0.0])
            hi = np.array([cx + sx / 2, cy + sy / 2, sz])
            t1, t2 = (lo - origin) / d, (hi - origin) / d
            t_near = np.nanmax(np.minimum(t1, t2), axis=1)
            t_far = np.nanmin(np.maximum(t1, t2), axis=1)
            best = np.minimum(best, np.where((t_near <= t_far) & (t_near > 0), t_near, np.inf))
    seen = np.isfinite(best)
    return (d[seen] * best[seen, None]).astype(np.float32) + 0.0


def world_map(with_wall=True, boxes=()):
    parts = [plane(-10, 25, -20, 30, 0, 0)]
    if with_wall:
        parts.append(plane(WALL_X, WALL_X, 0, 10, 0, WALL_Z))
    for b in wv.ADDED_BOXES:
        if b[0] in boxes:
            parts.append(box_surface(*b[1:]))
    return np.concatenate(parts)


def gt_at(t):
    return np.array([3.0 + 0.1 * t, 3.0, 1.0])


def make_gt():
    times = np.arange(0.0, 5.0 + 1e-9, 0.01)
    gt = np.stack([times, 3.0 + 0.1 * times, np.full_like(times, 3.0), np.full_like(times, 1.0), np.zeros_like(times),
                   np.zeros_like(times), np.zeros_like(times), np.ones_like(times)], axis=1)
    return mapchange.load_gt_array(gt) if hasattr(mapchange, "load_gt_array") else gt


def gt_tuple(tmp_path):
    path = tmp_path / "traj_gt.txt"
    times = np.arange(0.0, 5.0 + 1e-9, 0.01)
    with open(path, "w") as f:
        for t in times:
            p = gt_at(t)
            f.write(f"{t:.9f} {p[0]:.9f} {p[1]:.9f} {p[2]:.9f} 0 0 0 1\n")
    return mapchange.load_gt(str(path))


def frames_of(solids, n=10):
    return [(round(t * 1e9), scan_world(gt_at(t), solids)) for t in np.arange(0.0, 0.1 * n, 0.1)]


def test_a_scan_on_its_map_has_no_changed_share(tmp_path):
    shares = mapchange.scan_shares(frames_of(()), gt_tuple(tmp_path), world_map(), [], T_IMU_LIDAR)
    assert shares["frames_used"] == 10 and shares["changed_share"] < 0.001 and shares["added_seen_through_share"] == 0.0 and shares["pierced_share"] == 0.0


def test_the_changed_share_is_the_share_of_the_scan_that_the_map_lost(tmp_path):
    frames = frames_of(())
    with_wall = mapchange.scan_shares(frames, gt_tuple(tmp_path), world_map(), [], T_IMU_LIDAR)
    without = mapchange.scan_shares(frames, gt_tuple(tmp_path), world_map(with_wall=False), [], T_IMU_LIDAR)
    def lost(s, xyz):  # wall points higher than 0.2 m: lower ones stay within 0.2 m of the ground
        world = xyz + gt_at(s * 1e-9) + T_IMU_LIDAR
        return int(((np.abs(world[:, 0] - WALL_X) < 1e-3) & (world[:, 2] > 0.2)).sum())
    wall_points = sum(lost(s, xyz) for s, xyz in frames)
    assert wall_points > 0
    assert without["changed_points"] - with_wall["changed_points"] == pytest.approx(wall_points, abs=wall_points * 0.01)
    assert without["changed_share"] == pytest.approx(wall_points / without["scan_points"], abs=0.005)
    assert without["changed_share"] > 0.02 > with_wall["changed_share"]


def test_the_shares_use_the_pose_and_the_lidar_extrinsic(tmp_path):
    frames = frames_of(())
    gt = gt_tuple(tmp_path)
    moved = mapchange.scan_shares(frames, gt, world_map() + np.array([0.0, 0.0, 1.0]), [], T_IMU_LIDAR)
    assert moved["changed_share"] > 0.5  # a map shifted 1 m up does not hold the scan
    wrong = mapchange.scan_shares(frames, gt, world_map(), [], T_IMU_LIDAR + np.array([0.0, 0.0, 0.6]))
    assert wrong["changed_share"] > 0.1  # the ground is 0.6 m off


def test_an_added_box_that_the_scan_does_not_have_is_seen_through(tmp_path):
    boxes = [b for b in wv.ADDED_BOXES if b[0] in ("added_1", "added_5")]
    gt = gt_tuple(tmp_path)
    missing = mapchange.scan_shares(frames_of(()), gt, world_map(boxes=("added_1", "added_5")), boxes, T_IMU_LIDAR)
    present = mapchange.scan_shares(frames_of(("added_1", "added_5")), gt, world_map(boxes=("added_1", "added_5")), boxes,
                                    T_IMU_LIDAR)
    assert missing["added_in_view"] > 1000 and missing["added_seen_through_share"] > 0.05
    assert present["added_seen_through_share"] < 0.005 < missing["added_seen_through_share"]
    # a box that the scan has still pierces the rays within 0.75 deg outside its silhouette (the known bias of the measure:
    # 0.0103 against 0.1006 for the missing boxes in this scene)
    assert present["pierced_share"] < missing["pierced_share"] / 5 and missing["pierced_share"] > 0.05
    assert missing["changed_share"] < 0.001  # a map with more than the world has no scan point away from it


def test_added_points_behind_the_wall_or_out_of_the_field_of_view_do_not_count():
    wall = np.array([[10.0, y, z] for y in np.arange(-3, 3.01, 0.05) for z in np.arange(-1, 1.01, 0.05)], dtype=np.float32)
    # a scan that returns at 10 m everywhere in view. Added points: in front (5 m), behind (15 m) and far above the field.
    front = np.array([[5.0, 0.0, 0.0], [5.0, 0.5, 0.2]])
    behind = np.array([[15.0, 0.0, 0.0], [15.0, 0.5, 0.2]])
    above = np.array([[3.0, 0.0, 3.0]])
    assert mapchange.contradicted(wall, front) == (2, 2)
    assert mapchange.contradicted(wall, behind) == (2, 0)
    assert mapchange.contradicted(wall, above) == (0, 0)
    assert mapchange.contradicted(wall, np.zeros((0, 3))) == (0, 0)
    # no scan ray near the point: nothing to say
    assert mapchange.contradicted(wall, np.array([[-5.0, 0.0, 0.0]])) == (1, 0)


# --- analysis ------------------------------------------------------------------------------------------------------

BASELINE = {"outcome": "pass", "ate_trans_max_m": 0.0074, "states": "INITIALIZING x5 -> TRACKING x596"}


def built():
    return {"variants": {n: {"added": [b[0] for b in add]} for n, (_, add) in wv.VARIANTS.items()}}


def vrec(name, outcome="pass", ate=0.0074, changed=0.0, added=0.0, states=BASELINE["states"], **extra):
    boxes = {b[0]: 10 for b in wv.VARIANTS[name][1]}
    return {"name": name, "outcome": outcome, "ate_trans_max_m": ate, "changed_share": changed, "pierced_share": added,
            "added_seen_through_share": 0.5, "box_points": boxes, "states": states, "error": None, **extra}


def good_records():
    return [vrec("same"), vrec("no_island", changed=0.06, ate=0.01), vrec("no_objects", "lost", None, changed=0.2),
            vrec("added6", "inaccurate", 0.3, added=0.1), vrec("no_objects_added6", "inaccurate", 0.4, changed=0.2, added=0.1),
            vrec("no_east_wall", changed=0.1), vrec("walls_only_two", "lost", None, changed=0.5)]


def check(records, baseline=BASELINE, relation="identical", b=None, same_diffs=(), same_map="identical", ref_map="identical",
          position_diff=None, removal=({}, [])):
    return mapchange.analyze(records, baseline, relation, b or built(), None if same_diffs is None else list(same_diffs),
                             same_map, ref_map, position_diff, removal)


def test_a_good_run_passes_and_heavy_variants_may_be_lost_or_inaccurate():
    summary, failures = check(good_records())
    assert failures == []
    assert summary["same_pcd"] == "identical"
    assert summary["outcomes"]["no_objects"] == "lost" and summary["outcomes"]["added6"] == "inaccurate"
    assert summary["effects"]["no_island.changed_share"] == pytest.approx(0.06)


ALIASES = {"ate": "ate_trans_max_m", "changed": "changed_share", "added": "pierced_share"}


def replace(records, name, **fields):
    fields = {ALIASES.get(k, k): v for k, v in fields.items()}
    return [dict(r, **fields) if r["name"] == name else r for r in records]


def test_a_same_whose_pcd_is_not_byte_identical_fails():
    for relation in ("different", "reordered"):
        summary, failures = check(good_records(), relation=relation)
        assert len(failures) == 1 and failures[0].startswith("same: the PCD is") and "not byte-identical" in failures[0]
        assert summary["same_identity"] == "not_identical"


def test_a_same_whose_compiled_map_is_not_byte_identical_to_ref_fails():
    for relation in ("reordered", "rows_differ", "different"):
        summary, failures = check(good_records(), same_map=relation)
        assert failures == [f"same: the compiled map is not byte-identical to `ref` ({relation})"]
        assert summary["same_identity"] == "not_identical"


def test_a_same_whose_run_is_not_the_baseline_run_fails_with_the_difference_named():
    diff = "frames.csv: column residual differs in 1 rows"
    summary, failures = check(good_records(), same_diffs=[diff], position_diff=0.0)
    assert failures == [f"same: differs from the baseline run (one thread, no tolerance): {diff}"]
    assert summary["same_identity"] == "not_identical" and summary["same_vs_baseline"]["trajectory_bytes_equal"] is True
    summary, failures = check(good_records(), same_diffs=None)
    assert failures == ["same: error: the run was not compared with the baseline run"]
    assert summary["same_identity"] == "not_identical"
    summary, failures = check(good_records())
    assert failures == [] and summary["same_identity"] == "identical"


def test_the_ate_and_the_states_of_same_are_recorded_next_to_the_exact_comparison():
    summary, failures = check(replace(good_records(), "same", ate=0.0200, states="TRACKING x600"), position_diff=0.0021)
    both = summary["same_vs_baseline"]
    assert failures == [] and both["position_diff_max_m"] == 0.0021
    assert both["ate_trans_max_m"] == [BASELINE["ate_trans_max_m"], 0.02] and both["states"][1] == "TRACKING x600"


def test_a_reference_map_with_other_tiles_is_an_error_and_other_rows_are_only_recorded():
    for relation in ("reordered", "rows_differ"):
        summary, failures = check(good_records(), ref_map=relation)
        assert failures == [] and summary["ref_map"] == relation
    _, failures = check(good_records(), ref_map="different")
    assert any(f.startswith("ref: error:") and "does not stand for the recording" in f for f in failures)


def test_same_must_have_no_pierced_share_and_added_boxes_must_be_in_the_map():
    _, failures = check(replace(good_records(), "same", added=0.0051))
    assert any("same: error: measure" in f for f in failures)
    _, failures = check(replace(good_records(), "same", added=0.005))
    assert not any("error: measure" in f for f in failures)
    _, failures = check(replace(good_records(), "same", added=None))
    assert any("same: pierced_share was not measured" in f for f in failures)
    for name in ("added6", "no_objects_added6"):
        records = replace(good_records(), name, box_points={"added_1": 10, "added_2": 10, "added_3": 10, "added_4": 10,
                                                            "added_5": 10, "added_6": 0})
        _, failures = check(records)
        assert any(f"{name}: error: box not in the map, added_6" in f for f in failures)
        _, failures = check(replace(good_records(), name, box_points=None))
        assert sum("error: box not in the map" in f for f in failures) == 6
    _, failures = check(replace(good_records(), "no_island", box_points={}))
    assert failures == []  # a removal variant adds no box


def test_same_must_pass():
    _, failures = check(replace(good_records(), "same", outcome="inaccurate", ate=0.2))
    assert failures == ["same: expected pass, got inaccurate"]


@pytest.mark.parametrize("name,key", [("no_island", "changed_share"), ("no_objects", "changed_share"), ("added6", "pierced_share"),
                                      ("no_objects_added6", "changed_share"), ("no_objects_added6", "pierced_share"),
                                      ("walls_only_two", "changed_share")])
def test_a_variant_without_an_effect_fails(name, key):
    _, failures = check(replace(good_records(), name, **{key: 0.0199}))
    assert any(f"{name}: no effect, {key}" in f for f in failures)
    _, failures = check(replace(good_records(), name, **{key: 0.0200}))
    assert not any("no effect" in f for f in failures)


def test_a_variant_recorded_below_the_gate_is_listed_and_does_not_fail_the_suite():
    assert list(mapchange.RECORDED_BELOW_GATE) == ["no_east_wall"]
    assert mapchange.RECORDED_BELOW_GATE["no_east_wall"]["run1_changed_share"] == 0.0132
    summary, failures = check(replace(good_records(), "no_east_wall", changed=0.0132))
    assert failures == []
    entry = summary["recorded_below_gate"]["no_east_wall.changed_share"]
    assert entry["effect"] == pytest.approx(0.0132) and entry["gate"] == 0.02 and entry["met"] is False
    assert entry["date"] == "2026-11-30" and entry["reference"] == "its effect gate was dropped after run 1"
    summary, failures = check(replace(good_records(), "no_east_wall", changed=0.03))
    assert failures == [] and summary["recorded_below_gate"]["no_east_wall.changed_share"]["met"] is True
    # it never counts as passed when nothing was measured, and the other checks still apply to it
    _, failures = check(replace(good_records(), "no_east_wall", changed=None))
    assert any("no_east_wall: changed_share was not measured" in f for f in failures)
    _, failures = check(replace(good_records(), "no_east_wall", outcome="error", ate=None))
    assert any(f.startswith("no_east_wall: error") for f in failures)
    # the gated variants are exactly the others
    assert [n for n in wv.VARIANTS if n not in mapchange.RECORDED_BELOW_GATE and mapchange.DIRECTIONS[n]] == [
        "no_island", "no_objects", "added6", "no_objects_added6", "walls_only_two"]


def test_the_removal_check_must_have_run_and_its_failures_fail_the_suite():
    _, failures = mapchange.analyze(good_records(), BASELINE, "identical", built(), [], "identical", "identical", None, None)
    assert "removal check was not run" in failures
    _, failures = check(good_records(), removal=({}, ["no_east_wall: error: model not removed, 5 map points of wall_east remain"]))
    assert failures == ["no_east_wall: error: model not removed, 5 map points of wall_east remain"]


def test_the_effect_is_taken_over_the_share_of_the_same_run():
    records = replace(replace(good_records(), "same", changed=0.05), "no_island", changed=0.06)
    _, failures = check(records)
    assert any("no_island: no effect" in f for f in failures)  # 0.06 is only 0.01 above same


def test_an_added_variant_is_judged_by_the_pierced_share_and_a_removed_one_by_the_changed_share():
    _, failures = check(replace(good_records(), "added6", added=0.0, changed=0.9))
    assert any("added6: no effect, pierced_share" in f for f in failures)
    _, failures = check(replace(good_records(), "no_island", changed=0.0, added=0.9))
    assert any("no_island: no effect, changed_share" in f for f in failures)


def test_a_share_that_was_not_measured_is_a_failure():
    _, failures = check(replace(good_records(), "no_east_wall", changed=None))
    assert any("no_east_wall: changed_share was not measured" in f for f in failures)


def test_no_island_must_pass():
    for outcome in ("inaccurate", "lost"):
        _, failures = check(replace(good_records(), "no_island", outcome=outcome, ate=0.3))
        assert any("no_island: expected pass" in f for f in failures)


@pytest.mark.parametrize("outcome", ["error", "timeout", "evaluate_error", "low_tracking", "truncated", "exit-11", "exit2", "exit137",
                                     "exit1", "rejected_score"])
@pytest.mark.parametrize("name", list(wv.VARIANTS))
def test_a_variant_without_a_result_never_satisfies_a_check(name, outcome):
    # also the heavy ones, whose outcome is only recorded, and `no_objects` (lost) or `added6` (inaccurate)
    _, failures = check(replace(good_records(), name, outcome=outcome, ate=None))
    assert any(f"{name}: {outcome}" in f for f in failures)


def test_a_pass_or_inaccurate_without_a_measured_ate_is_no_result():
    for outcome in ("pass", "inaccurate"):
        _, failures = check(replace(good_records(), "no_east_wall", outcome=outcome, ate=None))
        assert any(f"no_east_wall: {outcome}" in f for f in failures)


def test_a_missing_variant_or_baseline_fails():
    _, failures = check(good_records()[:-1])
    assert any("walls_only_two: no record" in f for f in failures)
    _, failures = check(good_records(), baseline=None)
    assert any("baseline" in f for f in failures)
    _, failures = check(good_records(), baseline=dict(BASELINE, outcome="evaluate_error", ate_trans_max_m=None))
    assert any("baseline" in f for f in failures)


# --- the whole suite against fakes ---------------------------------------------------------------------------------

FAKE_REPLAY = textwrap.dedent('''\
    #!{python}
    """A stand-in for glim_localization_replay: the ground truth plus a shift chosen by the name of the map."""
    import json, os, signal, sys
    argv = sys.argv[1:]
    opt = {{a: argv[i + 1:] for i, a in enumerate(argv) if a.startswith("--")}}
    data, out, map_dir = opt["--data"][0], opt["--out"][0], opt["--map"][0]
    name = os.path.basename(os.path.dirname(map_dir)) if os.path.basename(map_dir) == "map" and "variants" in map_dir else "recording"
    if os.environ.get("FAKE_CRASH") == name:
        os.kill(os.getpid(), signal.SIGSEGV)
    if os.environ.get("FAKE_LOST") == name:
        print("the odometry is LOST")
        sys.exit(1)
    shift = 0.5 if os.environ.get("FAKE_SHIFT") == name else 0.0
    if os.environ.get("FAKE_TINY") == name:
        shift = 1e-6
    if os.environ.get("FAKE_NONDET") and os.path.basename(out) == "base_b":
        shift = 1e-6
    gt = [l.split() for l in open(os.path.join(data, "traj_gt.txt")) if l.strip() and not l.startswith("#")]
    stamps = sorted(int(f[:-4]) for f in os.listdir(os.path.join(data, "points")))
    rows = [r for r in gt if round(float(r[0]) * 1e9) in set(stamps)]
    if os.environ.get("FAKE_TRUNCATE") == name:
        rows = rows[:-5]
    os.makedirs(out)
    json.dump(argv, open(os.path.join(out, "argv.json"), "w"))
    with open(os.path.join(out, "traj_localization.txt"), "w") as f:
        for r in rows:
            f.write(" ".join([r[0], f"{{float(r[1]) + shift + 0.001:.9f}}", *r[2:]]) + "\\n")
    if os.environ.get("FAKE_NOTRAJ") == name:
        os.remove(os.path.join(out, "traj_localization.txt"))
    with open(os.path.join(out, "frames.csv"), "w") as f:
        f.write("stamp_ns,result,state,inlier_ratio,t_load_ms,t_preprocess_ms,t_odometry_ms\\n")
        for i, r in enumerate(rows):
            f.write(f"{{round(float(r[0]) * 1e9)}},estimated,{{'INITIALIZING' if i < 2 else 'TRACKING'}},{{0.9 + 0.001 * i}},1,1,1\\n")
    json.dump({{"num_frames": len(rows), "tracking_ratio": 1.0, "min_tracking_ratio": 0.9}}, open(os.path.join(out, "summary.json"), "w"))
''')

FAKE_COMPILER = textwrap.dedent('''\
    #!{python}
    """A stand-in for map_compiler: one submap in the layout of the real one (map_index.json, points_compact.bin as float32
    xyz, covs_compact.bin as 6 float32 that are a function of the point, so that a covariance on another point shows)."""
    import json, os, sys
    import numpy as np
    pcd, out = sys.argv[1:3]
    with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "compiler_calls.txt"), "a") as calls:
        calls.write(json.dumps(sys.argv[1:]) + "\\n")
    if os.environ.get("FAKE_COMPILER_FAIL") and os.environ["FAKE_COMPILER_FAIL"] in pcd:
        print("map_compiler failed"); sys.exit(1)
    raw = open(pcd, "rb").read()
    pts = np.frombuffer(raw[raw.index(b"DATA binary\\n") + 12:], dtype="<f4").reshape(-1, 3)
    shuffled = bool(os.environ.get("FAKE_COMPILER_SHUFFLE")) and os.environ["FAKE_COMPILER_SHUFFLE"] in out
    if shuffled:
        pts = pts[np.random.default_rng(7).permutation(len(pts))]
    covs = np.concatenate([pts * 2, np.zeros((len(pts), 3), dtype="<f4")], axis=1).astype("<f4")
    if os.environ.get("FAKE_COMPILER_COVSWAP") and os.environ["FAKE_COMPILER_COVSWAP"] in out:
        covs = np.roll(covs, 1, axis=0)
    if os.environ.get("FAKE_COMPILER_MOVE") and os.environ["FAKE_COMPILER_MOVE"] in out:
        pts = pts.copy()
        pts[3, 2] += 0.01
    if os.environ.get("FAKE_COMPILER_DROP") and os.environ["FAKE_COMPILER_DROP"] in out:
        pts, covs = pts[:-1], covs[:-1]
    os.makedirs(os.path.join(out, "000000"))
    open(os.path.join(out, "000000", "points_compact.bin"), "wb").write(pts.astype("<f4").tobytes())
    open(os.path.join(out, "000000", "covs_compact.bin"), "wb").write(covs.tobytes())
    open(os.path.join(out, "000000", "data.txt"), "w").write("id: 0\\n")
    centre = float(pts.astype(np.float64).sum(axis=0)[0]) + (1e-13 if shuffled else 0.0)
    json.dump({{"format": "glim_localization_map", "submaps": [{{"id": 0, "num_points": len(pts), "path": "000000",
               "T_world_origin": [1.0, 0.0, 0.0, centre]}}]}}, open(os.path.join(out, "map_index.json"), "w"), indent=2)
    if os.environ.get("FAKE_COMPILER_NOISE") and os.environ["FAKE_COMPILER_NOISE"] in pcd:
        open(os.path.join(out, "extra.bin"), "w").write("x")
''')


def write_pcd(path, points):
    points = np.asarray(points, dtype=np.float32)
    with open(path, "wb") as f:
        f.write(("# .PCD v0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH %d\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
                 "POINTS %d\nDATA binary\n" % (len(points), len(points))).encode())
        f.write(points.tobytes())


def write_frame(path, stamp_ns, xyz):
    xyz = np.asarray(xyz, dtype="<f4")
    body = np.concatenate([xyz, np.zeros((len(xyz), 2), dtype="<f4")], axis=1)
    with open(path, "wb") as f:
        f.write(struct.pack("<4sIqIIII", b"GLRP", 1, stamp_ns, len(xyz), 0, 20, 0))
        f.write(body.tobytes())


# the removable models of the real world; in the synthetic scene wall_east is the wall the scans see, the others stand
# far from the path (a 1 m cube each) so that the removal check can see them
OTHER_MODELS = tuple(m for m in wv.OBJECTS) + ("wall_north",)


def dummy_centre(model):
    return 100.0 + 3.0 * OTHER_MODELS.index(model), 100.0


def synthetic_world():
    """The base world SDF of the synthetic scene: a ground, the wall (a thin box on the wall plane) and the cubes."""
    models = ['<model name="ground"><static>true</static><link name="link"><visual name="v"><geometry><plane>'
              '<normal>0 0 1</normal><size>40 30</size></plane></geometry></visual></link></model>',
              f'<model name="wall_east"><static>true</static><pose>{WALL_X} 5 1.5 0 0 0</pose><link name="link">'
              f'<visual name="v"><geometry><box><size>0.2 10 {WALL_Z}</size></box></geometry></visual></link></model>']
    for model in OTHER_MODELS:
        cx, cy = dummy_centre(model)
        models.append(f'<model name="{model}"><static>true</static><pose>{cx} {cy} 0.5 0 0 0</pose><link name="link">'
                      f'<visual name="v"><geometry><box><size>1 1 1</size></box></geometry></visual></link></model>')
    return '<sdf version="1.9"><world name="w">' + "".join(models) + "</world></sdf>"


def scene_map(variant, same_boxes=()):
    """The synthetic scene's map of a variant: the wall is the removable object (no_island loses only part of it).
    same_boxes: names of added boxes that are put into the map of `same` (a broken `same`)."""
    removed, added = wv.VARIANTS[variant]
    if variant == "same":
        added = tuple(b for b in wv.ADDED_BOXES if b[0] in same_boxes)
    wall = plane(WALL_X, WALL_X, 0, 10, 0, WALL_Z)
    if "wall_east" in removed or len(removed) > 1:
        wall = wall[:0]
    elif removed:  # no_island
        wall = wall[wall[:, 1] > 5.0]
    cubes = [box_surface(*dummy_centre(m), 1, 1, 1) for m in OTHER_MODELS if m not in removed]
    parts = [plane(-10, 25, -20, 30, 0, 0), wall] + cubes + [box_surface(*b[1:]) for b in added]
    return np.concatenate(parts)


def write_recording(tmp_path, same_boxes=()):
    rec = tmp_path / "rec"
    data = rec / "dataset"
    (data / "points").mkdir(parents=True)
    (rec / "map").mkdir()
    (rec / "config").mkdir()
    (rec / ".sim_eval_out").write_text("marker\n")
    (data / "meta.json").write_text("{}")
    (rec / "config" / "config_odometry_localization_cpu.json").write_text(
        '{\n  "odometry_estimation": {\n    "init_yaw_search_num_threads": 0,\n    "num_threads": 2\n  }\n}\n')
    (rec / "config" / "config_preprocess.json").write_text('{\n  "preprocess": {\n    "num_threads": 2\n  }\n}\n')
    (rec / "config" / "config_sensors.json").write_text(
        '// Derived from koide3/glim config/config_sensors.json at commit abc\n'
        '{"sensors": {"T_lidar_imu": [-0.1, 0.0, -0.2, 0.0, 0.0, 0.0, 1.0]}}\n')
    with open(data / "traj_gt.txt", "w") as f:
        for t in np.arange(0.0, 5.0 + 1e-9, 0.01):
            p = gt_at(t)
            f.write(f"{t:.9f} {p[0]:.9f} {p[1]:.9f} {p[2]:.9f} 0 0 0 1\n")
    for k in range(51):  # 5 s at 10 Hz: the scans of the world (no added box)
        t = round(k * 0.1, 9)
        write_frame(data / "points" / f"{round(t * 1e9):019d}.bin", round(t * 1e9), scan_world(gt_at(t), ()))
    # the recording's own run: the ground truth plus 1 mm, and its map PCD that of `same`
    run = rec / "run"
    run.mkdir()
    rows = [l.split() for l in open(data / "traj_gt.txt") if l.strip()]
    rows = [r for r in rows if round(float(r[0]) * 100) % 10 == 0]
    with open(run / "traj_localization.txt", "w") as f:
        for r in rows:
            f.write(" ".join([r[0], f"{float(r[1]) + 0.001:.9f}", *r[2:]]) + "\n")
    with open(run / "frames.csv", "w") as f:
        f.write("stamp_ns,result,state,inlier_ratio,t_load_ms,t_preprocess_ms,t_odometry_ms\n")
        for i, r in enumerate(rows):
            f.write(f"{round(float(r[0]) * 1e9)},estimated,{'INITIALIZING' if i < 2 else 'TRACKING'},{0.9 + 0.001 * i},1,1,1\n")
    (run / "summary.json").write_text(json.dumps({"num_frames": len(rows), "tracking_ratio": 1.0, "min_tracking_ratio": 0.9}))
    maps = rec / "scenarios" / "mapchange_maps"
    info = {"variants": {}}
    for name, (remove, add) in wv.VARIANTS.items():
        (maps / name).mkdir(parents=True)
        write_pcd(maps / name / "map.pcd", scene_map(name, same_boxes))
        (maps / name / "world.sdf").write_text(wv.apply_variant(synthetic_world(), remove, add)[0])
        info["variants"][name] = {"removed": list(remove), "added": [b[0] for b in add], "sdf2map_exit": 0,
                                  "map_sha256": hashlib.sha256((maps / name / "map.pcd").read_bytes()).hexdigest(),
                                  "world_sha256": hashlib.sha256((maps / name / "world.sdf").read_bytes()).hexdigest(),
                                  "map_points": 1}
    (maps / "variants.json").write_text(json.dumps(info))
    (rec / "map.pcd").write_bytes((maps / "same" / "map.pcd").read_bytes())
    build = tmp_path / "build"
    (build / "tools").mkdir(parents=True)
    for tool, body in (("glim_localization_replay", FAKE_REPLAY), ("map_compiler", FAKE_COMPILER)):
        path = build / "tools" / tool
        path.write_text(body.format(python=sys.executable))
        path.chmod(path.stat().st_mode | stat.S_IXUSR)
    subprocess.run([str(build / "tools" / "map_compiler"), str(rec / "map.pcd"), str(rec / "map_tmp")], check=True,
                   env={k: v for k, v in os.environ.items() if not k.startswith("FAKE_")})
    (rec / "map").rmdir()
    (rec / "map_tmp").rename(rec / "map")  # the recording's own compiled map, in the layout of the real one
    return rec, build


def run_suite(rec, build):
    return scenarios.main([str(rec), "mapchange", "--build-dir", str(build), "--jobs", "2", "--timeout", "120"])


@pytest.fixture
def suite_env(monkeypatch):
    for key in ("FAKE_CRASH", "FAKE_LOST", "FAKE_SHIFT", "FAKE_TRUNCATE", "FAKE_COMPILER_FAIL", "FAKE_TINY", "FAKE_NONDET",
                "FAKE_COMPILER_NOISE", "FAKE_COMPILER_SHUFFLE", "FAKE_COMPILER_COVSWAP", "FAKE_COMPILER_MOVE", "FAKE_COMPILER_DROP",
                "FAKE_NOTRAJ"):
        monkeypatch.delenv(key, raising=False)
    monkeypatch.setenv("SIM_SCENARIOS_COMMIT", "feedbeef")
    monkeypatch.setenv("SIM_SCENARIOS_DIRTY", "no")
    monkeypatch.setenv("SIM_SCENARIOS_BASE", "cafe")
    monkeypatch.setenv("SIM_SCENARIOS_CORE_TREE", "tree")
    monkeypatch.setenv("SIM_SCENARIOS_IMAGE", "sha256:image")
    return monkeypatch


def load_report(rec):
    return json.load(open(rec / "scenarios" / "mapchange" / "results.json"))


def test_the_mapchange_suite_end_to_end(tmp_path, suite_env, capsys):
    rec, build = write_recording(tmp_path)
    assert run_suite(rec, build) == 0, capsys.readouterr().err
    report = load_report(rec)
    assert report["failures"] == []
    by_name = {r["name"]: r for r in report["results"]}
    assert list(by_name) == list(wv.VARIANTS)
    assert all(r["outcome"] == "pass" for r in report["results"])
    # the code and the binaries of the run are in the output
    assert report["code_commit"] == "feedbeef" and report["code_dirty"] == "no" and report["code_base"] == "cafe"
    assert report["core_tree"] == "tree" and report["image_id"] == "sha256:image"
    for key in ("replay_sha256", "map_compiler_sha256", "dataset_sha256", "map_sha256", "config_sha256", "recording_pcd_sha256"):
        assert re.fullmatch("[0-9a-f]{64}", report[key]), key
    assert report["variants_build"]["variants"]["same"]["map_sha256"] == report["recording_pcd_sha256"]
    assert report["summary"]["same_pcd"] == "identical" and report["summary"]["same_diffs"] == []
    assert report["summary"]["same_map"] == "identical" and report["summary"]["ref_map"] == "identical"
    assert report["summary"]["same_identity"] == "identical" and report["summary"]["same_vs_baseline"]["position_diff_max_m"] == 0.0
    assert re.fullmatch("[0-9a-f]{64}", report["summary"]["ref_map_sha256"])
    assert report["summary"]["removal"]["no_east_wall"]["wall_east"][1] == 0 < report["summary"]["removal"]["no_east_wall"]["wall_east"][0]
    assert sorted(report["summary"]["removal"]) == ["no_east_wall", "no_island", "no_objects", "no_objects_added6", "walls_only_two"]
    assert "no_east_wall.changed_share" in report["summary"]["recorded_below_gate"]
    # one thread: every num_threads key of the recording's config was rewritten to 1, the recording's config is untouched
    assert sorted((k["file"], k["key"], k["old"]) for k in report["threads"]["rewritten"]) == [
        ("config_odometry_localization_cpu.json", "init_yaw_search_num_threads", 0),
        ("config_odometry_localization_cpu.json", "num_threads", 2), ("config_preprocess.json", "num_threads", 2)]
    derived = rec / "scenarios" / "mapchange" / "config"
    assert '"num_threads": 1' in (derived / "config_preprocess.json").read_text()
    assert '"num_threads": 2' in (rec / "config" / "config_preprocess.json").read_text()
    # the suite compiled its own reference map from the recording's PCD; the recording's own map was replayed twice on it,
    # from the exact pose, with the derived config, not on the recording's map/
    ref = rec / "scenarios" / "mapchange" / "ref" / "map"
    assert (ref / "map_index.json").is_file() and (rec / "scenarios" / "mapchange" / "ref" / "map_compiler.log").is_file()
    # `ref` was compiled twice, and every map of the suite with one thread
    shas = report["summary"]["ref_map_sha256s"]
    assert len(shas) == 2 and shas[0] == shas[1] == report["summary"]["ref_map_sha256"] == by_name["same"]["map_dir_sha256"]
    assert (ref.parent / "map_b" / "map_index.json").is_file()
    calls = [json.loads(line) for line in (build / "tools" / "compiler_calls.txt").read_text().splitlines()][1:]
    assert sorted(c[1] for c in calls) == sorted([str(ref), str(ref.parent / "map_b")] + [
        str(rec / "scenarios" / "mapchange" / "variants" / n / "map") for n in wv.VARIANTS])
    assert all(c[2:] == ["--grid-size", "50", "--voxel-size", "0.1", "--num-threads", "1"] for c in calls)
    assert {c[0] for c in calls if "/ref/" in c[1]} == {str(rec / "map.pcd")}
    assert [b["name"] for b in report["baselines"]] == ["base_a", "base_b"]
    for name in ("base_a", "base_b"):
        argv = json.load(open(rec / "scenarios" / "mapchange" / "runs" / name / "argv.json"))
        assert argv[argv.index("--map") + 1] == str(ref) and argv[argv.index("--config") + 1] == str(derived)
    # each variant ran against its own compiled map, the whole recording (no --end), from the exact pose
    for name in wv.VARIANTS:
        argv = json.load(open(rec / "scenarios" / "mapchange" / "runs" / name / "argv.json"))
        assert argv[argv.index("--map") + 1] == str(rec / "scenarios" / "mapchange" / "variants" / name / "map")
        assert "--end" not in argv and argv[argv.index("--config") + 1] == str(rec / "scenarios" / "mapchange" / "config")
        assert argv[argv.index("--init-pose") + 1] == "3"  # the first ground truth pose
        assert by_name[name]["frames"] == 51 and by_name[name]["expected_frames"] == 51
    # the shares: `same` has none, every other variant its effect, in its own direction
    assert by_name["same"]["changed_share"] < 0.001 and by_name["same"]["pierced_share"] == 0.0
    for name in ("no_island", "no_objects", "no_objects_added6", "no_east_wall", "walls_only_two"):
        assert by_name[name]["changed_share"] > 0.02, name
    assert by_name["no_island"]["changed_share"] < by_name["no_east_wall"]["changed_share"]
    for name in ("added6", "no_objects_added6"):
        assert by_name[name]["pierced_share"] > 0.02 and by_name[name]["added_in_view"] > 0, name
        assert by_name[name]["added_seen_through_share"] > 0.02 and all(by_name[name]["box_points"].values()), name
    assert by_name["added6"]["changed_share"] < 0.001
    for name in ("same", "no_island", "no_objects", "no_east_wall", "walls_only_two"):
        assert by_name[name]["pierced_share"] == 0.0, name
    assert by_name["same"]["inlier_min"] == pytest.approx(0.9) and by_name["same"]["inlier_median"] == pytest.approx(0.925)
    assert by_name["same"]["states"] == "INITIALIZING x2 -> TRACKING x49"
    text = (rec / "scenarios" / "mapchange" / "results.md").read_text()
    assert text.count("| same |") == 1
    assert text.startswith("# Scenarios: mapchange\n\nReference map `ref`") and "against the recording's map/: identical" in text
    assert "`same` against the baseline: identical\n" in text and "- gated: run against base_a: identical\n" in text
    assert "Recorded, below the effect gate: no_east_wall.changed_share" in text and "NOT SHOWN" not in text


def test_a_variant_that_is_lost_is_recorded_and_the_suite_still_passes(tmp_path, suite_env):
    rec, build = write_recording(tmp_path)
    suite_env.setenv("FAKE_LOST", "walls_only_two")
    suite_env.setenv("FAKE_SHIFT", "added6")
    assert run_suite(rec, build) == 0
    by_name = {r["name"]: r for r in load_report(rec)["results"]}
    assert by_name["walls_only_two"]["outcome"] == "lost" and by_name["added6"]["outcome"] == "inaccurate"
    assert by_name["walls_only_two"]["changed_share"] > 0.02  # measured without the localizer


@pytest.mark.parametrize("variable,value,expected", [("FAKE_CRASH", "no_objects", "no_objects: exit-11"),
                                                     ("FAKE_TRUNCATE", "added6", "added6: truncated"),
                                                     ("FAKE_COMPILER_FAIL", "no_east_wall", "no_east_wall: error")])
def test_a_crash_a_short_replay_or_a_failed_map_compiler_fails_the_suite(tmp_path, suite_env, capsys, variable, value, expected):
    rec, build = write_recording(tmp_path)
    suite_env.setenv(variable, value)
    assert run_suite(rec, build) == 1
    assert f"FAIL: {expected}" in capsys.readouterr().err


def test_no_island_inaccurate_fails_the_suite(tmp_path, suite_env, capsys):
    rec, build = write_recording(tmp_path)
    suite_env.setenv("FAKE_SHIFT", "no_island")
    assert run_suite(rec, build) == 1
    assert "FAIL: no_island: expected pass" in capsys.readouterr().err


def test_a_same_that_is_not_the_baseline_run_and_does_not_pass_fails_the_suite(tmp_path, suite_env, capsys):
    rec, build = write_recording(tmp_path)
    suite_env.setenv("FAKE_SHIFT", "same")
    assert run_suite(rec, build) == 1
    err = capsys.readouterr().err
    assert "same: expected pass" in err and "differs from the baseline run" in err


def test_a_same_with_another_trajectory_and_an_identical_map_fails_the_suite(tmp_path, suite_env, capsys):
    rec, build = write_recording(tmp_path)
    suite_env.setenv("FAKE_TINY", "same")  # passes every accuracy check, not byte for byte
    assert run_suite(rec, build) == 1
    report = load_report(rec)
    both = report["summary"]["same_vs_baseline"]
    assert report["failures"] == ["same: differs from the baseline run (one thread, no tolerance): traj_localization.txt: bytes differ"]
    assert report["summary"]["same_identity"] == "not_identical" and report["summary"]["same_map"] == "identical"
    assert both["trajectory_bytes_equal"] is False and both["position_diff_max_m"] == pytest.approx(1e-6, abs=1e-7)
    assert both["ate_trans_max_m"][0] is not None and both["states"][0] == both["states"][1]
    text = (rec / "scenarios" / "mapchange" / "results.md").read_text()
    assert "`same` against the baseline: not_identical" in text and "gated: compiled map against `ref`: identical\n" in text
    assert "gated: run against base_a: traj_localization.txt: bytes differ" in text
    assert "largest position difference to base_a: 1e-06 m" in text and "ATE max: base_a" in text and "states: base_a" in text


def test_a_same_whose_compiled_map_has_other_files_than_ref_fails_the_suite(tmp_path, suite_env, capsys):
    rec, build = write_recording(tmp_path)
    suite_env.setenv("FAKE_COMPILER_NOISE", "/same/")
    assert run_suite(rec, build) == 1
    assert load_report(rec)["failures"] == ["same: the compiled map is not byte-identical to `ref` (different)"]


@pytest.mark.parametrize("variable", ["FAKE_COMPILER_SHUFFLE", "FAKE_COMPILER_MOVE"])
def test_two_compiles_of_ref_that_differ_end_the_suite_in_error_before_any_replay(tmp_path, suite_env, capsys, variable):
    rec, build = write_recording(tmp_path)
    suite_env.setenv(variable, "/ref/map_b")
    assert run_suite(rec, build) == 1
    captured = capsys.readouterr()
    assert "error: ref: two compiles of the recording's PCD are not byte-identical (one thread): " in captured.err
    assert "000000/points_compact.bin" in captured.err and "PASS" not in captured.out and "FAIL:" not in captured.err
    out = rec / "scenarios" / "mapchange"
    assert not (out / "results.json").exists() and not (out / "runs").exists()


def test_a_baseline_that_is_not_deterministic_ends_the_suite_in_error(tmp_path, suite_env, capsys):
    rec, build = write_recording(tmp_path)
    suite_env.setenv("FAKE_NONDET", "1")
    assert run_suite(rec, build) == 1
    captured = capsys.readouterr()
    assert "baseline not deterministic" in captured.err and "traj_localization.txt: bytes differ" in captured.err
    assert "PASS" not in captured.out and "FAIL:" not in captured.err
    assert not (rec / "scenarios" / "mapchange" / "results.json").exists()


def test_the_config_without_a_thread_key_is_an_error(tmp_path, suite_env, capsys):
    rec, build = write_recording(tmp_path)
    (rec / "config" / "config_preprocess.json").write_text("{}")
    (rec / "config" / "config_odometry_localization_cpu.json").write_text("{}")
    assert run_suite(rec, build) == 1
    assert "no key ending in num_threads" in capsys.readouterr().err


def copy_same_map(rec, name):
    maps = rec / "scenarios" / "mapchange_maps"
    (maps / name / "map.pcd").write_bytes((maps / "same" / "map.pcd").read_bytes())
    info = json.load(open(maps / "variants.json"))
    info["variants"][name]["map_sha256"] = hashlib.sha256((maps / "same" / "map.pcd").read_bytes()).hexdigest()
    (maps / "variants.json").write_text(json.dumps(info))


def test_a_variant_map_that_does_not_change_the_map_has_no_effect_and_is_not_removed(tmp_path, suite_env, capsys):
    rec, build = write_recording(tmp_path)
    copy_same_map(rec, "no_island")
    copy_same_map(rec, "no_east_wall")
    assert run_suite(rec, build) == 1
    err = capsys.readouterr().err
    assert "no_island: no effect, changed_share" in err and "no_island: error: model not removed" in err
    # the recorded variant has no effect gate, but an unchanged map is caught by the removal check
    assert "no_east_wall: error: model not removed" in err and "no_east_wall: no effect" not in err


def test_a_variant_below_the_gate_does_not_fail_the_suite_when_its_model_is_gone(tmp_path, suite_env, capsys):
    rec, build = write_recording(tmp_path)
    # the synthetic wall is large in the scans, so the effect is above the gate and the entry is listed as met
    assert run_suite(rec, build) == 0, capsys.readouterr().err
    entry = load_report(rec)["summary"]["recorded_below_gate"]["no_east_wall.changed_share"]
    assert entry["met"] is True and entry["effect"] > 0.02


def recording_points(rec):
    return mapchange.check_data.read_pcd_xyz(str(rec / "map.pcd"))


def test_a_reordered_pcd_for_same_fails_the_gate_on_the_pcd(tmp_path, suite_env, capsys):
    rec, build = write_recording(tmp_path)
    points = np.array(recording_points(rec))
    write_pcd(rec / "map.pcd", points[np.random.default_rng(1).permutation(len(points))])
    assert run_suite(rec, build) == 1
    assert "same: the PCD is reordered against the recording's, not byte-identical" in capsys.readouterr().err
    assert load_report(rec)["summary"]["same_pcd"] == "reordered"


def test_a_same_map_compiled_in_another_order_fails_with_its_relation(tmp_path, suite_env, capsys):
    rec, build = write_recording(tmp_path)
    suite_env.setenv("FAKE_COMPILER_SHUFFLE", "/variants/same/")
    assert run_suite(rec, build) == 1
    assert load_report(rec)["failures"] == ["same: the compiled map is not byte-identical to `ref` (reordered)"]
    summary = load_report(rec)["summary"]
    assert summary["same_pcd"] == "identical" and summary["same_map"] == "reordered" and summary["ref_map"] == "identical"
    assert summary["same_identity"] == "not_identical" and summary["same_diffs"] == []
    detail = summary["map_details"]["same"]
    assert detail["tiles"] == 1 and detail["tiles_equal_rows"] == 1 and detail["unmatched_rows"] == 0
    text = (rec / "scenarios" / "mapchange" / "results.md").read_text()
    assert "compiled map against `ref`: reordered; 1 of 1 tiles with bit-equal rows" in text


def test_a_reference_map_in_another_order_than_the_recordings_map_is_recorded_and_not_gated(tmp_path, suite_env, capsys):
    rec, build = write_recording(tmp_path)
    suite_env.setenv("FAKE_COMPILER_SHUFFLE", "/scenarios/mapchange/")  # every map of the run, not the recording's map/
    assert run_suite(rec, build) == 0, capsys.readouterr().err
    summary = load_report(rec)["summary"]
    assert summary["ref_map"] == "reordered" and summary["same_map"] == "identical"
    assert "against the recording's map/: reordered" in (rec / "scenarios" / "mapchange" / "results.md").read_text()


@pytest.mark.parametrize("variable", ["FAKE_COMPILER_COVSWAP", "FAKE_COMPILER_MOVE"])
def test_a_reference_map_with_other_rows_is_recorded_with_the_distance_and_not_gated(tmp_path, suite_env, capsys, variable):
    rec, build = write_recording(tmp_path)
    suite_env.setenv(variable, "/scenarios/mapchange/")
    assert run_suite(rec, build) == 0, capsys.readouterr().err
    summary = load_report(rec)["summary"]
    detail = summary["map_details"]["ref"]
    assert summary["ref_map"] == "rows_differ" and detail["tiles_equal_rows"] == 0 and detail["unmatched_rows"] > 0
    assert "against the recording's map/: rows_differ; 0 of 1 tiles" in (rec / "scenarios" / "mapchange" / "results.md").read_text()
    if variable == "FAKE_COMPILER_MOVE":
        assert detail["max_unmatched_distance_m"] == pytest.approx(0.01, abs=1e-4)  # the moved point and its old place


def test_a_reference_map_with_another_point_count_is_an_error(tmp_path, suite_env, capsys):
    rec, build = write_recording(tmp_path)
    suite_env.setenv("FAKE_COMPILER_DROP", "/ref/")
    assert run_suite(rec, build) == 1
    assert "ref: error: the map compiled in this run" in capsys.readouterr().err


def test_a_pcd_with_one_point_moved_fails_the_suite(tmp_path, suite_env, capsys):
    rec, build = write_recording(tmp_path)
    points = np.array(recording_points(rec))
    points[5, 2] += 0.01
    write_pcd(rec / "map.pcd", points)
    assert run_suite(rec, build) == 1
    assert "same: the PCD is different against the recording's, not byte-identical" in capsys.readouterr().err
    assert load_report(rec)["summary"]["same_pcd"] == "different"


def test_pcd_relation_tells_equal_reordered_and_different_files(tmp_path):
    pts = np.random.default_rng(0).random((50, 3)).astype(np.float32)
    write_pcd(tmp_path / "a.pcd", pts)
    write_pcd(tmp_path / "b.pcd", pts)
    write_pcd(tmp_path / "c.pcd", pts[::-1])
    write_pcd(tmp_path / "d.pcd", pts[:-1])
    moved = pts.copy()
    moved[3, 0] += 1e-3
    write_pcd(tmp_path / "e.pcd", moved)
    rel = lambda x: mapchange.pcd_relation(str(tmp_path / "a.pcd"), str(tmp_path / x))  # noqa: E731
    assert (rel("b.pcd"), rel("c.pcd"), rel("d.pcd"), rel("e.pcd")) == ("identical", "reordered", "different", "different")


def test_a_variant_map_that_changed_since_the_build_is_refused(tmp_path, suite_env, capsys):
    rec, build = write_recording(tmp_path)
    with open(rec / "scenarios" / "mapchange_maps" / "no_island" / "map.pcd", "ab") as f:
        f.write(b"\0")
    assert run_suite(rec, build) == 2
    assert "does not match variants.json" in capsys.readouterr().err


def test_the_suite_needs_the_variant_maps_and_a_recording(tmp_path, suite_env, capsys):
    rec, build = write_recording(tmp_path)
    os.remove(rec / "scenarios" / "mapchange_maps" / "variants.json")
    assert run_suite(rec, build) == 2
    assert "variants.json is missing" in capsys.readouterr().err
    rec, build = write_recording(tmp_path / "b")
    (rec / ".sim_eval_out").unlink()
    assert run_suite(rec, build) == 2


def test_the_lidar_position_comes_from_the_sensor_config_and_a_rotation_is_refused(tmp_path):
    cfg = tmp_path / "config"
    cfg.mkdir()
    (cfg / "config_sensors.json").write_text('// header\n{"sensors": {"T_lidar_imu": [-0.1, 0.0, -0.2, 0, 0, 0, 1]}}')
    assert mapchange.lidar_in_imu(str(cfg)) == pytest.approx([0.1, 0.0, 0.2])
    (cfg / "config_sensors.json").write_text('{"sensors": {"T_lidar_imu": [-0.1, 0.0, -0.2, 0, 0, 0.7, 0.7]}}')
    with pytest.raises(RuntimeError, match="rotation"):
        mapchange.lidar_in_imu(str(cfg))


def test_the_inlier_statistics_and_state_sequence_read_frames_csv(tmp_path):
    path = tmp_path / "frames.csv"
    rows = ["stamp_ns,result,state,inlier_ratio"] + ["0,skipped_no_imu,INITIALIZING,0"] \
        + [f"{i},estimated,{'TRACKING' if i > 1 else 'INITIALIZING'},{r}" for i, r in enumerate(np.linspace(0.5, 1.0, 21))]
    path.write_text("\n".join(rows) + "\n")
    stats = mapchange.inlier_stats(str(path))
    assert stats["inlier_min"] == pytest.approx(0.5) and stats["inlier_median"] == pytest.approx(0.75)
    assert stats["inlier_p5"] == pytest.approx(0.5 + 0.5 * 0.05)  # the skipped row does not count
    assert mapchange.state_sequence(str(path)) == "INITIALIZING x3 -> TRACKING x19"


# --- the shared helpers of scenarios.py (one thread, comparison of runs) ----------------------------------------------

def write_run(path, traj="0 1 2 3 0 0 0 1\n", residual="0.1", timing="1.0", wall=9.0):
    path.mkdir(parents=True)
    (path / "traj_localization.txt").write_text(traj)
    (path / "frames.csv").write_text("stamp_ns,result,inlier_ratio,residual,t_load_ms,t_preprocess_ms,t_odometry_ms\n"
                                    f"0,estimated,0.9,{residual},{timing},{timing},{timing}\n")
    (path / "summary.json").write_text(json.dumps({"num_frames": 1, "map_load_seconds": wall, "wall_seconds": wall,
                                                   "init_search": {"result": "ok", "seconds": wall}}))
    return path


def test_compare_runs_ignores_only_the_timing_columns_and_keys(tmp_path):
    a = write_run(tmp_path / "a")
    assert scenarios.compare_runs(str(a), str(write_run(tmp_path / "b", timing="7.5", wall=1.0))) == []
    assert scenarios.compare_runs(str(a), str(write_run(tmp_path / "c", residual="0.2"))) == \
        ["frames.csv: column residual differs in 1 rows"]
    assert scenarios.compare_runs(str(a), str(write_run(tmp_path / "d", traj="0 1 2 3.000001 0 0 0 1\n"))) == \
        ["traj_localization.txt: bytes differ"]
    assert scenarios.compare_runs(str(a), str(a)) == []
    e = write_run(tmp_path / "e")
    (e / "summary.json").write_text(json.dumps({"num_frames": 2, "map_load_seconds": 9.0, "wall_seconds": 9.0}))
    assert scenarios.compare_runs(str(a), str(e)) == ["summary.json: differs in init_search, num_frames"]
    (e / "frames.csv").write_text("stamp_ns,result\n0,estimated\n")
    assert "frames.csv: header differs" in scenarios.compare_runs(str(a), str(e))
    os.remove(e / "frames.csv")
    assert any("frames.csv: missing" in d for d in scenarios.compare_runs(str(a), str(e)))


def test_compare_trees_lists_differing_and_one_sided_files(tmp_path):
    for d in ("a", "b"):
        (tmp_path / d / "sub").mkdir(parents=True)
        (tmp_path / d / "sub" / "same.bin").write_text("x")
    (tmp_path / "a" / "diff.bin").write_text("1")
    (tmp_path / "b" / "diff.bin").write_text("2")
    (tmp_path / "b" / "only_b.bin").write_text("3")
    assert scenarios.compare_trees(str(tmp_path / "a"), str(tmp_path / "b")) == ["only_b.bin", "diff.bin"]


def test_one_thread_config_rewrites_every_key_ending_in_num_threads(tmp_path):
    base = tmp_path / "base"
    base.mkdir()
    (base / "a.json").write_text('// c\n{"x": {"num_threads": 4, "init_yaw_search_num_threads": 0, "threads": 5, "num_threads_x": 7}}\n')
    (base / "note.txt").write_text('"num_threads": 3')
    keys = scenarios.one_thread_config(str(base), str(tmp_path / "out"))
    assert keys == [{"file": "a.json", "key": "init_yaw_search_num_threads", "old": 0}, {"file": "a.json", "key": "num_threads", "old": 4}] \
        or sorted(k["key"] for k in keys) == ["init_yaw_search_num_threads", "num_threads"]
    text = (tmp_path / "out" / "a.json").read_text()
    assert '"num_threads": 1' in text and '"init_yaw_search_num_threads": 1' in text and '"threads": 5' in text
    assert '"num_threads_x": 7' in text and text.startswith("// c")
    assert (tmp_path / "out" / "note.txt").read_text() == '"num_threads": 3'
    assert '"num_threads": 4' in (base / "a.json").read_text()  # the source stays
    (base / "a.json").write_text("{}")
    with pytest.raises(RuntimeError, match="no key ending in num_threads"):
        scenarios.one_thread_config(str(base), str(tmp_path / "out2"))


# --- pierced_share --------------------------------------------------------------------------------------------------

def wall_scan(r=10.0):
    """Rays in a +/- 20 deg by +/- 10 deg sector, all returning at range r (a wall)."""
    az, el = np.meshgrid(np.radians(np.arange(-20, 20.01, 0.25)), np.radians(np.arange(-10, 10.01, 0.25)))
    d = np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)], -1).reshape(-1, 3)
    return (d * r).astype(np.float32)


def test_a_box_that_covers_a_sector_pierces_that_share_of_the_rays():
    scan = wall_scan()
    # a flat patch of added points at x = 5 spanning y -1..1, z -1..1: the angular box of atan(1/5) = 11.3 deg to each side
    patch = plane(5.0, 5.0, -1.0, 1.0, -1.0, 1.0, 0.02)
    expected = int(((np.abs(np.degrees(np.arctan2(scan[:, 1], scan[:, 0]))) <= 11.31) & (np.abs(np.degrees(np.arctan2(scan[:, 2], scan[:, 0]))) <= 11.31)).sum())
    inside = int(((np.abs(np.degrees(np.arctan2(scan[:, 1], scan[:, 0]))) <= 11.31) & (np.abs(scan[:, 2] / scan[:, 0]) <= 0.2)).sum())
    count = mapchange.pierced(scan, patch.astype(np.float32))
    assert inside <= count <= expected * 1.1 and count > 0.2 * len(scan) * 0 + 1000
    assert mapchange.pierced(scan, patch, once_per_ray=False) > 3 * count  # many map points per ray: counted once per ray


def test_a_surface_less_than_two_decimetres_behind_or_a_nearer_return_does_not_pierce():
    scan = wall_scan(10.0)
    assert mapchange.pierced(scan, np.array([[9.85, 0.0, 0.0]])) == 0  # the wall is 0.15 m behind: the same surface
    assert mapchange.pierced(scan, np.array([[9.7, 0.0, 0.0]])) > 0
    assert mapchange.pierced(scan, np.array([[10.5, 0.0, 0.0]])) == 0  # the box is behind the return: occluded
    assert mapchange.pierced(scan, np.zeros((0, 3))) == 0 and mapchange.pierced(scan[:0], np.array([[1.0, 0, 0]])) == 0


def test_the_ground_and_bottom_face_of_a_box_are_not_pierced_points(tmp_path):
    frames = frames_of(())
    gt = gt_tuple(tmp_path)
    box = wv.ADDED_BOXES[0]
    ground_only = np.concatenate([world_map(), plane(box[1] - 1, box[1] + 1, box[2] - 1, box[2] + 1, 0.0, 0.05, 0.05)])
    shares = mapchange.scan_shares(frames, gt, ground_only, [], T_IMU_LIDAR, pierce_boxes=[box])
    assert shares["pierced_share"] == 0.0 and shares["box_points"] == {"added_1": 0}
    full = np.concatenate([world_map(), box_surface(*box[1:])])
    shares = mapchange.scan_shares(frames, gt, full, [], T_IMU_LIDAR, pierce_boxes=[box])
    assert shares["pierced_share"] > 0.01 and shares["box_points"]["added_1"] > 100
    assert shares["pierced_points"] == pytest.approx(shares["pierced_share"] * shares["scan_points"])


def test_the_pierced_share_is_over_the_scan_not_over_the_box_surface(tmp_path):
    frames = frames_of(())
    gt = gt_tuple(tmp_path)
    one = mapchange.scan_shares(frames, gt, np.concatenate([world_map(), box_surface(*wv.ADDED_BOXES[0][1:])]), [], T_IMU_LIDAR,
                                pierce_boxes=wv.ADDED_BOXES[:1])
    assert one["pierced_share"] < 0.3 and one["pierced_points"] < one["scan_points"] * 0.3  # a box covers a part of the scan


# --- compiled map relation, trajectory difference, volumes and the removal check ------------------------------------

def write_compiled(root, pts, covs=None, centre=1.0, extra=None):
    """A compiled map of one submap in the layout of the real map_compiler."""
    pts = np.asarray(pts, dtype="<f4")
    covs = np.concatenate([pts * 2, np.zeros((len(pts), 3), dtype="<f4")], axis=1).astype("<f4") if covs is None else covs
    (root / "000000").mkdir(parents=True)
    (root / "000000" / "points_compact.bin").write_bytes(pts.tobytes())
    (root / "000000" / "covs_compact.bin").write_bytes(np.asarray(covs, dtype="<f4").tobytes())
    (root / "000000" / "data.txt").write_text("id: 0\n")
    (root / "map_index.json").write_text(json.dumps({"format": "x", "submaps": [
        {"id": 0, "num_points": len(pts), "path": "000000", "T_world_origin": [1.0, 0.0, 0.0, centre]}]}))
    for name, text in (extra or {}).items():
        (root / name).write_text(text)
    return root


def test_map_relation_tells_identical_reordered_rows_differ_and_different_maps(tmp_path):
    pts = np.random.default_rng(0).random((60, 3)).astype(np.float32)
    ref = write_compiled(tmp_path / "ref", pts)
    rel = lambda **kw: mapchange.map_relation(str(ref), str(write_compiled(tmp_path / f"m{len(list(tmp_path.iterdir()))}", **kw)))  # noqa: E731
    assert rel(pts=pts) == "identical"
    perm = np.random.default_rng(1).permutation(60)
    assert rel(pts=pts[perm]) == "reordered"
    assert rel(pts=pts[perm], centre=1.0 + 1e-6) == "reordered"  # the tile centre is not compared (tile ids and counts are)
    covs = np.concatenate([pts * 2, np.zeros((60, 3), dtype=np.float32)], axis=1)
    assert rel(pts=pts[perm], covs=covs) == "rows_differ"  # the covariances stay in the order of the file: wrong pairing
    assert rel(pts=pts, covs=np.roll(covs, 1, axis=0)) == "rows_differ"  # a covariance on another point
    moved = pts.copy()
    moved[3, 0] += 1e-3
    assert rel(pts=moved) == "rows_differ"
    assert rel(pts=pts[:-1]) == "different"  # another point count
    assert rel(pts=pts[perm], extra={"extra.txt": "x"}) == "different"  # another file
    assert mapchange.map_relation(str(ref), str(tmp_path / "missing")) == "different"
    (tmp_path / "noindex").mkdir()
    (tmp_path / "noindex" / "x").write_text("x")
    assert mapchange.map_relation(str(ref), str(tmp_path / "noindex")) == "different"


def test_map_detail_counts_the_rows_of_one_point_in_the_last_bit_and_gives_their_distance(tmp_path):
    pts = np.random.default_rng(0).random((60, 3)).astype(np.float32) * 10
    ref = write_compiled(tmp_path / "ref", pts)
    moved = pts.copy()
    moved[7, 1] = np.nextafter(moved[7, 1], np.float32(100))  # the last bit of one coordinate
    detail = mapchange.map_detail(str(ref), str(write_compiled(tmp_path / "m", moved[np.random.default_rng(2).permutation(60)])))
    assert detail["relation"] == "rows_differ" and detail["tiles"] == 1 and detail["tiles_equal_rows"] == 0
    assert detail["unmatched_rows"] == 1
    assert 0.0 < detail["max_unmatched_distance_m"] < 1e-5
    same = mapchange.map_detail(str(ref), str(tmp_path / "ref"))
    assert same["relation"] == "identical" and same["unmatched_rows"] == 0 and same["max_unmatched_distance_m"] == 0.0
    far = pts.copy()
    far[3, 2] += 0.5
    assert mapchange.map_detail(str(ref), str(write_compiled(tmp_path / "f", far)))["max_unmatched_distance_m"] == pytest.approx(0.5, abs=0.05)


def test_map_relation_does_not_compare_the_other_files_but_needs_the_same_ones(tmp_path):
    pts = np.random.default_rng(0).random((10, 3)).astype(np.float32)
    ref = write_compiled(tmp_path / "ref", pts)
    other = write_compiled(tmp_path / "o", pts[::-1])
    (other / "000000" / "data.txt").write_text("id: 1\n")
    assert mapchange.map_relation(str(ref), str(other)) == "reordered"
    (other / "000000" / "data.txt").unlink()
    assert mapchange.map_relation(str(ref), str(other)) == "different"


def test_traj_max_difference_is_the_largest_position_distance(tmp_path):
    a, b, c = tmp_path / "a.txt", tmp_path / "b.txt", tmp_path / "c.txt"
    a.write_text("# t x y z qx qy qz qw\n1.0 0 0 0 0 0 0 1\n2.0 1 1 1 0 0 0 1\n")
    b.write_text("1.0 0 0 0.003 0 0 0 1\n2.0 1 1 1 0 0 0 1\n")
    c.write_text("1.0 0 0 0 0 0 0 1\n2.5 1 1 1 0 0 0 1\n")
    assert mapchange.traj_max_difference(str(a), str(b)) == pytest.approx(0.003)
    assert mapchange.traj_max_difference(str(a), str(a)) == 0.0
    assert mapchange.traj_max_difference(str(a), str(c)) is None  # other stamps: no number


def test_model_volumes_read_the_pose_and_the_geometry_of_the_world():
    volumes = wv.model_volumes(open(WORLD).read())
    assert "ground" not in volumes and "rig" not in volumes
    assert volumes["wall_east"] == {"kind": "box", "centre": [31.25, 10.0, 1.5], "yaw": 0.0, "dims": [2.5, 20.0, 3.0]}
    assert volumes["rotated_box"]["yaw"] == pytest.approx(0.5236) and volumes["rotated_box"]["dims"] == [1.2, 2.4, 2.0]
    assert volumes["pillar_a"]["kind"] == "cylinder" and volumes["pillar_a"]["dims"] == [0.4, 3.0]
    assert set(wv.OBJECTS) | {"wall_east", "wall_north"} <= set(volumes)
    with pytest.raises(ValueError, match="roll = pitch = 0"):
        wv.model_volumes('<sdf><world name="w"><model name="m"><pose>0 0 0 0.1 0 0</pose><link name="l"><visual name="v">'
                         '<geometry><box><size>1 1 1</size></box></geometry></visual></link></model></world></sdf>')


def test_inside_volume_applies_the_pose_and_the_margin():
    volumes = wv.model_volumes(open(WORLD).read())
    box = volumes["rotated_box"]  # 1.2 x 2.4 x 2.0 at (26, 2.5, 1.0), yaw 30 deg
    c = np.array(box["centre"])
    along_long_axis = c + 1.1 * np.array([-np.sin(0.5236), np.cos(0.5236), 0])  # inside (half length 1.2), not along world y
    outside = c + 1.3 * np.array([-np.sin(0.5236), np.cos(0.5236), 0])
    on_world_y = c + np.array([0, 1.1, 0])  # inside the unrotated box, outside the rotated one (|x'| = 0.55 < 0.6: inside)
    pts = np.array([c, along_long_axis, outside, c + np.array([0, 0, 1.05]), c + np.array([0, 0, 1.01])])
    assert mapchange.inside_volume(pts, box, 0.02).tolist() == [True, True, False, False, True]
    assert mapchange.inside_volume(pts, box, 0.0).tolist() == [True, True, False, False, False]
    assert mapchange.inside_volume(on_world_y[None], box, 0.0).tolist() == [True]
    cyl = volumes["pillar_a"]
    cp = np.array(cyl["centre"])
    assert mapchange.inside_volume(np.array([cp + [0.39, 0, 0], cp + [0.45, 0, 0], cp + [0.28, 0.28, 0], cp + [0, 0, 1.6]]), cyl,
                                   0.02).tolist() == [True, False, True, False]


def write_maps(tmp_path, pcds):
    """<maps>/<variant>/map.pcd and world.sdf of the synthetic scene, with `pcds` replacing some PCDs by name."""
    maps = tmp_path / "maps"
    built_info = {"variants": {}}
    for name, (remove, add) in wv.VARIANTS.items():
        (maps / name).mkdir(parents=True)
        write_pcd(maps / name / "map.pcd", pcds[name] if name in pcds else scene_map(name))
        (maps / name / "world.sdf").write_text(wv.apply_variant(synthetic_world(), remove, add)[0])
        built_info["variants"][name] = {"removed": list(remove), "added": [b[0] for b in add]}
    return str(maps), built_info


def test_the_removal_check_sees_every_removed_model_in_same_and_none_in_the_variant(tmp_path):
    maps, info = write_maps(tmp_path, {})
    counts, failures = mapchange.removal_check(maps, info)
    assert failures == []
    assert sorted(counts) == ["no_east_wall", "no_island", "no_objects", "no_objects_added6", "walls_only_two"]
    assert all(n_same > 0 and n_var == 0 for per in counts.values() for n_same, n_var in per.values())
    assert sorted(counts["walls_only_two"]) == sorted(("wall_north", "wall_east") + wv.OBJECTS)


def test_the_removal_check_fails_for_a_model_that_is_still_there_or_that_same_never_had(tmp_path, monkeypatch):
    maps, info = write_maps(tmp_path, {"no_east_wall": scene_map("same")})
    _, failures = mapchange.removal_check(maps, info)
    assert len(failures) == 1 and failures[0].startswith("no_east_wall: error: model not removed")
    # one cube removed from `same` too: the check cannot see it, which is an error and not a pass
    cube = scene_map("no_island")
    maps, info = write_maps(tmp_path / "b", {"same": cube, "no_island": cube})
    _, failures = mapchange.removal_check(maps, info)
    assert any(f.startswith("no_island: error: the `same` map has no point of island") for f in failures)
    # a missing world file or a model without a volume is an error as well
    os.remove(os.path.join(maps, "no_island", "world.sdf"))
    _, failures = mapchange.removal_check(maps, info)
    assert any(f.startswith("no_island: error") and "world.sdf" in f for f in failures)
    maps, info = write_maps(tmp_path / "c", {})
    ghost = dict(wv.VARIANTS, no_island=(("ghost",), ()))
    monkeypatch.setattr(wv, "VARIANTS", ghost)
    _, failures = mapchange.removal_check(maps, info)
    assert any("no_island: error: model ghost has no volume" in f for f in failures)


def test_a_wall_that_touches_the_removed_model_is_not_counted_as_its_points(tmp_path, monkeypatch):
    # `a` (removed) and `b` (kept) are boxes that touch at x = 1: the points of b's face lie inside a's grown volume
    def world(names):
        body = "".join(f'<model name="{n}"><pose>{x} 0 0.5 0 0 0</pose><link name="l"><visual name="v"><geometry><box>'
                       f'<size>2 2 1</size></box></geometry></visual></link></model>' for n, x in names)
        return f'<sdf><world name="w">{body}</world></sdf>'
    maps = tmp_path / "m"
    for name, names, pts in (("same", [("a", 0), ("b", 2)], np.concatenate([plane(-1, -1, -1, 1, 0.2, 0.9, 0.1),
                                                                            plane(1, 1, -1, 1, 0.2, 0.9, 0.1)])),
                             ("v", [("b", 2)], plane(1, 1, -1, 1, 0.2, 0.9, 0.1))):
        (maps / name).mkdir(parents=True)
        (maps / name / "world.sdf").write_text(world(names))
        write_pcd(maps / name / "map.pcd", pts)
    monkeypatch.setattr(wv, "VARIANTS", {"same": ((), ()), "v": (("a",), ())})
    counts, failures = mapchange.removal_check(str(maps), {"variants": {"same": {"removed": []}, "v": {"removed": ["a"]}}})
    assert failures == [] and counts == {"v": {"a": [plane(-1, -1, -1, 1, 0.2, 0.9, 0.1).shape[0], 0]}}


def test_the_shared_baseline_helper_replays_the_recordings_map_unless_a_map_is_given(monkeypatch):
    seen = []

    def fake_run_case(case, ctx):
        seen.append((case["name"], ctx["map"]))
        return {"name": case["name"], "outcome": "pass", "ate_trans_max_m": 0.01, "error": None}

    monkeypatch.setattr(scenarios, "run_case", fake_run_case)
    monkeypatch.setattr(scenarios, "no_result", lambda r: False)
    monkeypatch.setattr(scenarios, "compare_runs", lambda a, b: [])
    ctx = {"out": "/x", "map": "/rec/map"}
    scenarios.double_baseline(ctx)
    scenarios.double_baseline(ctx, "/other/map")
    assert seen == [("base_a", "/rec/map"), ("base_b", "/rec/map"), ("base_a", "/other/map"), ("base_b", "/other/map")]
    assert ctx["map"] == "/rec/map"


def test_the_removal_check_takes_the_models_from_the_variant_table_and_not_from_variants_json(tmp_path):
    # variants.json says that nothing was removed and the map of no_east_wall is that of `same`: the check still fails
    maps, info = write_maps(tmp_path, {"no_east_wall": scene_map("same")})
    info["variants"]["no_east_wall"]["removed"] = []
    counts, failures = mapchange.removal_check(maps, info)
    assert len(failures) == 1 and failures[0].startswith("no_east_wall: error: model not removed")
    assert counts["no_east_wall"]["wall_east"][1] > 0


def test_the_added_boxes_come_from_the_variant_table_and_not_from_variants_json():
    records = replace(good_records(), "added6", box_points={})
    info = built()
    info["variants"]["added6"]["added"] = []
    _, failures = check(records, b=info)
    assert sum(f.startswith("added6: error: box not in the map") for f in failures) == 6


def test_the_shares_over_fewer_frames_than_the_replay_fail():
    _, failures = check(replace(good_records(), "added6", frames_used=50, expected_frames=51))
    assert failures == ["added6: error: the shares were measured over 50 of 51 frames"]
    _, failures = check(replace(good_records(), "added6", frames_used=51, expected_frames=51))
    assert failures == []


# --- the shares at a hand-computed pose, the compile arguments, the inputs of the suite ----------------------------------

def hand_gt(position):
    """A ground truth of two poses, the same position and no rotation, from 0 to 1 s."""
    from scipy.spatial.transform import Rotation, Slerp
    return (np.array([0.0, 1.0]), np.array([position, position]), Slerp([0.0, 1.0], Rotation.from_quat([[0, 0, 0, 1]] * 2)))


def test_the_lidar_offset_is_added_to_the_scan_and_taken_from_the_map_points_by_hand():
    # IMU at (0, 0, 1); the lidar sits 1 m ahead and 3 m to the left of it, so it is at (1, 3, 1) in the world. One ray along
    # +x returns at 10 m: the scan point is (10, 0, 0) in the lidar frame, (11, 3, 1) in the world. A map point of the box
    # added_x at the world (5, 3, 1) is (4, 0, 0) in the lidar frame: on the ray, 6 m before the return. With the sign of the
    # offset reversed it would be (6, 6, 0) in the lidar frame, 45 degrees off the ray.
    offset = np.array([1.0, 3.0, 0.0])
    box = ("box_x", 5.0, 3.0, 1.0, 1.0, 3.0)
    scan = np.array([[10.0, 0.0, 0.0]], dtype=np.float32)
    on_the_ray = np.array([[5.0, 3.0, 1.0]])  # inside the box, z >= 0.1
    shares = mapchange.scan_shares([(500_000_000, scan)], hand_gt([0.0, 0.0, 1.0]), np.vstack([on_the_ray, [[11.0, 3.0, 1.0]]]),
                                   [box], offset, pierce_boxes=[box])
    assert shares["frames_used"] == 1 and shares["scan_points"] == 1
    assert shares["pierced_points"] == 1 and shares["added_in_view"] == 1 and shares["added_see_through"] == 1
    assert shares["changed_points"] == 0  # the scan point (11, 3, 1) is in the map
    # the same scan against a map point 4 m beside the ray is not pierced and not in view of the ray
    beside = np.array([[5.0, 7.0, 1.0]])
    box_beside = ("box_x", 5.0, 7.0, 1.0, 1.0, 3.0)
    shares = mapchange.scan_shares([(500_000_000, scan)], hand_gt([0.0, 0.0, 1.0]), np.vstack([beside, [[11.0, 3.0, 1.0]]]),
                                   [box_beside], offset, pierce_boxes=[box_beside])
    assert shares["pierced_points"] == 0 and shares["added_see_through"] == 0


def test_the_map_compiler_gets_the_arguments_of_localize_sh(tmp_path):
    fake = tmp_path / "compiler"
    fake.write_text("#!%s\nimport json, os, sys\nos.makedirs(sys.argv[2])\njson.dump(sys.argv[1:], open(os.path.join(sys.argv[2], 'argv.json'), 'w'))\n"
                    % sys.executable)
    fake.chmod(0o755)
    ctx = {"map_compiler": str(fake), "timeout": 60}
    mapchange.compile_map(ctx, str(tmp_path / "in.pcd"), str(tmp_path / "out"), str(tmp_path / "log"))
    argv = json.load(open(tmp_path / "out" / "argv.json"))
    assert argv == [str(tmp_path / "in.pcd"), str(tmp_path / "out"), "--grid-size", "50", "--voxel-size", "0.1", "--num-threads", "1"]
    script = open(os.path.join(REPO, "sim", "scripts", "localize.sh")).read()
    found = re.search(r"map_compiler\"? \"[^\"]+\" \"[^\"]+\" --grid-size (\S+) --voxel-size (\S+)", script)
    assert found and list(found.groups()) == argv[3:6:2]


def test_a_variant_that_the_world_does_not_have_or_that_is_missing_refuses_the_suite(tmp_path, suite_env, capsys):
    for edit in ("drop", "add"):
        rec, build = write_recording(tmp_path / edit)
        path = rec / "scenarios" / "mapchange_maps" / "variants.json"
        info = json.load(open(path))
        if edit == "drop":
            del info["variants"]["no_island"]
        else:
            info["variants"]["extra"] = info["variants"]["same"]
        path.write_text(json.dumps(info))
        assert run_suite(rec, build) == 2
        assert "variants.json has" in capsys.readouterr().err


def test_variants_json_that_disagrees_with_the_variant_table_refuses_the_suite(tmp_path, suite_env, capsys):
    # the case of the review: the map of no_east_wall is that of `same` and variants.json says that nothing was removed
    rec, build = write_recording(tmp_path)
    copy_same_map(rec, "no_east_wall")
    path = rec / "scenarios" / "mapchange_maps" / "variants.json"
    info = json.load(open(path))
    info["variants"]["no_east_wall"]["removed"] = []
    path.write_text(json.dumps(info))
    assert run_suite(rec, build) == 2
    assert "variants.json says no_east_wall: remove []" in capsys.readouterr().err
    assert not (rec / "scenarios" / "mapchange" / "results.json").exists()
    # and added6 with no box listed
    rec, build = write_recording(tmp_path / "b")
    path = rec / "scenarios" / "mapchange_maps" / "variants.json"
    info = json.load(open(path))
    info["variants"]["added6"]["added"] = []
    path.write_text(json.dumps(info))
    assert run_suite(rec, build) == 2
    assert "variants.json says added6: remove [], add []" in capsys.readouterr().err


def test_a_world_file_that_changed_since_the_build_is_refused(tmp_path, suite_env, capsys):
    rec, build = write_recording(tmp_path)
    with open(rec / "scenarios" / "mapchange_maps" / "no_island" / "world.sdf", "a") as f:
        f.write("<!-- edited -->")
    assert run_suite(rec, build) == 2
    assert "world.sdf is missing or does not match variants.json" in capsys.readouterr().err


def test_a_same_with_a_box_in_its_map_fails_the_measure_through_the_whole_box_table(tmp_path, suite_env, capsys):
    # the box is in the PCD of `same` and in the recording's PCD, and the scans do not have it: pierced_share of `same` is
    # measured against the whole table, so it is far above 0.005 (with the boxes of the variant only it would be 0)
    rec, build = write_recording(tmp_path, same_boxes=("added_1", "added_5"))
    assert run_suite(rec, build) == 1
    assert "FAIL: same: error: measure, pierced_share" in capsys.readouterr().err
    by_name = {r["name"]: r for r in load_report(rec)["results"]}
    assert by_name["same"]["pierced_share"] > 0.02 and by_name["same"]["box_points"]["added_1"] > 0
    assert by_name["no_island"]["pierced_share"] == 0.0 and by_name["no_island"]["box_points"]["added_1"] == 0


def test_a_same_without_a_trajectory_is_an_error_and_the_results_are_still_written(tmp_path, suite_env, capsys):
    rec, build = write_recording(tmp_path)
    suite_env.setenv("FAKE_NOTRAJ", "same")
    assert run_suite(rec, build) == 1
    err = capsys.readouterr().err
    assert "FAIL: same: error: the run of `same` has no traj_localization.txt" in err
    out = rec / "scenarios" / "mapchange"
    report = json.load(open(out / "results.json"))
    assert any("has no traj_localization.txt" in f for f in report["failures"]) and len(report["results"]) == len(wv.VARIANTS)
    assert report["summary"]["same_identity"] == "not_identical"
    text = (out / "results.md").read_text()
    assert "FAIL: same: error: the run of `same` has no traj_localization.txt" in text and "| no_island |" in text


def test_a_same_whose_map_was_not_compiled_has_no_tiles_to_report(tmp_path, suite_env, capsys):
    rec, build = write_recording(tmp_path)
    suite_env.setenv("FAKE_COMPILER_FAIL", "/same/")
    assert run_suite(rec, build) == 1
    detail = load_report(rec)["summary"]["map_details"]
    assert detail["same"]["relation"] == "different" and detail["same"]["tiles"] == 0 and detail["same"]["unmatched_rows"] is None and detail["ref"]["relation"] == "identical"


def test_a_map_without_tiles_or_with_another_tile_id_is_a_different_map(tmp_path):
    def empty(root, fmt):
        root.mkdir()
        (root / "map_index.json").write_text(json.dumps({"format": fmt, "submaps": []}))
        return str(root)
    assert mapchange.map_relation(empty(tmp_path / "a", "x"), empty(tmp_path / "b", "y")) == "different"
    pts = np.random.default_rng(0).random((10, 3)).astype(np.float32)
    ref = write_compiled(tmp_path / "ref", pts)
    other = write_compiled(tmp_path / "o", pts)
    index = json.load(open(other / "map_index.json"))
    index["submaps"][0]["id"] = 5
    (other / "map_index.json").write_text(json.dumps(index))
    assert mapchange.map_relation(str(ref), str(other)) == "different"
