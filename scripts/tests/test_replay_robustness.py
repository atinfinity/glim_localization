"""Tests for scripts/replay_robustness.py: the scene option (object masks, scene detection, the generated input)."""
import argparse
import os
import stat
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import replay_robustness  # noqa: E402


def cloud(*xyz):
    points = np.zeros((len(xyz), 4), dtype=np.float32)
    points[:, :3] = np.array(xyz, dtype=np.float32)
    return points


# One point per kind: floor, +5 wall, -5 wall, -8 wall, branch, a cross wall of the symmetric corridor, two objects
FLOOR = (3.0, 1.0, 0.0)
WALL_POS = (3.0, 5.0, 1.5)
WALL_MINUS5 = (3.0, -5.0, 1.5)
WALL_MINUS8 = (3.0, -8.0, 1.5)
BRANCH = (20.0, -11.0, 1.0)
CROSS_WALL = (-17.0 + 2 * 5.3, 3.0, 1.0)
OBJECT_POS = (2.6, 2.5, 1.0)
OBJECT_NEG = (2.6, -3.5, 1.0)
POINTS = cloud(FLOOR, WALL_POS, WALL_MINUS5, WALL_MINUS8, BRANCH, CROSS_WALL, OBJECT_POS, OBJECT_NEG)


def test_object_mask_symmetric():
    mask = replay_robustness.object_mask(POINTS, "symmetric")
    # The -8 wall and the branch are outside the symmetric corridor's walls, so not objects either
    assert mask.tolist() == [False, False, False, False, False, False, True, True]
    assert replay_robustness.object_mask(POINTS).tolist() == mask.tolist()  # The default is the symmetric scene


def test_object_mask_asymmetric():
    mask = replay_robustness.object_mask(POINTS, "asymmetric")
    # y = -5 is inside the asymmetric scene (a box face there is an object), and there are no cross walls
    assert mask.tolist() == [False, False, True, False, False, True, True, True]


def test_detect_scene():
    assert replay_robustness.detect_scene(cloud(FLOOR, WALL_POS, WALL_MINUS5)) == "symmetric"
    assert replay_robustness.detect_scene(cloud(FLOOR, WALL_POS, WALL_MINUS8)) == "asymmetric"
    assert replay_robustness.detect_scene(cloud(FLOOR, (0.0, -6.4, 1.0))) == "symmetric"


def test_change_map_describes_the_scene_objects():
    _, symmetric = replay_robustness.change_map(POINTS, "objects_removed")
    kept, asymmetric = replay_robustness.change_map(POINTS, "objects_removed", scene="asymmetric")
    assert symmetric.startswith("pillars and low boxes removed (2 of 8")
    assert asymmetric.startswith("boxes removed (4 of 8")
    assert len(kept) == 4


def test_report_title():
    assert replay_robustness.report_title("quick", "symmetric") == "# Replay robustness (quick)"
    assert replay_robustness.report_title("full", "symmetric") == "# Replay robustness (full)"
    assert replay_robustness.report_title("full", "asymmetric") == "# Replay robustness (full, asymmetric scene)"


def test_quick_suite_rejects_asymmetric(capsys):
    with pytest.raises(SystemExit) as error:
        replay_robustness.main(["--scene", "asymmetric"])
    assert error.value.code == 2
    assert "symmetric scene" in capsys.readouterr().err
    with pytest.raises(SystemExit):
        replay_robustness.main(["--scene", "other", "--suite", "full"])


def executable(path, text):
    path.write_text(text)
    path.chmod(path.stat().st_mode | stat.S_IXUSR)


@pytest.fixture
def build(tmp_path):
    """A build directory whose synthetic_replay_dataset logs its arguments and writes the map of the scene it got."""
    root = tmp_path / "build"
    (root / "tools").mkdir(parents=True)
    (root / "test").mkdir()
    for tool in ("glim_localization_replay", "map_compiler"):
        executable(root / "tools" / tool, "#!/bin/sh\nexit 0\n")
    for scene, points in (("symmetric", cloud(FLOOR, WALL_MINUS5)), ("asymmetric", cloud(FLOOR, WALL_MINUS8, BRANCH))):
        replay_robustness.write_pcd(str(tmp_path / f"{scene}.pcd"), points)
    executable(
        root / "test" / "synthetic_replay_dataset",
        f"""#!/bin/sh
echo "$@" >> '{tmp_path}/generator.log'
[ "$1" = --scene ] || exit 3
mkdir -p "$3/data" "$3/map"
touch "$3/data/meta.json" "$3/data/traj_gt.txt"
cp '{tmp_path}'/"$2".pcd "$3/map.pcd"
""",
    )
    return root


def args_for(tmp_path, build, scene, input_dir=None):
    return argparse.Namespace(
        out=str(tmp_path / "out"), build_dir=str(build), scene=scene, input=input_dir, duration=12.0, suite="full",
        search_max_translation=0.0, settle=3.0, max_trans=0.1, max_rot_deg=1.0, keep_runs=False, timeout=120.0,
    )


@pytest.mark.parametrize("scene, input_name", (("symmetric", "input"), ("asymmetric", "input_asymmetric")))
def test_prepare_generates_the_scene(tmp_path, build, scene, input_name):
    ctx = replay_robustness.prepare(args_for(tmp_path, build, scene))
    synthetic = tmp_path / "out" / input_name
    assert ctx["scene"] == scene
    assert ctx["data"] == str(synthetic / "data")
    assert ctx["map_pcd"] == str(synthetic / "map.pcd")
    assert (tmp_path / "generator.log").read_text().split() == ["--scene", scene, str(synthetic), "12.0"]
    # A second run reuses the input
    replay_robustness.prepare(args_for(tmp_path, build, scene))
    assert len((tmp_path / "generator.log").read_text().splitlines()) == 1


def test_prepare_rejects_an_input_of_the_other_scene(tmp_path, build):
    replay_robustness.prepare(args_for(tmp_path, build, "symmetric"))
    symmetric_input = str(tmp_path / "out" / "input")
    with pytest.raises(RuntimeError, match="holds the symmetric scene"):
        replay_robustness.prepare(args_for(tmp_path, build, "asymmetric", input_dir=symmetric_input))
    # Through main: a setup error, exit 2
    code = replay_robustness.main(
        ["--suite", "full", "--scene", "asymmetric", "--build-dir", str(build), "--out", str(tmp_path / "out"), "--input", symmetric_input]
    )
    assert code == 2
