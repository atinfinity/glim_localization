"""make_synthetic_cloud.py: the same seed writes the same file, and the header matches the data."""
import importlib.util
import os

import numpy as np

SCRIPT = os.path.join(os.path.dirname(os.path.abspath(__file__)), os.pardir, "make_synthetic_cloud.py")
spec = importlib.util.spec_from_file_location("make_synthetic_cloud", SCRIPT)
cloud = importlib.util.module_from_spec(spec)
spec.loader.exec_module(cloud)


def write(path, *args):
    assert cloud.main([str(path), "--points", "2500", *args]) == 0
    return path.read_bytes()


def test_seed_and_layout(tmp_path, monkeypatch):
    monkeypatch.setattr(cloud, "BLOCK", 1000)  # Two full blocks and a part of one
    a = write(tmp_path / "a.pcd")
    assert a == write(tmp_path / "b.pcd")
    assert a != write(tmp_path / "c.pcd", "--seed", "1")
    header, data = a.split(b"DATA binary\n", 1)
    assert b"POINTS 2500\n" in header and b"FIELDS x y z\n" in header
    points = np.frombuffer(data, "<f4").reshape(2500, 3)
    assert np.abs(points[:, :2]).max() < 201 and np.abs(points[:, :2]).max() > 190
    assert np.count_nonzero(points[:, 2] > 0.2) > 300  # The walls


def test_existing_output_is_kept(tmp_path):
    (tmp_path / "a.pcd").write_bytes(b"x")
    assert cloud.main([str(tmp_path / "a.pcd"), "--points", "10"]) == 1
    assert (tmp_path / "a.pcd").read_bytes() == b"x"
