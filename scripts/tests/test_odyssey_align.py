"""odyssey_align.py gate-m on synthetic runs: a map run, a query run along the same route 0.5 m to the side."""
import json
import os
import sys

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

sys.path.insert(0, os.path.dirname(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import odyssey_align  # noqa: E402
from test_odyssey_to_replay import frame_in_ecef, trajectory  # noqa: E402

MAP_T0, QUERY_T0 = 1000.0, 5000.0


def write_run(path, stamps, poses, t_ecef_gt):
    path.mkdir()
    (path / "traj_gt.txt").write_text("\n".join(odyssey_align.to_tum_rows(stamps, poses)) + "\n")
    geo = {"T_ecef_gt": t_ecef_gt.tolist(), "sequence": path.name, "gt_source": "navsatfix", "navsat_sigma_m_median": 0.01, "navsat_sigma_m_max": 0.02}
    (path / "geo.json").write_text(json.dumps(geo))


@pytest.fixture
def gate(tmp_path):
    poses = trajectory(150)  # 60 m, a pose every 0.4 m
    stamps = MAP_T0 + 0.1 * np.arange(150)
    t_ecef_m, t_ecef_q = frame_in_ecef(20.0, (0.0, 0.0, 0.0)), frame_in_ecef(35.0, (3.0, 2.0, 0.2))
    write_run(tmp_path / "map_data", stamps, poses, t_ecef_m)
    side = np.eye(4)
    side[1, 3] = 0.5  # in each pose's own frame: to the left
    write_run(tmp_path / "query_data", QUERY_T0 + 0.1 * np.arange(150), np.linalg.inv(t_ecef_q) @ t_ecef_m @ poses @ side, t_ecef_q)
    t_gtm_map = np.eye(4)
    t_gtm_map[0:3, 0:3] = Rotation.from_euler("xyz", [0.01, -0.02, 1.2]).as_matrix()
    t_gtm_map[0:3, 3] = [4.0, -7.0, 0.3]

    def run(off=None, keep=slice(None), query_to=None, route_dist="5"):
        """gate-m with map pose `off` moved 1.2 m to the side in the GT frame and only the map poses in `keep`."""
        est = poses.copy()
        if off is not None:
            est[off, 0:3, 3] += est[off, 0:3, 0:3] @ [0.0, 1.2, 0.0]
        traj = tmp_path / "traj_glim.txt"
        traj.write_text("\n".join(odyssey_align.to_tum_rows(stamps[keep] + 0.001, (np.linalg.inv(t_gtm_map) @ est)[keep])) + "\n")
        args = ["gate-m", "--map-data", str(tmp_path / "map_data"), "--map-traj", str(traj), "--query-data", str(tmp_path / "query_data"),
                "--query-from", "5000.05", "--route-dist", route_dist, "--limit", "1.0", "--out", str(tmp_path / "gate_m")]
        if query_to is not None:
            args += ["--query-to", str(query_to)]
        status = odyssey_align.main(args)
        rows = np.loadtxt(tmp_path / "gate_m" / "gate_m.csv", delimiter=",", skiprows=1, ndmin=2)
        return status, rows

    return run


def test_gate_m_passes_on_a_good_map(gate, capsys):
    status, rows = gate()
    lines = capsys.readouterr().out.splitlines()
    assert status == 0 and lines[-1] == "Gate M: passes", lines
    assert lines[-2].startswith("selected 150 of 150, max 0.000 m") and lines[-2].endswith("coverage ok")
    assert rows.shape == (150, 5) and rows[:, 4].all() and np.allclose(rows[1:, 3], 0.5, atol=0.01)  # pose 0 is before the window


def test_gate_m_fails_on_a_pose_off_on_the_route(gate, capsys):
    status, rows = gate(off=40, query_to=QUERY_T0 + 8.05)
    lines = capsys.readouterr().out.splitlines()
    assert status == 1 and lines[-1] == "Gate M: FAILS", lines
    assert "max 1.19" in lines[-2] and f"at stamp {MAP_T0 + 4.001:.6f}" in lines[-2] and lines[-2].endswith("coverage ok")
    assert rows[40, 1] > 1.15 and rows[40, 4] == 1 and rows[140, 4] == 0  # the window ends at query pose 80


def test_gate_m_ignores_a_pose_off_away_from_the_route(gate, capsys):
    status, rows = gate(off=140, query_to=QUERY_T0 + 8.05)
    lines = capsys.readouterr().out.splitlines()
    assert status == 0 and lines[-1] == "Gate M: passes", lines
    assert rows[140, 1] > 1.15 and rows[140, 3] > 10.0 and rows[140, 4] == 0
    assert 85 < rows[:, 4].sum() < 100 and lines[-2].startswith(f"selected {rows[:, 4].sum():.0f} of 150, max 0.0"), lines[-2]


def test_gate_m_fails_on_a_gap_in_the_map_trajectory(gate, capsys):
    status, rows = gate(keep=np.r_[0:60, 95:150])
    lines = capsys.readouterr().out.splitlines()
    assert status == 1 and lines[-1] == "Gate M: FAILS", lines
    assert len(rows) == 115 and rows[:, 4].all()
    assert "max 0.0" in lines[-2] and "coverage missing " in lines[-2] and int(lines[-2].split()[-1]) > 0


def test_gate_m_fails_with_no_pose_on_the_route(gate, capsys):
    status, rows = gate(route_dist="0.1")
    lines = capsys.readouterr().out.splitlines()
    assert status == 1 and lines[-2] == "selected 0 of 150, coverage missing 149" and lines[-1] == "Gate M: FAILS", lines
    assert not rows[:, 4].any()
