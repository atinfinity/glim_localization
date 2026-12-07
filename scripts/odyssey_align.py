#!/usr/bin/env python3
"""Tie a GLIM map built from one Odyssey run to the ground truth of another run of the same route.

The ground truth of each run is in its own ENU frame (at its first reference fix), so the query run's ground truth
cannot be compared with a localization in the map frame directly. This tool composes

  T_map_gtq = inv(T_gtm_map) * inv(T_ecef_gtm) * T_ecef_gtq

  T_gtm_map            the GLIM map frame in the map run's GT frame: a rigid fit (no scale) of the map run's GLIM
                       trajectory (traj_glim.txt of glim_localization_mapper) to that run's ground truth
  T_ecef_gtm, _gtq     each run's GT frame in Earth-centered coordinates, from geo.json of odyssey_to_replay.py

The query run itself is never aligned to its estimate, so an error of the map frame stays visible in the evaluation.

  prepare   writes <out>/traj_gt_map.txt (the query GT in the map frame, TUM, T_map_imu), <out>/init_pose.txt
            (x y z qx qy qz qw at --init-stamp, or at the first query GT pose), <out>/init_vel.txt (world-frame
            velocity there, from the GT) and <out>/alignment.json
  gate-m    gate M: the same fit as prepare; per map pose the residual against its GT and the horizontal distance of
            that GT to the query GT path in [--query-from, --query-to]. Passes if every pose within --route-dist has a
            residual <= --limit and every query pose there has such a map pose within --route-dist; <out>/gate_m.csv
            With --fit-from/--fit-to the selected poses are instead the map poses on that window (see below)

  --fit-from/--fit-to (prepare, gate-m; map run stamps [s], both ends inclusive, default all poses): the rigid fit
  uses only the map poses in the window, and that one fit places the ground truth of every run. For gate-m the poses
  in the window all need a residual <= --limit, and every query pose in [--query-from, --query-to] needs one of them
  within --route-dist. Without a window both behave as before, bit for bit. Use it where the mapper drifts over the
  whole run (no loop closure) but the route used for localization is a stretch of it.
  compare   reference only: ATE of an estimate after its own SE(3) alignment to a GT (hides map frame error)

Exit codes: 0 ok, 1 failed (also gate M), 2 bad arguments.
"""
import argparse
import json
import os
import sys

import numpy as np
from scipy.spatial.transform import Rotation, Slerp


GEO_REPORT_KEYS = ("sequence", "gt_source", "navsat_sigma_m_median", "navsat_sigma_m_max")


class AlignError(Exception):
    pass


def read_tum(path, label):
    if not os.path.isfile(path):
        raise AlignError(f"{label} not found: {path}")
    try:
        data = np.loadtxt(path, dtype=np.float64, ndmin=2, comments="#")
    except ValueError as error:
        raise AlignError(f"cannot parse {label} {path}: {error}") from error
    if data.size == 0 or data.shape[1] != 8:
        raise AlignError(f"{label} is empty or not TUM (8 columns): {path}")
    if not np.isfinite(data).all():
        raise AlignError(f"{label} has non-finite values: {path}")
    if np.any(np.diff(data[:, 0]) <= 0):
        raise AlignError(f"{label} stamps are not strictly increasing: {path}")
    return data


def to_matrices(tum):
    poses = np.tile(np.eye(4), (len(tum), 1, 1))
    poses[:, 0:3, 0:3] = Rotation.from_quat(tum[:, 4:8]).as_matrix()
    poses[:, 0:3, 3] = tum[:, 1:4]
    return poses


def to_tum_rows(stamps, poses):
    quats = Rotation.from_matrix(poses[:, 0:3, 0:3]).as_quat()
    return [f"{s:.9f} " + " ".join(f"{v:.17g}" for v in (*p[0:3, 3], *q)) for s, p, q in zip(stamps, poses, quats)]


def associate(stamps_a, stamps_b, max_diff):
    """Index pairs (i, j) of the nearest stamps within max_diff [s]."""
    j = np.clip(np.searchsorted(stamps_b, stamps_a), 1, len(stamps_b) - 1)
    left_closer = np.abs(stamps_a - stamps_b[j - 1]) <= np.abs(stamps_b[j] - stamps_a)
    j = np.where(left_closer, j - 1, j)
    ok = np.abs(stamps_b[j] - stamps_a) <= max_diff
    return np.nonzero(ok)[0], j[ok]


def fit_rigid(source, target):
    """T (4x4) minimizing |R source + t - target|^2, no scale."""
    mu_s, mu_t = source.mean(axis=0), target.mean(axis=0)
    cov = (target - mu_t).T @ (source - mu_s) / len(source)
    u, _, vt = np.linalg.svd(cov)
    sign = np.eye(3)
    sign[2, 2] = np.sign(np.linalg.det(u @ vt)) or 1.0
    transform = np.eye(4)
    transform[0:3, 0:3] = u @ sign @ vt
    transform[0:3, 3] = mu_t - transform[0:3, 0:3] @ mu_s
    return transform


def errors(transform, est, gt):
    """Translation [m] and rotation [deg] errors of transform * est against gt (both N x 4 x 4)."""
    moved = transform @ est
    trans = np.linalg.norm(moved[:, 0:3, 3] - gt[:, 0:3, 3], axis=1)
    rel = np.transpose(gt[:, 0:3, 0:3], (0, 2, 1)) @ moved[:, 0:3, 0:3]
    rot = np.degrees(Rotation.from_matrix(rel).magnitude())
    return trans, rot


def stats(values):
    return {"rmse": float(np.sqrt(np.mean(values**2))), "mean": float(values.mean()), "median": float(np.median(values)), "max": float(values.max())}


def pose_at(stamps, poses, stamp):
    """Pose at stamp, interpolated (linear translation, slerp rotation) between the neighbors."""
    if stamp < stamps[0] or stamp > stamps[-1]:
        raise AlignError(f"stamp {stamp:.9f} is outside the ground truth [{stamps[0]:.9f}, {stamps[-1]:.9f}]")
    k = int(np.clip(np.searchsorted(stamps, stamp), 1, len(stamps) - 1))
    a, b = stamps[k - 1], stamps[k]
    w = 0.0 if b == a else (stamp - a) / (b - a)
    pose = np.eye(4)
    pose[0:3, 3] = (1 - w) * poses[k - 1, 0:3, 3] + w * poses[k, 0:3, 3]
    pose[0:3, 0:3] = Slerp([0.0, 1.0], Rotation.from_matrix(poses[k - 1 : k + 1, 0:3, 0:3]))([w]).as_matrix()[0]
    return pose


def read_geo(data_dir):
    path = os.path.join(data_dir, "geo.json")
    if not os.path.isfile(path):
        raise AlignError(f"geo.json not found in {data_dir} (convert with odyssey_to_replay.py)")
    try:
        with open(path) as handle:
            geo = json.load(handle)
    except ValueError as error:
        raise AlignError(f"cannot parse {path}: {error}") from error
    missing = [key for key in ("T_ecef_gt", *GEO_REPORT_KEYS) if not isinstance(geo, dict) or key not in geo]
    if missing:
        raise AlignError(f"{path} has no {', '.join(missing)} (convert again with odyssey_to_replay.py)")
    try:
        transform = np.array(geo["T_ecef_gt"], dtype=np.float64)
    except (TypeError, ValueError) as error:
        raise AlignError(f"bad T_ecef_gt in {path}: {error}") from error
    if transform.shape != (4, 4) or not np.isfinite(transform).all():
        raise AlignError(f"bad T_ecef_gt in {path}")
    return transform, geo


def fit_map(args):
    """Both runs' inputs, the map trajectory paired with the map run's GT and the rigid fit over all pairs."""
    glim = read_tum(args.map_traj, "map trajectory")
    gt_m = read_tum(os.path.join(args.map_data, "traj_gt.txt"), "map run ground truth")
    gt_q = read_tum(os.path.join(args.query_data, "traj_gt.txt"), "query run ground truth")
    t_ecef_gtm, geo_m = read_geo(args.map_data)
    t_ecef_gtq, geo_q = read_geo(args.query_data)

    i, j = associate(glim[:, 0], gt_m[:, 0], args.max_time_diff)
    if len(i) < 10:
        raise AlignError(f"only {len(i)} map trajectory poses have a ground truth partner within {args.max_time_diff} s")
    glim_poses, gt_m_poses = to_matrices(glim[i]), to_matrices(gt_m[j])
    fit = (glim[i, 0] >= args.fit_from) & (glim[i, 0] <= args.fit_to)
    if fit.sum() < 10:
        raise AlignError(f"only {int(fit.sum())} map trajectory poses with a ground truth partner in the fit window [{args.fit_from}, {args.fit_to}]")
    t_gtm_map = fit_rigid(glim_poses[fit, 0:3, 3], gt_m_poses[fit, 0:3, 3])
    t_gtm_gtq = np.linalg.inv(t_ecef_gtm) @ t_ecef_gtq
    return glim, gt_m, gt_q, geo_m, geo_q, i, glim_poses, gt_m_poses, t_gtm_map, t_gtm_gtq, fit


def prepare(args):
    os.makedirs(args.out, exist_ok=True)
    glim, gt_m, gt_q, geo_m, geo_q, i, glim_poses, gt_m_poses, t_gtm_map, t_gtm_gtq, fit = fit_map(args)
    map_trans, map_rot = errors(t_gtm_map, glim_poses[fit], gt_m_poses[fit])

    t_map_gtq = np.linalg.inv(t_gtm_map) @ t_gtm_gtq
    gt_q_poses = to_matrices(gt_q)
    gt_q_map = t_map_gtq @ gt_q_poses
    with open(os.path.join(args.out, "traj_gt_map.txt"), "w") as handle:
        handle.write("\n".join(to_tum_rows(gt_q[:, 0], gt_q_map)) + "\n")

    stamp = gt_q[0, 0] if args.init_stamp is None else args.init_stamp
    init = pose_at(gt_q[:, 0], gt_q_map, stamp)
    if any(args.init_perturb):
        dx, dy, dyaw = args.init_perturb
        init[0:3, 0:3] = Rotation.from_euler("z", dyaw, degrees=True).as_matrix() @ init[0:3, 0:3]
        init[0:2, 3] += (dx, dy)
    init_values = [*init[0:3, 3], *Rotation.from_matrix(init[0:3, 0:3]).as_quat()]
    with open(os.path.join(args.out, "init_pose.txt"), "w") as handle:
        handle.write(" ".join(f"{v:.17g}" for v in init_values) + "\n")
    # World-frame velocity at the stamp, from the GT positions 0.1 s before and after (clamped to the GT span)
    before = pose_at(gt_q[:, 0], gt_q_map, max(gt_q[0, 0], stamp - 0.1))
    after = pose_at(gt_q[:, 0], gt_q_map, min(gt_q[-1, 0], stamp + 0.1))
    span = min(gt_q[-1, 0], stamp + 0.1) - max(gt_q[0, 0], stamp - 0.1)
    init_vel = (after[0:3, 3] - before[0:3, 3]) / span if span > 0 else np.zeros(3)
    with open(os.path.join(args.out, "init_vel.txt"), "w") as handle:
        handle.write(" ".join(f"{v:.17g}" for v in init_vel) + "\n")

    # How far apart the two runs are, as a sanity check: the closest query GT position to each map GT position
    gt_m_all = to_matrices(gt_m)
    q_in_gtm = (t_gtm_gtq @ gt_q_poses)[:, 0:3, 3]
    step = max(1, len(q_in_gtm) // 2000)
    nearest = np.min(np.linalg.norm(gt_m_all[::step, None, 0:3, 3] - q_in_gtm[None, ::step], axis=2), axis=1)
    report = {
        "T_gtm_map": t_gtm_map.tolist(),
        "T_gtm_gtq": t_gtm_gtq.tolist(),
        "T_map_gtq": t_map_gtq.tolist(),
        "map_fit": {"num_poses": int(fit.sum()), "trans_m": stats(map_trans), "rot_deg": stats(map_rot)},
        "reference": {
            "map_run": {k: geo_m[k] for k in GEO_REPORT_KEYS},
            "query_run": {k: geo_q[k] for k in GEO_REPORT_KEYS},
        },
        "query_to_map_route_distance_m": {"median": float(np.median(nearest)), "p90": float(np.percentile(nearest, 90))},
        "init_stamp": float(stamp),
        "init_pose": init_values,
        "init_vel": init_vel.tolist(),
    }
    if np.isfinite([args.fit_from, args.fit_to]).any():  # only with a window, so the default report stays as it was
        bound = lambda v: float(v) if np.isfinite(v) else None  # noqa: E731
        report["map_fit"]["window"] = {"fit_from": bound(args.fit_from), "fit_to": bound(args.fit_to), "num_pairs": int(len(i))}
    with open(os.path.join(args.out, "alignment.json"), "w") as handle:
        json.dump(report, handle, indent=2)
        handle.write("\n")
    print(
        f"map fit: {int(fit.sum())} poses, GLIM map trajectory vs map run GT after a rigid fit: "
        f"rmse {report['map_fit']['trans_m']['rmse']:.3f} m, max {report['map_fit']['trans_m']['max']:.3f} m, "
        f"rotation rmse {report['map_fit']['rot_deg']['rmse']:.3f} deg"
    )
    print(f"query route to map route: median {report['query_to_map_route_distance_m']['median']:.2f} m")
    print("init pose: " + " ".join(f"{v:.6f}" for v in init_values))


def polyline_distance(points, line, chunk=512):
    """Distance of each point (N x 2) to the polyline through line (M x 2), at full resolution."""
    a, d = line[:-1], np.diff(line, axis=0)
    if len(line) == 1:
        a, d = line, np.zeros((1, 2))
    length2 = np.maximum((d**2).sum(axis=1), 1e-18)
    out = np.empty(len(points))
    for k in range(0, len(points), chunk):
        rel = points[k : k + chunk, None] - a[None]
        t = np.clip((rel * d[None]).sum(axis=2) / length2, 0.0, 1.0)
        out[k : k + chunk] = np.linalg.norm(rel - t[..., None] * d[None], axis=2).min(axis=1)
    return out


def gate_m(args):
    """Gate M of the Odyssey tunnel rule: every map pose on the query route is within --limit of its GT after the fit."""
    os.makedirs(args.out, exist_ok=True)
    glim, _, gt_q, _, _, i, glim_poses, gt_m_poses, t_gtm_map, t_gtm_gtq, fit = fit_map(args)
    residual, rot = errors(t_gtm_map, glim_poses, gt_m_poses)
    window = (gt_q[:, 0] >= args.query_from) & (gt_q[:, 0] <= args.query_to)
    if not window.any():
        raise AlignError(f"no query GT pose in [{args.query_from}, {args.query_to}]")
    query = (t_gtm_gtq @ to_matrices(gt_q[window]))[:, 0:2, 3]  # horizontal, in the map run's GT frame (ENU)
    ref = gt_m_poses[:, 0:2, 3]
    route = polyline_distance(ref, query)
    windowed = bool(np.isfinite([args.fit_from, args.fit_to]).any())
    selected = fit if windowed else route <= args.route_dist  # a window: every map pose on it, wherever the query route is
    missing = sum(not selected.any() or np.linalg.norm(ref[selected] - q, axis=1).min() > args.route_dist for q in query)
    stamps = glim[i, 0]
    with open(os.path.join(args.out, "gate_m.csv"), "w") as handle:
        handle.write("stamp,residual_m,rot_deg,route_dist_m,selected\n")
        for row in zip(stamps, residual, rot, route, selected):
            handle.write(f"{row[0]:.9f},{row[1]:.4f},{row[2]:.4f},{row[3]:.3f},{int(row[4])}\n")
    coverage = "ok" if missing == 0 else f"missing {missing}"
    if selected.any():
        res = residual[selected]
        k = int(np.argmax(res))
        print(
            f"selected {selected.sum()} of {len(selected)}, max {res[k]:.3f} m at stamp {stamps[selected][k]:.6f}, "
            f"median {np.median(res):.3f} m, p95 {np.percentile(res, 95):.3f} m, coverage {coverage}"
        )
    else:
        print(f"selected 0 of {len(selected)}, coverage {coverage}")
    passes = bool(selected.any()) and residual[selected].max() <= args.limit and missing == 0
    print(f"Gate M: {'passes' if passes else 'FAILS'}")
    return passes


def compare(args):
    est = read_tum(args.est, "estimate")
    gt = read_tum(args.gt, "ground truth")
    i, j = associate(est[:, 0], gt[:, 0], args.max_time_diff)
    if args.settle > 0:
        keep = est[i, 0] >= est[0, 0] + args.settle
        i, j = i[keep], j[keep]
    if len(i) < 10:
        raise AlignError(f"only {len(i)} matched poses")
    est_poses, gt_poses = to_matrices(est[i]), to_matrices(gt[j])
    transform = fit_rigid(est_poses[:, 0:3, 3], gt_poses[:, 0:3, 3])
    trans, rot = errors(transform, est_poses, gt_poses)
    report = {"num_poses": int(len(i)), "trans_m": stats(trans), "rot_deg": stats(rot), "T_gt_est": transform.tolist()}
    correction = np.linalg.norm(transform[0:3, 3])
    angle = float(np.degrees(Rotation.from_matrix(transform[0:3, 0:3]).magnitude()))
    report["alignment_size"] = {"trans_m": float(correction), "rot_deg": angle}
    if args.out:
        with open(args.out, "w") as handle:
            json.dump(report, handle, indent=2)
            handle.write("\n")
    print(
        f"SE(3)-aligned ATE (reference only): rmse {report['trans_m']['rmse']:.3f} m, max {report['trans_m']['max']:.3f} m, "
        f"rotation rmse {report['rot_deg']['rmse']:.3f} deg; the alignment moved by {correction:.3f} m and {angle:.3f} deg"
    )


def add_fit_window(p):
    p.add_argument("--fit-from", type=float, default=-np.inf, help="first map run stamp [s] of the rigid fit window (default: the start)")
    p.add_argument("--fit-to", type=float, default=np.inf, help="last map run stamp [s] of the rigid fit window (default: the end)")


def parse_args(argv):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="command", required=True)
    p = sub.add_parser("prepare", help="query GT in the map frame and the initial pose")
    p.add_argument("--map-data", required=True, help="replay dataset of the map run (traj_gt.txt, geo.json)")
    p.add_argument("--map-traj", required=True, help="GLIM trajectory of the map run in the map frame (TUM)")
    p.add_argument("--query-data", required=True, help="replay dataset of the query run (traj_gt.txt, geo.json)")
    p.add_argument("--out", required=True, help="output directory")
    p.add_argument("--init-stamp", type=float, help="stamp [s] of the initial pose (default: the first query GT pose)")
    p.add_argument("--max-time-diff", type=float, default=0.01, help="pairing tolerance [s] (default 0.01)")
    p.add_argument("--init-perturb", type=float, nargs=3, default=[0.0, 0.0, 0.0], metavar=("DX", "DY", "DYAW_DEG"), help="error added to the initial pose, in the map frame: translation [m] and yaw [deg] about the map z axis (default 0 0 0)")
    add_fit_window(p)
    g = sub.add_parser("gate-m", help="per-pose map trajectory error on the query route (exit 1 if it fails)")
    g.add_argument("--map-data", required=True, help="replay dataset of the map run (traj_gt.txt, geo.json)")
    g.add_argument("--map-traj", required=True, help="GLIM trajectory of the map run in the map frame (TUM)")
    g.add_argument("--query-data", required=True, help="replay dataset of the query run (traj_gt.txt, geo.json)")
    g.add_argument("--query-from", type=float, required=True, help="first query GT stamp of the route [s]")
    g.add_argument("--query-to", type=float, default=np.inf, help="last query GT stamp of the route [s] (default: the end)")
    g.add_argument("--route-dist", type=float, default=5.0, help="horizontal distance to the query route [m] (default 5)")
    g.add_argument("--limit", type=float, default=1.0, help="largest residual on the route [m] (default 1.0)")
    g.add_argument("--out", required=True, help="output directory (gate_m.csv)")
    g.add_argument("--max-time-diff", type=float, default=0.01, help="pairing tolerance [s] (default 0.01)")
    add_fit_window(g)
    c = sub.add_parser("compare", help="ATE after SE(3) alignment, for reference")
    c.add_argument("--est", required=True)
    c.add_argument("--gt", required=True)
    c.add_argument("--out", help="write the report as JSON")
    c.add_argument("--settle", type=float, default=0.0, help="skip poses this long after the first estimate [s]")
    c.add_argument("--max-time-diff", type=float, default=0.01)
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(sys.argv[1:] if argv is None else argv)
    try:
        if args.command == "prepare":
            prepare(args)
        elif args.command == "gate-m":
            return 0 if gate_m(args) else 1
        else:
            compare(args)
    except AlignError as error:
        sys.stderr.write(f"error: {error}\n")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
