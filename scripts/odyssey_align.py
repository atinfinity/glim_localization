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
  compare   reference only: ATE of an estimate after its own SE(3) alignment to a GT (hides map frame error)

Exit codes: 0 ok, 1 failed, 2 bad arguments.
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


def prepare(args):
    os.makedirs(args.out, exist_ok=True)
    glim = read_tum(args.map_traj, "map trajectory")
    gt_m = read_tum(os.path.join(args.map_data, "traj_gt.txt"), "map run ground truth")
    gt_q = read_tum(os.path.join(args.query_data, "traj_gt.txt"), "query run ground truth")
    t_ecef_gtm, geo_m = read_geo(args.map_data)
    t_ecef_gtq, geo_q = read_geo(args.query_data)

    i, j = associate(glim[:, 0], gt_m[:, 0], args.max_time_diff)
    if len(i) < 10:
        raise AlignError(f"only {len(i)} map trajectory poses have a ground truth partner within {args.max_time_diff} s")
    glim_poses, gt_m_poses = to_matrices(glim[i]), to_matrices(gt_m[j])
    t_gtm_map = fit_rigid(glim_poses[:, 0:3, 3], gt_m_poses[:, 0:3, 3])
    map_trans, map_rot = errors(t_gtm_map, glim_poses, gt_m_poses)

    t_gtm_gtq = np.linalg.inv(t_ecef_gtm) @ t_ecef_gtq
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
        "map_fit": {"num_poses": int(len(i)), "trans_m": stats(map_trans), "rot_deg": stats(map_rot)},
        "reference": {
            "map_run": {k: geo_m[k] for k in GEO_REPORT_KEYS},
            "query_run": {k: geo_q[k] for k in GEO_REPORT_KEYS},
        },
        "query_to_map_route_distance_m": {"median": float(np.median(nearest)), "p90": float(np.percentile(nearest, 90))},
        "init_stamp": float(stamp),
        "init_pose": init_values,
        "init_vel": init_vel.tolist(),
    }
    with open(os.path.join(args.out, "alignment.json"), "w") as handle:
        json.dump(report, handle, indent=2)
        handle.write("\n")
    print(
        f"map fit: {len(i)} poses, GLIM map trajectory vs map run GT after a rigid fit: "
        f"rmse {report['map_fit']['trans_m']['rmse']:.3f} m, max {report['map_fit']['trans_m']['max']:.3f} m, "
        f"rotation rmse {report['map_fit']['rot_deg']['rmse']:.3f} deg"
    )
    print(f"query route to map route: median {report['query_to_map_route_distance_m']['median']:.2f} m")
    print("init pose: " + " ".join(f"{v:.6f}" for v in init_values))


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
        else:
            compare(args)
    except AlignError as error:
        sys.stderr.write(f"error: {error}\n")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
