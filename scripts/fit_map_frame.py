#!/usr/bin/env python3
"""The frame of a map that GLIM built, against the ground truth of the recording it was built from (issue 147).

  fit_map_frame.py --est <traj_glim.txt> --gt <traj_gt.txt> --out <map_frame.json> [--apply <tum in> <tum out>]
  fit_map_frame.py --frame <map_frame.json> --apply <tum in> <tum out>

GLIM's map frame starts at its first pose, not at the world frame of the simulation. The fit is the rigid transform
T_map_world (rotation and translation, no scale) that takes the world positions of the ground truth to the positions
of the mapper's own trajectory, over every pose that has both (the stamps match within --tolerance). It uses the mapping
recording only. map_frame.json holds the transform, its residuals (the error of the mapper's trajectory against the
ground truth, not of every map point), the tilt (the angle between the z axes) and the yaw of the transform, the
transform of the first matched pose alone beside it, and the SHA-256 of both inputs. The exit code is 1 when a gate
fails (--max-rmse, --max-max, --min-t, or a mapper pose without a ground-truth partner); the file is written either way. --apply writes a TUM trajectory in the map
frame, T_map_imu = T_map_world * T_world_imu (position and orientation, 9 decimals), for the ground truth of a
recording that is localized on that map.
"""
import argparse
import hashlib
import json
import math
import os
import sys

import numpy as np


def read_tum(path):
    """(header lines, rows of (stamp text, [x y z qx qy qz qw])) of a TUM file; a malformed row is an error."""
    header, rows = [], []
    with open(path) as handle:
        for number, line in enumerate(handle, 1):
            text = line.strip()
            if not text:
                continue
            if text.startswith("#"):
                header.append(line.rstrip("\n"))
                continue
            fields = text.split()
            if len(fields) != 8:
                raise ValueError(f"{path}:{number}: {len(fields)} fields instead of 8")
            values = [float(v) for v in fields[1:]]
            stamp = float(fields[0])
            if not all(math.isfinite(v) for v in values + [stamp]):
                raise ValueError(f"{path}:{number}: a value is not finite")
            if abs(math.sqrt(sum(v * v for v in values[3:])) - 1.0) > 1e-3:
                raise ValueError(f"{path}:{number}: the quaternion is not a unit quaternion")
            rows.append((fields[0], values))
    if not rows:
        raise ValueError(f"{path}: no poses")
    return header, rows


def sha256(path):
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for block in iter(lambda: handle.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def quat_to_matrix(q):
    x, y, z, w = (float(v) / np.linalg.norm(q) for v in q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def matrix_to_quat(r):
    """(x, y, z, w) with w >= 0."""
    trace = np.trace(r)
    if trace > 0:
        s = 2.0 * math.sqrt(trace + 1.0)
        q = [(r[2, 1] - r[1, 2]) / s, (r[0, 2] - r[2, 0]) / s, (r[1, 0] - r[0, 1]) / s, 0.25 * s]
    elif r[0, 0] >= r[1, 1] and r[0, 0] >= r[2, 2]:
        s = 2.0 * math.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2])
        q = [0.25 * s, (r[0, 1] + r[1, 0]) / s, (r[0, 2] + r[2, 0]) / s, (r[2, 1] - r[1, 2]) / s]
    elif r[1, 1] >= r[2, 2]:
        s = 2.0 * math.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2])
        q = [(r[0, 1] + r[1, 0]) / s, 0.25 * s, (r[1, 2] + r[2, 1]) / s, (r[0, 2] - r[2, 0]) / s]
    else:
        s = 2.0 * math.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1])
        q = [(r[0, 2] + r[2, 0]) / s, (r[1, 2] + r[2, 1]) / s, 0.25 * s, (r[1, 0] - r[0, 1]) / s]
    q = np.array(q) / np.linalg.norm(q)
    return q if q[3] >= 0 else -q


def rotation_angle(r):
    return math.acos(max(-1.0, min(1.0, (np.trace(r) - 1.0) / 2.0)))


def match(est, gt, tolerance):
    """Index pairs (est, gt) with the nearest ground-truth stamp within the tolerance."""
    gt_t = np.array([float(row[0]) for row in gt])
    order = np.argsort(gt_t)
    sorted_t = gt_t[order]
    pairs = []
    for i, (stamp, _) in enumerate(est):
        t = float(stamp)
        k = int(np.searchsorted(sorted_t, t))
        best = min((c for c in (k - 1, k) if 0 <= c < len(sorted_t)), key=lambda c: abs(sorted_t[c] - t))
        if abs(sorted_t[best] - t) <= tolerance:
            pairs.append((i, int(order[best])))
    return pairs


def kabsch(src, dst):
    """R, t with dst ~ R src + t (least squares, a proper rotation, no scale)."""
    cs, cd = src.mean(axis=0), dst.mean(axis=0)
    u, _, vt = np.linalg.svd((src - cs).T @ (dst - cd))
    d = np.sign(np.linalg.det(vt.T @ u.T))
    r = vt.T @ np.diag([1.0, 1.0, d]) @ u.T
    return r, cd - r @ cs


def fit(est, gt, tolerance):
    pairs = match(est, gt, tolerance)
    if len(pairs) < 3:
        raise ValueError(f"only {len(pairs)} poses match within {tolerance} s")
    p_map = np.array([est[i][1][:3] for i, _ in pairs])
    p_world = np.array([gt[j][1][:3] for _, j in pairs])
    r, t = kabsch(p_world, p_map)
    err = p_map - (p_world @ r.T + t)
    norms = np.linalg.norm(err, axis=1)
    rot = [rotation_angle((r @ quat_to_matrix(gt[j][1][3:])).T @ quat_to_matrix(est[i][1][3:])) for i, j in pairs]
    i0, j0 = pairs[0]
    r0 = quat_to_matrix(est[i0][1][3:]) @ quat_to_matrix(gt[j0][1][3:]).T
    t0 = np.array(est[i0][1][:3]) - r0 @ np.array(gt[j0][1][:3])
    def entry(rm, tv):
        return {"translation": [float(v) for v in tv], "quaternion_xyzw": [float(v) for v in matrix_to_quat(rm)]}
    return {
        "T_map_world": entry(r, t),
        "T_map_world_first_pose": entry(r0, t0),
        "matched": len(pairs), "est_poses": len(est), "gt_poses": len(gt),
        "translation_norm_m": float(np.linalg.norm(t)),
        "tilt_deg": math.degrees(math.acos(max(-1.0, min(1.0, r[2, 2])))),
        "yaw_deg": math.degrees(math.atan2(r[1, 0], r[0, 0])),
        "residual": {"translation_rmse_m": float(math.sqrt(np.mean(norms ** 2))), "translation_max_m": float(norms.max()),
                     "rotation_max_deg": math.degrees(max(rot))},
    }


def apply_transform(frame, rows):
    """T_map_imu = T_map_world * T_world_imu for every row; the stamps stay as written."""
    q = frame["T_map_world"]["quaternion_xyzw"]
    t = np.array(frame["T_map_world"]["translation"])
    r = quat_to_matrix(q)
    out = []
    for stamp, v in rows:
        position = r @ np.array(v[:3]) + t
        orientation = matrix_to_quat(r @ quat_to_matrix(v[3:]))
        out.append(f"{stamp} " + " ".join(f"{x:.9f}" for x in list(position) + list(orientation)))
    return out


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--est", help="the mapper's trajectory (TUM, traj_glim.txt)")
    parser.add_argument("--gt", help="the ground truth of the same recording (TUM, T_world_imu)")
    parser.add_argument("--out", help="map_frame.json to write (with --est and --gt)")
    parser.add_argument("--frame", help="a map_frame.json to apply (without --est)")
    parser.add_argument("--apply", nargs=2, metavar=("TUM_IN", "TUM_OUT"), help="write TUM_IN in the map frame")
    parser.add_argument("--tolerance", type=float, default=0.005, help="largest stamp difference of a pair [s] (default 0.005)")
    parser.add_argument("--max-rmse", type=float, default=0.03, help="gate: translation rmse of the fit [m] (default 0.03)")
    parser.add_argument("--max-max", type=float, default=0.10, help="gate: largest translation residual [m] (default 0.10)")
    parser.add_argument("--min-t", type=float, default=1.0, help="gate: norm of the translation [m] (default 1.0)")
    args = parser.parse_args(argv)
    fitting = args.est is not None or args.gt is not None or args.out is not None
    if fitting == (args.frame is not None):
        parser.error("give --est, --gt and --out, or --frame (not both)")
    if fitting and not (args.est and args.gt and args.out):
        parser.error("--est, --gt and --out go together")
    if args.frame and not args.apply:
        parser.error("--frame needs --apply")
    if not args.tolerance > 0 or not all(v > 0 for v in (args.max_rmse, args.max_max, args.min_t)):
        parser.error("the tolerance and the gates must be positive")
    status = 0
    try:
        if fitting:
            _, est = read_tum(args.est)
            _, gt = read_tum(args.gt)
            frame = fit(est, gt, args.tolerance)
            res = frame["residual"]
            failed = [name for name, bad in (
                ("translation rmse", res["translation_rmse_m"] > args.max_rmse),
                ("translation max", res["translation_max_m"] > args.max_max),
                ("translation norm", frame["translation_norm_m"] < args.min_t),
                ("unmatched poses", frame["matched"] < frame["est_poses"])) if bad]
            frame.update({
                "gate": {"max_rmse_m": args.max_rmse, "max_max_m": args.max_max, "min_translation_m": args.min_t,
                         "tolerance_s": args.tolerance, "matched": frame["matched"], "est_poses": frame["est_poses"],
                         "all_est_matched": frame["matched"] == frame["est_poses"], "passed": not failed, "failed": failed},
                "inputs": {"est_sha256": sha256(args.est), "gt_sha256": sha256(args.gt)},
                "note": "the residuals are the error of the mapper's trajectory against the ground truth, not of every map point"})
            if os.path.exists(args.out):
                raise ValueError(f"{args.out} exists")
            with open(args.out, "w") as handle:
                json.dump(frame, handle, indent=2)
                handle.write("\n")
            print("map frame: matched {} of {} poses; |t| {:.3f} m, tilt {:.3f} deg, yaw {:.2f} deg; residual rmse {:.4f} m, "
                  "max {:.4f} m, rotation max {:.3f} deg; gate {}".format(
                      frame["matched"], frame["est_poses"], frame["translation_norm_m"], frame["tilt_deg"], frame["yaw_deg"],
                      res["translation_rmse_m"], res["translation_max_m"], res["rotation_max_deg"],
                      "PASS" if not failed else "FAIL (" + ", ".join(failed) + ")"))
            status = 1 if failed else 0
        else:
            with open(args.frame) as handle:
                frame = json.load(handle)
            if not isinstance(frame, dict):
                raise ValueError(f"{args.frame}: not a map_frame.json (not a JSON object)")
            if not frame.get("gate", {}).get("passed", False):
                print(f"fit_map_frame: warning: {args.frame} has a gate that did not pass (or has no gate)", file=sys.stderr)
        if args.apply:
            header, rows = read_tum(args.apply[0])
            if os.path.exists(args.apply[1]):
                raise ValueError(f"{args.apply[1]} exists")
            with open(args.apply[1], "w") as handle:
                handle.write("\n".join(header + apply_transform(frame, rows)) + "\n")
            print(f"map frame: {len(rows)} poses written to {args.apply[1]}")
    except (OSError, ValueError, KeyError, json.JSONDecodeError) as error:
        print(f"fit_map_frame: {error}", file=sys.stderr)
        return 2
    return status


if __name__ == "__main__":
    sys.exit(main())
