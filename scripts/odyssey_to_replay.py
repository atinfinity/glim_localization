#!/usr/bin/env python3
"""Convert one Odyssey sequence into a glim_localization replay dataset.

Odyssey (https://odyssey.uni-goettingen.de/, CC BY 4.0 https://creativecommons.org/licenses/by/4.0/, arXiv:2512.14428) stores a sequence as
  ouster/<unix ns>.bin             float32 x, y, z, t, reflectivity, near_ir per point (128 x 2048, NaN = no return);
                                   t is nanoseconds since the start of the revolution; the file name is taken as its
                                   start time (the paper does not say whether it is the start or the end)
  m300/imu.txt                     iNAT M300 (MEMS), already in the LiDAR frame: t [ns], orientation xyzw,
                                   3 cov, angular velocity [rad/s], 3 cov, linear acceleration [m/s^2], 3 cov
  metadata/lidar_timestamps.txt    one file stamp per line
  refsys/navsatfix.txt             reference RTK/INS at 200 Hz: t [ns], latitude, longitude, altitude, 3 cov (ETRS89)
  refsys/imu.txt                   the same columns as m300/imu.txt, from the reference; its orientation is used
  refsys/lidar_poses_ref.txt       LiDAR poses relative to the first one (KITTI); only compared, see below

Output (format in docs/DESIGN.md, section 6.5): meta.json, imu.csv, points/*.bin, traj_gt.txt (TUM, T_world_imu) and
geo.json. The ground truth is built here, not taken from lidar_poses_ref.txt: the positions of that file are
not metric. Measured on Marketplace2 and 3, its east axis is about 0.2 % too short and its north axis about 0.1 % too
long (the pattern of a spherical Mercator projection); a rigid fit to the reference leaves 0.17 m rms, an affine fit a
few millimetres. traj_gt.txt instead holds the LiDAR poses from
refsys/navsatfix.txt (position, lever arm zero, as the paper states) and refsys/imu.txt (orientation), interpolated at
the LiDAR stamps, in an ENU frame at the first reference fix. geo.json has T_ecef_gt, the exact transform of that frame
to Earth-centered coordinates, so two runs of a route are related by inv(T_ecef_gt_a) * T_ecef_gt_b without any fit.
scripts/odyssey_align.py uses it. geo.json also compares the published file with this ground truth.

The conversion fails on a frame without a file or a valid point (unless --allow-missing-frames), a file that is not a whole
number of point records, per-point times beyond a 10 Hz sweep, and an IMU or reference that does not cover the frames or
has a gap. A point file cut exactly between two records is not detected.

Exit codes: 0 ok, 1 conversion failed, 2 bad arguments.
"""
import argparse
import json
import math
import os
import struct
import sys

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

FORMAT_NAME = "glim_localization_replay"
IMU_HEADER = "stamp_ns,acc_x,acc_y,acc_z,gyro_x,gyro_y,gyro_z"
BIN_HEADER = struct.Struct("<4sIqIIII")  # magic, version, stamp_ns, num_points, flags, point_step, reserved
FLAG_POINT_TIME = 1 << 0
FLAG_INTENSITY = 1 << 1
POINT_COLUMNS = 6  # x, y, z, t, reflectivity, near_ir
IMU_COLUMNS = 20  # t, ori xyzw, 3 cov, angvel xyz, 3 cov, linacc xyz, 3 cov
NAVSAT_COLUMNS = 7  # t, lat, lon, alt, 3 cov
GT_FILES = ("ground_truth_poses.txt", "lidar_poses_ref.txt")  # the paper's name, then the devkit's
# WGS84; ETRS89 uses GRS80, whose semi-minor axis differs by 0.1 mm
WGS84_A = 6378137.0
WGS84_F = 1.0 / 298.257223563
MAX_REF_GAP_NS = 20_000_000  # 200 Hz reference: a gap of more than 4 samples would make the interpolation meaningless
MAX_IMU_GAP_NS = 50_000_000  # the replay's --max-imu-gap default
SWEEP_NS = 100_000_000  # 10 Hz
MAX_POINT_TIME_NS = 101_000_000  # per-point times end with the sweep; 1 % of slack for the rotation rate
POINT_BYTES = POINT_COLUMNS * 4


class ConversionError(Exception):
    pass


def read_table(path, columns, label):
    if not os.path.isfile(path):
        raise ConversionError(f"{label} not found: {path}")
    try:
        data = np.loadtxt(path, dtype=np.float64, ndmin=2)
    except ValueError as error:
        raise ConversionError(f"cannot parse {label} {path}: {error}") from error
    if data.size == 0:
        raise ConversionError(f"{label} is empty: {path}")
    if data.shape[1] != columns:
        raise ConversionError(f"{label} has {data.shape[1]} columns, expected {columns}: {path}")
    return data


def read_stamps(path, label, column=0):
    """Integer nanosecond stamps of the first column, read as text so that no float rounding touches them."""
    if not os.path.isfile(path):
        raise ConversionError(f"{label} not found: {path}")
    stamps = []
    with open(path) as handle:
        for number, line in enumerate(handle, 1):
            fields = line.split()
            if not fields:
                continue
            try:
                stamps.append(int(fields[column]))
            except ValueError as error:
                raise ConversionError(f"{label} line {number}: the stamp is not an integer ({fields[column]!r})") from error
    return np.array(stamps, dtype=np.int64)


def write_bin(path, stamp_ns, xyz, t, intensity):
    n = xyz.shape[0]
    body = np.zeros((n, 5), dtype="<f4")
    body[:, 0:3] = xyz
    body[:, 3] = t
    body[:, 4] = intensity
    with open(path, "wb") as handle:
        handle.write(BIN_HEADER.pack(b"GLRP", 1, stamp_ns, n, FLAG_POINT_TIME | FLAG_INTENSITY, 20, 0))
        handle.write(body.tobytes())


def convert_frame(path, file_stamp_ns, min_range):
    """Return (stamp_ns, xyz, t, intensity, dropped) or None for a frame without valid points."""
    size = os.path.getsize(path)
    if size % POINT_BYTES:
        raise ConversionError(f"{path}: {size} bytes is not a multiple of the {POINT_BYTES}-byte point record")
    raw = np.fromfile(path, dtype="<f4")
    points = raw.reshape(-1, POINT_COLUMNS)
    xyz = points[:, 0:3]
    keep = np.isfinite(points[:, 0:5]).all(axis=1)
    keep &= np.linalg.norm(np.nan_to_num(xyz), axis=1) > min_range
    dropped = int(keep.size - keep.sum())
    if not keep.any():
        return None
    points = points[keep]
    t_ns = points[:, 3].astype(np.float64)
    if t_ns.min() < 0:
        raise ConversionError(f"{path}: negative per-point time {t_ns.min():.0f} ns")
    if t_ns.max() > MAX_POINT_TIME_NS:
        raise ConversionError(
            f"{path}: per-point time {t_ns.max():.0f} ns is above {MAX_POINT_TIME_NS} ns; expected ns since the sweep start of a 10 Hz sweep"
        )
    first = int(round(t_ns.min()))
    stamp_ns = file_stamp_ns + first  # The replay frame stamp is the first point's acquisition time
    t = ((t_ns - first) * 1e-9).astype(np.float32)
    return stamp_ns, points[:, 0:3], t, points[:, 4], dropped


def convert_imu(path, acc_scale):
    """Return the imu.csv rows (stamp_ns, acc, gyro) and statistics, checking the units on the way."""
    stamps = read_stamps(path, "m300/imu.txt")
    data = read_table(path, IMU_COLUMNS, "m300/imu.txt")
    if len(stamps) != len(data):
        raise ConversionError("m300/imu.txt: inconsistent line count")
    gyro = data[:, 8:11]
    acc = data[:, 14:17]
    finite = np.isfinite(gyro).all(axis=1) & np.isfinite(acc).all(axis=1)
    stamps, gyro, acc = stamps[finite], gyro[finite], acc[finite]
    order = np.argsort(stamps, kind="stable")
    stamps, gyro, acc = stamps[order], gyro[order], acc[order]
    unique = np.concatenate([[True], np.diff(stamps) > 0])
    duplicates = int((~unique).sum())
    stamps, gyro, acc = stamps[unique], gyro[unique], acc[unique]
    if len(stamps) < 2:
        raise ConversionError("m300/imu.txt has fewer than 2 usable samples")
    median_norm = float(np.median(np.linalg.norm(acc, axis=1)))
    if acc_scale is None:
        if not 5.0 <= median_norm <= 15.0:
            raise ConversionError(
                f"the median acceleration norm is {median_norm:.3f}, not about 9.8 m/s^2; pass --acc-scale "
                "(9.80665 for units of g) after checking the unit"
            )
        acc_scale = 1.0
    stats = {
        "num_imu": int(len(stamps)),
        "imu_non_finite": int((~finite).sum()),
        "imu_duplicate_stamp": duplicates,
        "imu_median_period_s": float(np.median(np.diff(stamps)) * 1e-9),
        "imu_median_acc_norm_before_scale": median_norm,
        "acc_scale": acc_scale,
    }
    return stamps, acc * acc_scale, gyro, stats


def check_imu(imu_stamps, lidar_stamps):
    """The IMU must span every sweep (first sweep start to last sweep end) without a gap above MAX_IMU_GAP_NS."""
    start, end = int(lidar_stamps[0]), int(lidar_stamps[-1]) + SWEEP_NS
    if imu_stamps[0] > start or imu_stamps[-1] < end:
        raise ConversionError(
            f"m300/imu.txt does not cover the LiDAR frames: it starts {(int(imu_stamps[0]) - start) * 1e-9:+.3f} s from the first "
            f"frame and ends {(int(imu_stamps[-1]) - end) * 1e-9:+.3f} s from the end of the last sweep"
        )
    gaps = np.diff(imu_stamps)
    inside = (imu_stamps[1:] > start) & (imu_stamps[:-1] < end)
    if gaps[inside].max() > MAX_IMU_GAP_NS:
        raise ConversionError(f"m300/imu.txt has a gap of {gaps[inside].max() * 1e-6:.1f} ms within the LiDAR frames")


def kitti_to_matrices(path, count):
    data = read_table(path, 12, os.path.basename(path))
    if len(data) != count:
        raise ConversionError(f"{path} has {len(data)} poses but metadata/lidar_timestamps.txt has {count} stamps")
    poses = np.tile(np.eye(4), (len(data), 1, 1))
    poses[:, 0:3, :] = data.reshape(-1, 3, 4)
    return poses


def pose_to_tum(stamp_ns, pose):
    q = Rotation.from_matrix(pose[0:3, 0:3]).as_quat()  # x, y, z, w
    t = pose[0:3, 3]
    # The stamp is formatted from the integer: a float64 in seconds would round the nanoseconds of a Unix stamp
    return f"{stamp_ns // 1_000_000_000}.{stamp_ns % 1_000_000_000:09d} " + " ".join(f"{v:.17g}" for v in (*t, *q))


def geodetic_to_ecef(lat_deg, lon_deg, alt):
    lat, lon = np.radians(lat_deg), np.radians(lon_deg)
    e2 = WGS84_F * (2.0 - WGS84_F)
    n = WGS84_A / np.sqrt(1.0 - e2 * np.sin(lat) ** 2)
    return np.stack(
        [(n + alt) * np.cos(lat) * np.cos(lon), (n + alt) * np.cos(lat) * np.sin(lon), (n * (1.0 - e2) + alt) * np.sin(lat)], axis=-1
    )


def ecef_to_enu_rotation(lat_deg, lon_deg):
    """R_enu_ecef at a geodetic position (rows east, north, up)."""
    lat, lon = math.radians(lat_deg), math.radians(lon_deg)
    return np.array(
        [
            [-math.sin(lon), math.cos(lon), 0.0],
            [-math.sin(lat) * math.cos(lon), -math.sin(lat) * math.sin(lon), math.cos(lat)],
            [math.cos(lat) * math.cos(lon), math.cos(lat) * math.sin(lon), math.sin(lat)],
        ]
    )


def build_ground_truth(seq, lidar_stamps):
    """LiDAR poses at the LiDAR stamps from the reference system, as (gt_poses, info).

    gt_poses are T_gt_lidar (N x 4 x 4) in an ENU frame at the first reference fix; the reference positions and
    orientations are used as they are (the paper states that the reference output is at the LiDAR origin).
    """
    refsys = os.path.join(seq, "refsys")
    nav_stamps = read_stamps(os.path.join(refsys, "navsatfix.txt"), "refsys/navsatfix.txt")
    nav = read_table(os.path.join(refsys, "navsatfix.txt"), NAVSAT_COLUMNS, "refsys/navsatfix.txt")
    imu_stamps = read_stamps(os.path.join(refsys, "imu.txt"), "refsys/imu.txt")
    ref_imu = read_table(os.path.join(refsys, "imu.txt"), IMU_COLUMNS, "refsys/imu.txt")
    if len(nav_stamps) != len(nav) or len(imu_stamps) != len(ref_imu):
        raise ConversionError("refsys/navsatfix.txt or refsys/imu.txt: inconsistent line count")
    if not np.isfinite(nav[:, 1:]).all() or not np.isfinite(ref_imu[:, 1:5]).all():
        raise ConversionError("refsys/navsatfix.txt or refsys/imu.txt has non-finite values")
    for name, stamps in (("navsatfix", nav_stamps), ("imu", imu_stamps)):
        if np.any(np.diff(stamps) <= 0):
            raise ConversionError(f"refsys/{name}.txt stamps are not strictly increasing")
        if lidar_stamps[0] < stamps[0] or lidar_stamps[-1] > stamps[-1]:
            raise ConversionError(f"refsys/{name}.txt does not cover the LiDAR stamps")
        if np.diff(stamps).max() > MAX_REF_GAP_NS:
            raise ConversionError(f"refsys/{name}.txt has a gap of {np.diff(stamps).max() * 1e-6:.1f} ms")
    # Times relative to the first LiDAR stamp keep the nanoseconds in float64
    t_lidar = (lidar_stamps - lidar_stamps[0]).astype(np.float64)
    t_nav = (nav_stamps - lidar_stamps[0]).astype(np.float64)
    t_imu = (imu_stamps - lidar_stamps[0]).astype(np.float64)

    lat, lon, alt = nav[:, 1], nav[:, 2], nav[:, 3]
    ecef_ref = geodetic_to_ecef(lat, lon, alt)
    ecef = np.stack([np.interp(t_lidar, t_nav, ecef_ref[:, k]) for k in range(3)], axis=1)
    lat_at = np.interp(t_lidar, t_nav, lat)
    lon_at = np.interp(t_lidar, t_nav, lon)
    rot = Slerp(t_imu, Rotation.from_quat(ref_imu[:, 1:5]))(t_lidar)  # R_enu_lidar at the local ENU of each stamp

    # Frame: ENU at the first reference fix (lat[0], lon[0]); its ECEF origin is ecef_ref[0]
    r_enu_ecef = ecef_to_enu_rotation(lat[0], lon[0])
    transform = np.eye(4)
    transform[0:3, 0:3] = r_enu_ecef.T
    transform[0:3, 3] = ecef_ref[0]
    poses = np.tile(np.eye(4), (len(lidar_stamps), 1, 1))
    for k in range(len(lidar_stamps)):
        r_local = ecef_to_enu_rotation(lat_at[k], lon_at[k]).T  # R_ecef_enu of this stamp
        poses[k, 0:3, 0:3] = r_enu_ecef @ r_local @ rot[k].as_matrix()
        poses[k, 0:3, 3] = r_enu_ecef @ (ecef[k] - ecef_ref[0])
    info = {
        "T_ecef_gt": transform.tolist(),
        "gt_source": "refsys/navsatfix.txt positions and refsys/imu.txt orientation",
        "anchor_lat_lon_alt": [float(lat[0]), float(lon[0]), float(alt[0])],
        "num_poses": int(len(lidar_stamps)),
        "navsat_sigma_m_median": np.sqrt(np.median(nav[:, 4:7], axis=0)).tolist(),
        "navsat_sigma_m_max": np.sqrt(nav[:, 4:7].max(axis=0)).tolist(),
    }
    published = published_gt(seq, len(lidar_stamps))
    if published is not None:
        info["published_gt"] = compare_published(published, poses)
    return poses, info


def published_gt(seq, count):
    path = next((os.path.join(seq, "refsys", n) for n in GT_FILES if os.path.isfile(os.path.join(seq, "refsys", n))), None)
    if path is None:
        return None
    return kitti_to_matrices(path, count), os.path.basename(path)


def compare_published(published, poses):
    """Rigid and affine fit of the published LiDAR positions to ours, to report the scale error of the file."""
    matrices, name = published
    p = matrices[:, 0:3, 3]
    q = poses[:, 0:3, 3]
    rotation, translation = rigid_fit(p, q)
    rigid = q - (p @ rotation.T + translation)
    affine = np.linalg.lstsq(np.c_[p, np.ones(len(p))], q, rcond=None)[0]
    residual = q - np.c_[p, np.ones(len(p))] @ affine
    return {
        "file": name,
        "rigid_fit_rms_m": float(np.sqrt(np.mean((rigid**2).sum(axis=1)))),
        "affine_fit_rms_m": float(np.sqrt(np.mean((residual**2).sum(axis=1)))),
        "published_over_metric_east_north": np.linalg.norm(np.linalg.pinv(affine[0:3].T), axis=0)[0:2].tolist(),
    }


def rigid_fit(source, target):
    """(R, t) minimizing |R source + t - target|^2, no scale."""
    mu_s, mu_t = source.mean(axis=0), target.mean(axis=0)
    u, _, vt = np.linalg.svd((target - mu_t).T @ (source - mu_s) / len(source))
    sign = np.eye(3)
    sign[2, 2] = np.sign(np.linalg.det(u @ vt)) or 1.0
    rotation = u @ sign @ vt
    return rotation, mu_t - rotation @ mu_s


def convert(args):
    seq = args.sequence
    out = args.out
    if os.path.exists(out) and os.listdir(out):
        raise ConversionError(f"output directory is not empty: {out}")
    for sub in ("ouster", "m300", "metadata", "refsys"):
        if not os.path.isdir(os.path.join(seq, sub)):
            raise ConversionError(f"not an Odyssey sequence (no {sub}/): {seq}")
    t_lidar_imu = np.eye(4)
    t_lidar_imu[0:3, 3] = args.t_lidar_imu[0:3]
    t_lidar_imu[0:3, 0:3] = Rotation.from_quat(args.t_lidar_imu[3:7]).as_matrix()

    lidar_stamps = read_stamps(os.path.join(seq, "metadata", "lidar_timestamps.txt"), "metadata/lidar_timestamps.txt")
    if len(lidar_stamps) == 0 or np.any(np.diff(lidar_stamps) <= 0):
        raise ConversionError("metadata/lidar_timestamps.txt is empty or not strictly increasing")

    # IMU first: a unit problem is reported before minutes of point conversion
    imu_stamps, acc, gyro, imu_stats = convert_imu(os.path.join(seq, "m300", "imu.txt"), args.acc_scale)

    selected = lidar_stamps if args.max_frames is None else lidar_stamps[: args.max_frames]
    check_imu(imu_stamps, selected)
    missing = [int(s) for s in selected if not os.path.isfile(os.path.join(seq, "ouster", f"{s}.bin"))]
    if missing and not args.allow_missing_frames:
        raise ConversionError(
            f"{len(missing)} of {len(selected)} frames of metadata/lidar_timestamps.txt have no file in ouster/ "
            f"(first: {missing[0]}); pass --allow-missing-frames to convert the rest"
        )

    gt_poses, geo = build_ground_truth(seq, lidar_stamps)

    os.makedirs(os.path.join(out, "points"), exist_ok=True)
    counts = {"frames_written": 0, "frames_missing_file": 0, "frames_empty": 0, "points_dropped": 0, "points_written": 0}
    frame_stamps = []
    for stamp in selected:
        path = os.path.join(seq, "ouster", f"{stamp}.bin")
        if not os.path.isfile(path):
            counts["frames_missing_file"] += 1
            continue
        frame = convert_frame(path, int(stamp), args.min_range)
        if frame is None:
            if not args.allow_missing_frames:
                raise ConversionError(f"{path} has no valid point; pass --allow-missing-frames to skip such frames")
            counts["frames_empty"] += 1
            continue
        stamp_ns, xyz, t, intensity, dropped = frame
        if frame_stamps and stamp_ns <= frame_stamps[-1]:
            raise ConversionError(f"frame {stamp}: its first point time is not after the previous frame")
        write_bin(os.path.join(out, "points", f"{stamp_ns:019d}.bin"), stamp_ns, xyz, t, intensity)
        frame_stamps.append(stamp_ns)
        counts["frames_written"] += 1
        counts["points_dropped"] += dropped
        counts["points_written"] += int(xyz.shape[0])
    if not frame_stamps:
        raise ConversionError("no usable point cloud frames")

    with open(os.path.join(out, "imu.csv"), "w") as handle:
        handle.write(IMU_HEADER + "\n")
        for stamp, a, g in zip(imu_stamps, acc, gyro):
            handle.write(f"{stamp},{a[0]:.17g},{a[1]:.17g},{a[2]:.17g},{g[0]:.17g},{g[1]:.17g},{g[2]:.17g}\n")

    # GT poses are T_gt_lidar at the file stamps (the sweep start); T_gt_imu = T_gt_lidar * T_lidar_imu
    with open(os.path.join(out, "traj_gt.txt"), "w") as handle:
        for stamp, pose in zip(lidar_stamps, gt_poses):
            handle.write(pose_to_tum(int(stamp), pose @ t_lidar_imu) + "\n")

    geo["sequence"] = os.path.basename(os.path.normpath(seq))
    with open(os.path.join(out, "geo.json"), "w") as handle:
        json.dump(geo, handle, indent=2)
        handle.write("\n")

    meta = {
        "format": FORMAT_NAME,
        "version": 1,
        "stamp_definition": "first_point",
        "per_point_time": True,
        "num_frames": counts["frames_written"],
        "num_imu": imu_stats["num_imu"],
        "conversion": {
            "source": "odyssey",
            "sequence": os.path.basename(os.path.normpath(seq)),
            "ground_truth": geo["gt_source"],
            "intensity": "reflectivity",
            "min_range_m": args.min_range,
            "T_lidar_imu": list(args.t_lidar_imu),
            "first_lidar_stamp_ns": int(lidar_stamps[0]),
            "last_lidar_stamp_ns": int(lidar_stamps[-1]),
            "imu": imu_stats,
            "excluded": counts,
        },
    }
    with open(os.path.join(out, "meta.json"), "w") as handle:
        json.dump(meta, handle, indent=2)
        handle.write("\n")
    return meta, geo


def parse_args(argv):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("sequence", help="Odyssey sequence directory (with ouster/, m300/, metadata/, refsys/)")
    parser.add_argument("--out", required=True, help="output dataset directory (must be empty or absent)")
    parser.add_argument("--acc-scale", type=float, help="multiply accelerations by this (only when they are not in m/s^2)")
    parser.add_argument("--min-range", type=float, default=0.0, help="drop points at or below this range [m] (default 0: only zero points)")
    parser.add_argument(
        "--t-lidar-imu",
        type=float,
        nargs=7,
        default=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
        metavar=("X", "Y", "Z", "QX", "QY", "QZ", "QW"),
        help="T_lidar_imu of the GLIM config, to write the GT as T_world_imu (default identity: the M300 output is in the LiDAR frame)",
    )
    parser.add_argument("--max-frames", type=int, help="convert only the first N LiDAR frames (the IMU and GT are complete)")
    parser.add_argument("--allow-missing-frames", action="store_true", help="skip frames without a file or a valid point (default: fail)")
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(sys.argv[1:] if argv is None else argv)
    if args.acc_scale is not None and not (math.isfinite(args.acc_scale) and args.acc_scale > 0):
        sys.stderr.write("error: --acc-scale must be positive\n")
        return 2
    if args.max_frames is not None and args.max_frames < 1:
        sys.stderr.write("error: --max-frames must be at least 1\n")
        return 2
    if not math.isfinite(args.min_range) or args.min_range < 0:
        sys.stderr.write("error: --min-range must be a finite value >= 0\n")
        return 2
    if abs(np.linalg.norm(args.t_lidar_imu[3:7]) - 1.0) > 1e-6:
        sys.stderr.write("error: the --t-lidar-imu quaternion is not normalized\n")
        return 2
    try:
        meta, geo = convert(args)
    except ConversionError as error:
        sys.stderr.write(f"error: {error}\n")
        return 1
    print(f"wrote {meta['num_frames']} frames and {meta['num_imu']} IMU samples to {args.out}")
    print(f"excluded: {meta['conversion']['excluded']}; imu: {meta['conversion']['imu']}")
    print(
        f"ground truth: {geo['num_poses']} poses; reference sigma m median {np.round(geo['navsat_sigma_m_median'], 3).tolist()}, "
        f"max {np.round(geo['navsat_sigma_m_max'], 3).tolist()}"
    )
    if "published_gt" in geo:
        pub = geo["published_gt"]
        print(
            f"published {pub['file']}: rigid fit to the reference {pub['rigid_fit_rms_m']:.3f} m rms, "
            f"affine {pub['affine_fit_rms_m']:.4f} m rms, "
            f"published/metric length east, north {np.round(pub['published_over_metric_east_north'], 5).tolist()}"
        )
    return 0


if __name__ == "__main__":
    sys.exit(main())
