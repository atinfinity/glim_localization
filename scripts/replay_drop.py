#!/usr/bin/env python3
"""Derive a replay dataset with IMU dropouts and missing LiDAR frames from a replay dataset.

The point files are hard links to the source (a copy, with a message, when the output is on another device), imu.csv is
written new, every other file (traj_gt.txt, wheel_odom.csv, ...) is copied, and meta.json gets the new counts and a
"drop" record: what was removed (counts, windows, seed), and the sha256 of the source dataset. The source is never
modified, and nothing is written through a hard link: every written file is new.

Times are seconds relative to the dataset start, the stamp of its first frame, and every window is half open: the IMU
samples with START <= t < START + DUR are removed. Frames: --drop-frames START:COUNT removes COUNT consecutive frames,
the first being the first frame stamped at or after START. --keep-every N keeps frames 0, N, 2N, ... of the source
(0-based, counted over all its frames). --drop-random P drops each frame with probability P, drawn with
random.Random(SEED) in frame order for every frame of the source. All selections refer to the frames of the source and
are united, so the order of the options does not matter and one option does not change the draw of another.

The source is checked for exactly this, a subset of what the replay reader checks: in meta.json the format, version 1,
stamp_definition first_point, a boolean per_point_time, a conversion that is an object (if present) and num_frames,
num_imu and num_wheel_odom (if present) equal to the files; for every point file its name (19 digits), the header
(magic, version, stamp equal to the name, num_points > 0, point_step 20, flags, reserved 0) and its size; in imu.csv and
wheel_odom.csv the header line, 7 columns, integer stamps within 64 bits, strictly increasing, finite plain-decimal
values. Not checked: the points themselves (finite values, point times), so a source can still be rejected by the
reader. The point files of the output are hard links: writing to one in place (opening it for writing without
truncating a new file) changes the source too. Nothing in this repository does that. Point
files that are symbolic links are followed (the link target is linked).

An argument that removes nothing (a window with no sample or frame in it, or past the end, --keep-every 1, or
--drop-random with P > 0 that drew no frame), invalid numbers, a source that fails these checks, a result
without frames or with fewer than 2 IMU samples, an existing output, and an output inside the source are errors (exit
2). With no drop option the output equals the source in every file except meta.json.

Exit codes: 0 ok, 2 bad arguments or data.
"""
import argparse
import errno
import hashlib
import json
import math
import os
import random
import re
import shutil
import signal
import struct
import sys
from decimal import Decimal, DecimalException, InvalidOperation, localcontext

NS = 1_000_000_000
CHUNK = 1 << 20
IMU_HEADER = "stamp_ns,acc_x,acc_y,acc_z,gyro_x,gyro_y,gyro_z"
WHEEL_HEADER = "stamp_ns,vx,vy,vz,wx,wy,wz"
CLOUD_HEADER = struct.Struct("<4sIqIIII")  # magic, version, stamp_ns, num_points, flags, point_step, reserved
POINT_STEP = 20
STAMP_RE = re.compile(rb"-?[0-9]{1,19}")
VALUE_RE = re.compile(rb"[0-9+\-.eE]+")  # plain decimal notation, as the reader accepts
INT64_MAX = 2**63 - 1
MAX_SECONDS_DIGITS = 12  # a time or window beyond 1e12 s is a mistake
# Hard links not possible here: another device, a file system without links, or a refused call. Names, not numbers.
LINK_FALLBACK_ERRNOS = {
    getattr(errno, name) for name in ("EXDEV", "EPERM", "EMLINK", "ENOSYS", "ENOTSUP", "EOPNOTSUPP") if hasattr(errno, name)
}


class DropError(Exception):
    pass


def seconds_to_ns(text, what):
    if len(text) > 64:
        raise DropError(f"{what}: the number is too long")
    try:
        with localcontext() as context:
            context.prec = 100  # 64 characters at most: nothing is rounded
            value = Decimal(text)
    except InvalidOperation:
        raise DropError(f"{what}: '{text}' is not a number") from None
    if not value.is_finite():
        raise DropError(f"{what}: '{text}' is not finite")
    if value != 0 and value.adjusted() >= MAX_SECONDS_DIGITS:
        raise DropError(f"{what}: '{text}' is too large")
    try:
        with localcontext() as context:
            context.prec = 100
            scaled = value.scaleb(9)  # exact: only the exponent changes
        if scaled != scaled.to_integral_value():
            raise DropError(f"{what}: '{text}' is finer than 1 ns")
        return int(scaled)
    except DecimalException:
        raise DropError(f"{what}: '{text}' is not usable") from None


def parse_imu_window(text):
    """START:DUR seconds -> (start_ns, end_ns), relative to the dataset start."""
    head, sep, tail = text.partition(":")
    if not sep:
        raise DropError(f"--drop-imu '{text}': expected START:DUR")
    start = seconds_to_ns(head, f"--drop-imu '{text}' START")
    dur = seconds_to_ns(tail, f"--drop-imu '{text}' DUR")
    if start < 0 or dur <= 0:
        raise DropError(f"--drop-imu '{text}': START must be >= 0 and DUR > 0")
    return start, start + dur


def parse_frame_window(text):
    """START:COUNT -> (start_ns, count)."""
    head, sep, tail = text.partition(":")
    if not sep:
        raise DropError(f"--drop-frames '{text}': expected START:COUNT")
    start = seconds_to_ns(head, f"--drop-frames '{text}' START")
    if not tail.isascii() or not tail.isdigit() or len(tail) > 12 or int(tail) < 1:
        raise DropError(f"--drop-frames '{text}': COUNT must be an integer >= 1")
    if start < 0:
        raise DropError(f"--drop-frames '{text}': START must be >= 0")
    return start, int(tail)


def sha256_file(path):
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        while chunk := handle.read(CHUNK):
            digest.update(chunk)
    return digest.hexdigest()


def dataset_hash(root):
    """sha256 over the sorted relative path, size and sha256 of every file of the dataset."""
    digest = hashlib.sha256()
    entries = []
    for base, dirs, files in os.walk(root, followlinks=True):
        dirs.sort()
        for name in files:
            entries.append(os.path.relpath(os.path.join(base, name), root))
    for rel in sorted(entries):
        full = os.path.join(root, rel)
        digest.update(f"F {rel} {os.path.getsize(full)} {sha256_file(full)}\n".encode())
    return digest.hexdigest()


def check_frame(path, name_stamp):
    """The header checks of the replay reader (read_frame_header), without reading the points."""
    if not os.path.isfile(path):
        raise DropError(f"{path}: not a regular file (or a dangling link)")
    try:
        with open(path, "rb") as handle:
            raw = handle.read(CLOUD_HEADER.size)
    except OSError as error:
        raise DropError(f"{path}: {error.strerror}") from None
    if len(raw) != CLOUD_HEADER.size:
        raise DropError(f"{path}: truncated header")
    magic, version, stamp, num_points, flags, point_step, reserved = CLOUD_HEADER.unpack(raw)
    if magic != b"GLRP" or version != 1:
        raise DropError(f"{path}: bad magic or unsupported version {version}")
    if stamp != name_stamp:
        raise DropError(f"{path}: stamp_ns {stamp} does not match the file name")
    if num_points == 0 or point_step != POINT_STEP or flags & ~3 or reserved != 0:
        raise DropError(f"{path}: invalid header (num_points {num_points}, point_step {point_step}, flags {flags})")
    if os.path.getsize(path) != CLOUD_HEADER.size + num_points * POINT_STEP:
        raise DropError(f"{path}: file size does not match the header")


def read_frames(root):
    """Sorted (stamp_ns, file name) of points/, checked like the reader does."""
    points = os.path.join(root, "points")
    if not os.path.isdir(points):
        raise DropError(f"{points}: not a directory")
    frames = []
    for name in sorted(os.listdir(points)):
        stem = name[:-4]
        if len(name) != 23 or not name.endswith(".bin") or not stem.isascii() or not stem.isdigit():
            raise DropError(f"{os.path.join(points, name)}: file name must be <stamp_ns as 19 digits>.bin")
        check_frame(os.path.join(points, name), int(stem))
        frames.append((int(stem), name))
    return frames


def read_stamped_lines(path, header):
    """(header line, rows, stamps) of a CSV with the given header and 7 columns; stamps strictly increasing."""
    try:
        with open(path, "rb") as handle:
            lines = handle.read().splitlines(keepends=True)
    except OSError as error:
        raise DropError(f"{path}: {error.strerror}") from None
    if not lines or lines[0].rstrip(b"\r\n").decode("utf-8", "replace") != header:
        raise DropError(f"{path}: header must be '{header}'")
    stamps = []
    for number, line in enumerate(lines[1:], start=2):
        fields = line.rstrip(b"\r\n").split(b",")
        if len(fields) != 7 or not STAMP_RE.fullmatch(fields[0]):
            raise DropError(f"{path}:{number}: expected 7 columns and an integer stamp_ns")
        stamp = int(fields[0])
        if abs(stamp) > INT64_MAX:
            raise DropError(f"{path}:{number}: stamp_ns does not fit in 64 bits")
        for field in fields[1:]:
            try:
                finite = VALUE_RE.fullmatch(field) and math.isfinite(float(field))
            except ValueError:
                finite = False
            if not finite:
                raise DropError(f"{path}:{number}: invalid or non-finite value '{field.decode('utf-8', 'replace')}'")
        if stamps and stamp <= stamps[-1]:
            raise DropError(f"{path}:{number}: stamp_ns is not strictly increasing")
        stamps.append(stamp)
    return lines[0], lines[1:], stamps


def read_imu_lines(root):
    return read_stamped_lines(os.path.join(root, "imu.csv"), IMU_HEADER)


def read_meta(root):
    path = os.path.join(root, "meta.json")
    try:
        with open(path) as handle:
            meta = json.load(handle)
    except (OSError, ValueError, RecursionError) as error:
        raise DropError(f"{path}: {error}") from None
    if not isinstance(meta, dict) or meta.get("format") != "glim_localization_replay":
        raise DropError(f"{path}: format is not glim_localization_replay")
    version = meta.get("version")
    if isinstance(version, bool) or version != 1 or not isinstance(version, int):
        raise DropError(f"{path}: unsupported version {version!r}")
    if meta.get("stamp_definition") != "first_point":
        raise DropError(f"{path}: stamp_definition must be first_point")
    if not isinstance(meta.get("per_point_time"), bool):
        raise DropError(f"{path}: per_point_time must be true or false")
    if "conversion" in meta and not isinstance(meta["conversion"], dict):
        raise DropError(f"{path}: conversion must be an object")
    return meta


def check_counts(meta, root, num_frames, num_imu):
    path = os.path.join(root, "meta.json")
    for key, actual in (("num_frames", num_frames), ("num_imu", num_imu)):
        value = meta.get(key)
        if isinstance(value, bool) or not isinstance(value, int) or value != actual:
            raise DropError(f"{path}: {key} is {value!r} but the dataset holds {actual}")
    wheel = os.path.join(root, "wheel_odom.csv")
    if os.path.exists(wheel):
        count = len(read_stamped_lines(wheel, WHEEL_HEADER)[1])
        if "num_wheel_odom" in meta and meta["num_wheel_odom"] != count:
            raise DropError(f"{path}: num_wheel_odom is {meta['num_wheel_odom']!r} but wheel_odom.csv holds {count}")
    elif "num_wheel_odom" in meta:
        raise DropError(f"{path}: num_wheel_odom without wheel_odom.csv")


def select_frame_drops(frames, first_ns, windows, keep_every, probability, seed):
    """Return ({index: reason set}, per option counts) for the frames of the source."""
    removed = {}
    counts = {"drop_frames": [], "keep_every": 0, "drop_random": 0}
    for start_ns, count in windows:
        first = next((i for i, (stamp, _) in enumerate(frames) if stamp - first_ns >= start_ns), None)
        if first is None:
            raise DropError(f"--drop-frames: no frame at or after {start_ns / NS:g} s")
        if first + count > len(frames):
            raise DropError(
                f"--drop-frames: {count} frames from {start_ns / NS:g} s (frame {first}) run past the last frame "
                f"({len(frames) - first} left)"
            )
        for i in range(first, first + count):
            removed.setdefault(i, set()).add("drop_frames")
        counts["drop_frames"].append({"start_s": start_ns / NS, "count": count, "first_index": first})
    if keep_every is not None:
        dropped = [i for i in range(len(frames)) if i % keep_every != 0]
        if not dropped:
            raise DropError(f"--keep-every {keep_every}: the dataset has only {len(frames)} frame(s), nothing is removed")
        for i in dropped:
            removed.setdefault(i, set()).add("keep_every")
        counts["keep_every"] = len(dropped)
    if probability is not None:
        rng = random.Random(seed)
        draws = [rng.random() < probability for _ in frames]
        for i, hit in enumerate(draws):
            if hit:
                removed.setdefault(i, set()).add("drop_random")
        counts["drop_random"] = sum(draws)
        if probability > 0 and not counts["drop_random"]:
            raise DropError(f"--drop-random {probability}: no frame was drawn, nothing is removed (use another seed or P)")
    return removed, counts


def link_or_copy(src, dst, state):
    src = os.path.realpath(src)  # a link to a symbolic link would dangle (a relative target) on Linux
    if state["copy_all"]:
        shutil.copyfile(src, dst)
        return
    try:
        os.link(src, dst)
    except OSError as error:
        if error.errno not in LINK_FALLBACK_ERRNOS:
            raise
        state["copy_all"] = True
        print(f"note: cannot hard link ({error.strerror}), copying the point files instead", file=sys.stderr)
        shutil.copyfile(src, dst)


def inside(path, root):
    """True when path is root or below it: by name, and by identity of every existing ancestor (case-insensitive file systems)."""
    if os.path.commonpath([path, root]) == root:
        return True
    ancestor = os.path.dirname(path)
    while True:
        if os.path.exists(ancestor) and os.path.samefile(ancestor, root):
            return True
        parent = os.path.dirname(ancestor)
        if parent == ancestor:
            return False
        ancestor = parent


def build(args):
    source = os.path.realpath(args.dataset)
    if not os.path.isdir(source):
        raise DropError(f"{args.dataset}: not a directory")
    out = os.path.join(os.path.realpath(os.path.dirname(os.path.abspath(args.out))), os.path.basename(os.path.normpath(args.out)))
    if os.path.lexists(out):
        raise DropError(f"{args.out} already exists")
    if not os.path.isdir(os.path.dirname(out)):
        raise DropError(f"the parent of {args.out} does not exist")
    if inside(out, source):
        raise DropError(f"{args.out} is inside the source dataset {args.dataset}")
    if args.keep_every is not None and args.keep_every < 2:
        raise DropError("--keep-every must be >= 2 (1 removes nothing)")
    if args.seed is not None and args.seed < 0:
        raise DropError("--seed must be >= 0")
    if args.drop_random is not None:
        if not 0.0 <= args.drop_random < 1.0:
            raise DropError("--drop-random P must be in [0, 1)")
        if args.seed is None:
            raise DropError("--drop-random needs --seed")
    elif args.seed is not None:
        raise DropError("--seed needs --drop-random")

    imu_windows = [parse_imu_window(text) for text in args.drop_imu]
    frame_windows = [parse_frame_window(text) for text in args.drop_frames]

    meta = read_meta(source)
    frames = read_frames(source)
    header, imu_rows, imu_stamps = read_imu_lines(source)
    check_counts(meta, source, len(frames), len(imu_rows))
    if not frames:
        raise DropError(f"{source}: no frames")
    first_ns = frames[0][0]

    # IMU: [start, end) relative to the first frame
    kept_rows = []
    per_window = [0] * len(imu_windows)
    for row, stamp in zip(imu_rows, imu_stamps):
        rel = stamp - first_ns
        hit = False
        for k, (lo, hi) in enumerate(imu_windows):
            if lo <= rel < hi:
                per_window[k] += 1
                hit = True
        if not hit:
            kept_rows.append(row)
    for text, n in zip(args.drop_imu, per_window):
        if n == 0:
            raise DropError(f"--drop-imu {text}: no IMU sample in the window")
    imu_removed = len(imu_rows) - len(kept_rows)
    if len(kept_rows) < 2:
        raise DropError(f"fewer than 2 IMU samples would be left ({len(kept_rows)})")

    removed, counts = select_frame_drops(frames, first_ns, frame_windows, args.keep_every, args.drop_random, args.seed)
    kept_frames = [frame for i, frame in enumerate(frames) if i not in removed]
    if not kept_frames:
        raise DropError("no frame would be left")

    record = {
        "source_sha256": dataset_hash(source),
        "dataset_start_ns": first_ns,
        "frames": {"source": len(frames), "kept": len(kept_frames), "removed": len(removed)},
        "imu": {"source": len(imu_rows), "kept": len(kept_rows), "removed": imu_removed},
        "drop_imu": [
            {"start_s": lo / NS, "duration_s": (hi - lo) / NS, "removed": n} for (lo, hi), n in zip(imu_windows, per_window)
        ],
        "drop_frames": counts["drop_frames"],
        "keep_every": None if args.keep_every is None else {"n": args.keep_every, "removed": counts["keep_every"]},
        "drop_random": None if args.drop_random is None else {"p": args.drop_random, "seed": args.seed, "removed": counts["drop_random"]},
        "removed_frame_stamps_ns": [frames[i][0] for i in sorted(removed)],
    }
    if "drop" in meta:
        record["previous"] = meta["drop"]

    staging = out + ".partial"
    if os.path.lexists(staging):
        raise DropError(f"{staging} exists (an earlier run did not finish); remove it")
    os.mkdir(staging)
    try:
        write_output(source, staging, meta, record, header, kept_rows, kept_frames, len(imu_rows))
        os.rename(staging, out)
    except BaseException:
        shutil.rmtree(staging, ignore_errors=True)
        raise
    return record


def write_output(source, staging, meta, record, header, kept_rows, kept_frames, num_imu_source):
    os.mkdir(os.path.join(staging, "points"))
    state = {"copy_all": False}
    for _, name in kept_frames:
        link_or_copy(os.path.join(source, "points", name), os.path.join(staging, "points", name), state)

    imu_path = os.path.join(staging, "imu.csv")
    if len(kept_rows) == num_imu_source:
        shutil.copyfile(os.path.join(source, "imu.csv"), imu_path)
    else:
        with open(imu_path, "wb") as handle:
            handle.write(header)
            handle.writelines(kept_rows)

    for name in sorted(os.listdir(source)):
        if name in ("meta.json", "imu.csv", "points"):
            continue
        src = os.path.join(source, name)
        dst = os.path.join(staging, name)
        if os.path.isdir(src):
            shutil.copytree(src, dst)
        else:
            shutil.copyfile(src, dst)

    new_meta = dict(meta)
    new_meta["num_frames"] = len(kept_frames)
    new_meta["num_imu"] = len(kept_rows)
    new_meta["drop"] = record
    with open(os.path.join(staging, "meta.json"), "w") as handle:
        json.dump(new_meta, handle, indent=2)
        handle.write("\n")


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Derive a replay dataset with IMU dropouts and missing frames.",
        epilog="Times are seconds relative to the dataset start (the stamp of the first frame). Windows are half open: "
        "--drop-imu START:DUR removes the IMU samples with START <= t < START + DUR; --drop-frames START:COUNT removes "
        "COUNT frames in a row, from the first frame at or after START; --keep-every N keeps frames 0, N, 2N, ... of "
        "the source; --drop-random P drops each frame with probability P (needs --seed). All refer to the source "
        "dataset and are united. The point files of the output are hard links to the source: writing one in place "
        "changes both.",
    )
    parser.add_argument("dataset", help="source replay dataset (never modified)")
    parser.add_argument("--out", required=True, help="output dataset directory (must not exist, not inside the source)")
    parser.add_argument("--drop-imu", action="append", default=[], metavar="START:DUR", help="seconds; may be repeated")
    parser.add_argument("--drop-frames", action="append", default=[], metavar="START:COUNT", help="seconds:frames; may be repeated")
    parser.add_argument("--keep-every", type=int, metavar="N")
    parser.add_argument("--drop-random", type=float, metavar="P")
    parser.add_argument("--seed", type=int, metavar="S")
    args = parser.parse_args(argv)
    # SIGTERM unwinds like an interrupt, so the .partial directory is removed
    previous = signal.signal(signal.SIGTERM, lambda signum, frame: sys.exit(128 + signum))
    try:
        record = build(args)
    except DropError as error:
        print(f"error: {error}", file=sys.stderr)
        return 2
    except OSError as error:
        print(f"error: {error}", file=sys.stderr)
        return 2
    finally:
        signal.signal(signal.SIGTERM, previous)
    print(
        f"wrote {args.out}: {record['frames']['kept']} of {record['frames']['source']} frames, "
        f"{record['imu']['kept']} of {record['imu']['source']} IMU samples"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
