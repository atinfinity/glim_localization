#!/usr/bin/env python3
"""Derive a replay dataset whose IMU has a constant offset added to one or more channels.

--offset CHANNEL=VALUE adds VALUE to every sample of one imu.csv column: acc_x, acc_y, acc_z in m/s^2 or gyro_x,
gyro_y, gyro_z in rad/s (the units of imu.csv). It may be repeated, once per channel. Only the offset columns are
rewritten (as float64 sums with 17 significant digits, as the converters write them); stamps and the other columns keep
their text. The frames are all kept.

The output is built as by replay_drop.py, whose checks and helpers this script uses: the point files are hard links to
the source (a copy, with a message, when the output is on another device), imu.csv is written new, every other file is
copied, and meta.json gets an "imu_offset" record: the offset of every channel (0 for the others), its units, and the
sha256 of the source dataset. A record already there (an offset of an offset) moves to "previous". The source is never
modified, and nothing is written through a hard link.

An unknown or repeated channel, an offset of 0 or a non-finite one, no --offset, a sum that is not finite, a source
that fails the checks of replay_drop.py, an existing output, and an output inside the source are errors (exit 2).

Exit codes: 0 ok, 2 bad arguments or data.
"""
import argparse
import json
import math
import os
import shutil
import signal
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from replay_drop import (  # noqa: E402
    DropError,
    check_counts,
    dataset_hash,
    inside,
    link_or_copy,
    read_frames,
    read_imu_lines,
    read_meta,
)

CHANNELS = ("acc_x", "acc_y", "acc_z", "gyro_x", "gyro_y", "gyro_z")  # imu.csv columns 1..6
UNITS = {"acc": "m/s^2", "gyro": "rad/s"}


def parse_offsets(texts):
    """['acc_x=0.2', ...] -> [offset per channel], in CHANNELS order."""
    if not texts:
        raise DropError("give at least one --offset CHANNEL=VALUE")
    offsets = [0.0] * len(CHANNELS)
    seen = set()
    for text in texts:
        name, sep, value = text.partition("=")
        if not sep or name not in CHANNELS:
            raise DropError(f"--offset '{text}': expected CHANNEL=VALUE with CHANNEL one of {', '.join(CHANNELS)}")
        if name in seen:
            raise DropError(f"--offset '{text}': {name} is given twice")
        seen.add(name)
        try:
            number = float(value)
        except ValueError:
            raise DropError(f"--offset '{text}': '{value}' is not a number") from None
        if not math.isfinite(number) or number == 0.0:
            raise DropError(f"--offset '{text}': the offset must be finite and not 0")
        offsets[CHANNELS.index(name)] = number
    return offsets


def offset_rows(rows, offsets):
    """The imu.csv data lines (bytes) with the offsets added; untouched fields keep their text."""
    out = []
    for number, line in enumerate(rows, start=2):
        body = line.rstrip(b"\r\n")
        fields = body.split(b",")
        for k, offset in enumerate(offsets, start=1):
            if offset != 0.0:
                value = float(fields[k]) + offset
                if not math.isfinite(value):
                    raise DropError(f"imu.csv:{number}: {CHANNELS[k - 1]} plus the offset is not finite")
                fields[k] = f"{value:.17g}".encode()
        out.append(b",".join(fields) + line[len(body):])
    return out


def build(args):
    offsets = parse_offsets(args.offset)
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

    meta = read_meta(source)
    frames = read_frames(source)
    header, imu_rows, _ = read_imu_lines(source)
    check_counts(meta, source, len(frames), len(imu_rows))
    if not frames:
        raise DropError(f"{source}: no frames")
    rows = offset_rows(imu_rows, offsets)

    record = {
        "source_sha256": dataset_hash(source),
        "offset": dict(zip(CHANNELS, offsets)),
        "units": UNITS,
        "num_imu": len(rows),
    }
    if "imu_offset" in meta:
        record["previous"] = meta["imu_offset"]

    staging = out + ".partial"
    if os.path.lexists(staging):
        raise DropError(f"{staging} exists (an earlier run did not finish); remove it")
    os.mkdir(staging)
    try:
        write_output(source, staging, meta, record, header, rows, frames)
        os.rename(staging, out)
    except BaseException:
        shutil.rmtree(staging, ignore_errors=True)
        raise
    return record


def write_output(source, staging, meta, record, header, rows, frames):
    os.mkdir(os.path.join(staging, "points"))
    state = {"copy_all": False}
    for _, name in frames:
        link_or_copy(os.path.join(source, "points", name), os.path.join(staging, "points", name), state)
    with open(os.path.join(staging, "imu.csv"), "wb") as handle:
        handle.write(header)
        handle.writelines(rows)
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
    new_meta["imu_offset"] = record
    with open(os.path.join(staging, "meta.json"), "w") as handle:
        json.dump(new_meta, handle, indent=2)
        handle.write("\n")


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Derive a replay dataset with a constant offset added to IMU channels.",
        epilog="CHANNEL is an imu.csv column: acc_x, acc_y, acc_z [m/s^2] or gyro_x, gyro_y, gyro_z [rad/s]. The point "
        "files of the output are hard links to the source: writing one in place changes both.",
    )
    parser.add_argument("dataset", help="source replay dataset (never modified)")
    parser.add_argument("--out", required=True, help="output dataset directory (must not exist, not inside the source)")
    parser.add_argument("--offset", action="append", default=[], metavar="CHANNEL=VALUE", help="may be repeated, once per channel")
    args = parser.parse_args(argv)
    # SIGTERM unwinds like an interrupt, so the .partial directory is removed
    previous = signal.signal(signal.SIGTERM, lambda signum, frame: sys.exit(128 + signum))
    try:
        record = build(args)
    except (DropError, OSError) as error:
        print(f"error: {error}", file=sys.stderr)
        return 2
    finally:
        signal.signal(signal.SIGTERM, previous)
    changed = ", ".join(f"{name} {value:+g}" for name, value in record["offset"].items() if value != 0.0)
    print(f"wrote {args.out}: {record['num_imu']} IMU samples with {changed}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
