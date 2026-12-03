#!/usr/bin/env python3
"""Redraw sweep of the corridor (issue 183, 187): N drop datasets of one replay dataset, and the K reading of their replays.

  redraw_sweep.py make <dataset> --out <dir> [--count 10] [--first-k 11] [--start 1.0] [--step 0.4]
  redraw_sweep.py read --gt <traj_gt.txt> <replay out>... [--json <file>]

Why: a replay is deterministic for one dataset at one thread, but the random grid sampler of the preprocessing draws
differently as soon as one frame is missing. Dropping a few early frames therefore redraws the sampler for the rest of the
run, while the trajectory and the map stay the same. N such datasets give N redraws, read as "K of N".

make, the scheme of S1' (issue 183): dataset k{k}, for k = FIRST_K .. FIRST_K + COUNT - 1, drops k single frames, the first
frame stamped at or after each of t = START + i * STEP s (i = 0 .. k - 1, relative to the first frame). Nothing is random:
the same source and arguments give the same datasets. The defaults are the sets of issue 183 (k11 .. k20, from 1.0 s every
0.4 s, so every drop is in phase A, before 9 s). The drops are made by scripts/replay_drop.py (hard links to the point files,
meta.json records what was removed); <dir>/sweep.json lists the sets and their arguments. <dir> must not exist; the sets are
built in <dir>.partial and renamed when all are written (a failure removes it). Two drop times that fall on the same frame
(a STEP shorter than the frame period) would make set k drop fewer than k frames: every set must remove exactly k frames,
otherwise exit 2.

Running the replays is not part of this tool. One replay per set, inside the development image, e.g.:

  init=$(awk '!/^#/ && NF {print $2,$3,$4,$5,$6,$7,$8; exit}' <dataset>/traj_gt.txt)
  for d in <dir>/k*/; do k=$(basename $d)
    /ws/build/core/tools/glim_localization_replay --data $d --config <config> --map <map> --out runs/$k --init-pose $init
  done

read: each <replay out> holds traj_localization.txt and frames.csv. The poses are read against --gt with rule v1 of
sim/scripts/corridor_readings.py (phases by the x of the ground truth). Per run: the poses, e_x at the end of A (its last
pose), max |e_x| over B, recovers in C (every pose in the last 5 s of the ground truth with |e_x| under 0.1 m). Over the set:
K = the runs that recover in C, K_B = the runs that recover in C with max |e_x| over B <= 0.5 m (the line of issue 187; rule
v1 itself calls a run "holds" below 0.5 m), the worst max |e_x| over B, the range and spread
(max - min) of e_x at the end of A, and the medians of t_preprocess_ms, t_odometry_ms and their sum over every "estimated"
frame of every run of the set. The pass line of issue 187 reads K_B (K >= 9 of 10 with max |e_x| over B <= 0.5 m in those
runs); K is printed beside it. An argument that is an existing non-directory (e.g. the <run>.log beside a run) is skipped with a
warning. A run that cannot be read is listed as an error: it counts in N, never in K.
Standard library only. Exit codes: 0 ok, 2 bad arguments or data.
"""
import argparse
import csv
import importlib.util
import json
import os
import shutil
import statistics
import sys
from decimal import Decimal, InvalidOperation

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import corridor_readings as cr  # noqa: E402

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
DROP_TOOL = os.path.join(REPO_ROOT, "scripts", "replay_drop.py")
B_LIMIT_M = 0.5  # issue 187: max |e_x| over B in the runs that count


class SweepError(Exception):
    pass


# --- make ------------------------------------------------------------------------------------------------------------

def decimal_arg(text, what):
    try:
        value = Decimal(text)
    except InvalidOperation:
        raise SweepError(f"{what}: '{text}' is not a number") from None
    if not value.is_finite():
        raise SweepError(f"{what}: '{text}' is not finite")
    return value


def drop_times(k, start, step):
    """The k drop times (exact decimal strings, seconds) of set k: start + i * step."""
    return [str(start + i * step) for i in range(k)]


def plan(count, first_k, start, step):
    """[(name, [drop times])] of the sweep."""
    if count < 1 or first_k < 1:
        raise SweepError("--count and --first-k must be >= 1")
    if start < 0 or step <= 0:
        raise SweepError("--start must be >= 0 and --step > 0")
    return [(f"k{k}", drop_times(k, start, step)) for k in range(first_k, first_k + count)]


def load_drop_tool():
    spec = importlib.util.spec_from_file_location("replay_drop", DROP_TOOL)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def make(args):
    sets = plan(args.count, args.first_k, decimal_arg(args.start, "--start"), decimal_arg(args.step, "--step"))
    out = os.path.normpath(args.out)
    staging = out + ".partial"
    for path in (out, staging):
        if os.path.lexists(path):
            raise SweepError(f"{path} already exists")
    if not os.path.isdir(os.path.dirname(os.path.abspath(out))):
        raise SweepError(f"the parent of {out} does not exist")
    drop = load_drop_tool()
    os.mkdir(staging)
    try:
        manifest = write_sets(drop, args, sets, staging)
        os.rename(staging, out)
    except BaseException:
        shutil.rmtree(staging, ignore_errors=True)
        raise
    return manifest


def write_sets(drop, args, sets, staging):
    manifest = {"source": os.path.abspath(args.dataset), "scheme": "S1' (issue 183): set k drops k single frames",
                "start_s": args.start, "step_s": args.step, "sets": []}
    for name, times in sets:
        argv = [args.dataset, "--out", os.path.join(staging, name)]
        for t in times:
            argv += ["--drop-frames", f"{t}:1"]
        if drop.main(argv) != 0:
            raise SweepError(f"replay_drop.py failed for {name} (see above)")
        with open(os.path.join(staging, name, "meta.json")) as handle:
            removed = json.load(handle)["drop"]["frames"]["removed"]
        if removed != len(times):
            raise SweepError(f"{name} removes {removed} frames, not {len(times)}: two drop times fall on the same frame "
                             "(use a --step at least the frame period)")
        manifest["sets"].append({"name": name, "drop_times_s": times})
    with open(os.path.join(staging, "sweep.json"), "w") as handle:
        json.dump(manifest, handle, indent=1)
        handle.write("\n")
    return manifest


# --- read ------------------------------------------------------------------------------------------------------------

def read_run(run_dir, truth):
    """The per-run reading, plus the preprocess and odometry times of its estimated frames."""
    rows = cr.pose_errors(cr.read_tum(os.path.join(run_dir, "traj_localization.txt")), truth)
    phases = cr.phase_table(rows)
    rule = cr.rule(rows, phases, truth.end, None)
    if "max_abs_ex_B" not in rule:
        raise ValueError("no pose in B")
    times = []
    with open(os.path.join(run_dir, "frames.csv")) as handle:
        for f in csv.DictReader(handle):
            if f["result"] == "estimated":
                times.append((float(f["t_preprocess_ms"]), float(f["t_odometry_ms"])))
    recovers = bool(rule["recovers_C"])
    return {"run": os.path.basename(os.path.normpath(run_dir)), "poses": len(rows), "estimated_frames": len(times),
            "ex_end_A": phases["A"].get("ex_last"), "max_abs_ex_B": rule["max_abs_ex_B"], "recovers_C": recovers,
            "counts_B": recovers and rule["max_abs_ex_B"] <= B_LIMIT_M}, times


def summarize(runs, times):
    """The set reading; times: (preprocess, odometry) ms of every estimated frame of the readable runs."""
    ok = [r for r in runs if "error" not in r]
    exa = [r["ex_end_A"] for r in ok if r["ex_end_A"] is not None]
    med = lambda v: statistics.median(v) if v else None
    return {"n": len(runs), "errors": len(runs) - len(ok), "K": sum(r["recovers_C"] for r in ok),
            "K_B": sum(r["counts_B"] for r in ok), "worst_max_abs_ex_B": max((r["max_abs_ex_B"] for r in ok), default=None),
            "ex_end_A_min": min(exa, default=None), "ex_end_A_max": max(exa, default=None),
            "ex_end_A_spread": (max(exa) - min(exa)) if exa else None, "frames": len(times),
            "median_preprocess_ms": med([a for a, _ in times]), "median_odometry_ms": med([o for _, o in times]),
            "median_sum_ms": med([a + o for a, o in times])}


def read(args):
    truth = cr.Truth(cr.read_tum(args.gt))
    runs, times = [], []
    for d in args.runs:
        if os.path.lexists(d) and not os.path.isdir(d):
            sys.stderr.write(f"warning: {d} is not a directory, skipped\n")
            continue
        try:
            run, run_times = read_run(d, truth)
        except (OSError, ValueError, KeyError, TypeError) as error:
            runs.append({"run": os.path.basename(os.path.normpath(d)), "error": str(error)})
            continue
        runs.append(run)
        times += run_times
    return {"gt": args.gt, "b_limit_m": B_LIMIT_M, "runs": runs, "summary": summarize(runs, times)}


def f(v, fmt):
    return "-" if v is None else format(v, fmt)


def render(report):
    lines = ["| Run | Poses | e_x end A [m] | max \\|e_x\\| B [m] | Recovers in C | B <= 0.5 m |", "|---|---|---|---|---|---|"]
    for r in report["runs"]:
        if "error" in r:
            lines.append(f"| {r['run']} | error: {r['error']} | | | | |")
            continue
        lines.append(f"| {r['run']} | {r['poses']} | {f(r['ex_end_A'], '+.3f')} | {r['max_abs_ex_B']:.2f} | "
                     f"{'yes' if r['recovers_C'] else 'no'} | {'yes' if r['max_abs_ex_B'] <= B_LIMIT_M else 'no'} |")
    s = report["summary"]
    errors = f" ({s['errors']} errors)" if s["errors"] else ""
    lines += ["", "| N | K (recovers in C) | K_B (and max \\|e_x\\| B <= 0.5 m) | worst max \\|e_x\\| B [m] | e_x end A [m] "
              "| spread e_x end A [m] | median preprocess + odometry [ms] | frames |", "|---|---|---|---|---|---|---|---|",
              f"| {s['n']}{errors} | {s['K']} of {s['n']} | "
              f"{s['K_B']} of {s['n']} | {f(s['worst_max_abs_ex_B'], '.2f')} | {f(s['ex_end_A_min'], '+.3f')} .. "
              f"{f(s['ex_end_A_max'], '+.3f')} | {f(s['ex_end_A_spread'], '.3f')} | {f(s['median_sum_ms'], '.2f')} "
              f"({f(s['median_preprocess_ms'], '.2f')} + {f(s['median_odometry_ms'], '.2f')}) | {s['frames']} |"]
    return "\n".join(lines) + "\n"


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0], epilog=__doc__.split("\n\n", 1)[1],
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="mode", required=True)
    p = sub.add_parser("make", help="make the drop datasets")
    p.add_argument("dataset", help="source replay dataset (never modified)")
    p.add_argument("--out", required=True, help="output directory (must not exist)")
    p.add_argument("--count", type=int, default=10, help="number of sets N (default 10)")
    p.add_argument("--first-k", type=int, default=11, help="drops of the first set (default 11)")
    p.add_argument("--start", default="1.0", help="first drop time in s (default 1.0)")
    p.add_argument("--step", default="0.4", help="drop spacing in s (default 0.4)")
    p = sub.add_parser("read", help="read replay outputs with rule v1")
    p.add_argument("runs", nargs="+", help="replay output directories")
    p.add_argument("--gt", required=True, help="traj_gt.txt of the source dataset")
    p.add_argument("--json", help="write the full reading here")
    args = parser.parse_args(argv)
    try:
        if args.mode == "make":
            manifest = make(args)
            print(f"wrote {len(manifest['sets'])} sets to {args.out}")
            return 0
        report = read(args)
    except SweepError as error:
        sys.stderr.write(f"error: {error}\n")
        return 2
    except (OSError, ValueError) as error:
        sys.stderr.write(f"error: {error}\n")
        return 2
    if args.json:
        with open(args.json, "w") as handle:
            json.dump(report, handle, indent=1)
            handle.write("\n")
    sys.stdout.write(render(report))
    return 0


if __name__ == "__main__":
    sys.exit(main())
