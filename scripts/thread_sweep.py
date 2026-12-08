#!/usr/bin/env python3
"""Thread count sweep of the replay (issue 273, item 1; the rule is posted on the issue before any run).

  thread_sweep.py run --data D --map M --config C --gt G --init-pose x y z qx qy qz qw --out ROOT
                      --backend cpu|gpu --load quiet|loaded [--rounds 5] [--eval-args "..."] [--print]
  thread_sweep.py report ROOT [--out PREFIX]

`run` runs one cell (data x backend x load) inside the container: <rounds> rounds, each runs every arm once, and the arm
that starts moves by one per round. Arms (one key per arm, the rest as shipped):
  S, S2   shipped config, twice (S2 measures the noise)
  O4, O8  odometry_estimation.num_threads of config_odometry_localization_<backend>.json = 4, 8
  P4, P8  preprocess.num_threads of config_preprocess.json = 4, 8 (cpu only)
A run is ROOT/<cell>/r<round>_<arm>, never overwritten (the cell stops, exit 2, if one exists). Each holds the replay
output, eval.json of scripts/evaluate.py and run.json: arm, round, order, the 1 minute load before and after, the busy
loops alive at the end (loaded), the exit codes and the per-run statistics. Quiet: a run starts only when the 1 minute
load of /proc/loadavg is below --load-limit (default 1.0), waiting up to --load-wait s (default 300); one that cannot
start is tried once more at the end of the cell, then recorded as "not run: load". Loaded: one busy loop per CPU
(`sh -c 'while :; do :; done'`) starts 5 s before the replay and is killed after it.
Statistics of a run: median and p95 of t_odometry_ms and t_preprocess_ms over the rows of frames.csv with
result=estimated, the first of them left out. `report` prints the per-cell table and the lines of the rule:
R = arm / S on the median of run medians of the arm's column (t_preprocess_ms for P, else t_odometry_ms).
  regression  a failed run (replay or evaluation exit not 0, or no statistics), R > 1.05, or p95 R > 1.05 (only
              when R(S2) of that column's p95 is inside 0.97..1.03)
  not resolved  S or S2 failed or short of runs, or R(S2) of the arm's column median outside 0.97..1.03
  incomplete  fewer valid runs than rounds (void or not run for load)
  gain        R <= 0.95 and faster than S in at least 4 rounds; else neutral
A run is void when the busy loops did not all survive it, or, for a run that did not fail, when replay_args.json
does not show the backend and the odometry num_threads of the arm (it does not record the preprocess threads; the
cell checks before the first run that config.json names the edited files).
The foreign container check is on the host, around each cell (scripts/bench_session.sh bench_foreign).
"""
import argparse
import csv
import json
import os
import re
import shlex
import shutil
import statistics
import subprocess
import sys
import time

ARMS = {"cpu": ("S", "S2", "O4", "O8", "P4", "P8"), "gpu": ("S", "S2", "O4", "O8")}
NOISE = (0.97, 1.03)
GAIN = 0.95
REGRESSION = 1.05
GAIN_ROUNDS = 4
NUM_THREADS = re.compile(r'("num_threads"\s*:\s*)(-?\d+)')
REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))


def arm_keys(arm, backend):
    """{file: value} of an arm."""
    if arm in ("S", "S2"):
        return {}
    value = int(arm[1:])
    if arm[0] == "O":
        return {f"config_odometry_localization_{backend}.json": value}
    return {"config_preprocess.json": value}


def thread_config(base, dest, values):
    """Copy the config tree `base` to `dest` and set the key "num_threads" (exactly that name) in each named file.
    Every named file must hold that key exactly once; other keys ending in num_threads stay. Returns {file: old}."""
    if os.path.exists(dest):
        raise RuntimeError(f"{dest} exists")
    shutil.copytree(base, dest)
    old = {}
    for name, value in values.items():
        path = os.path.join(dest, name)
        text = open(path).read()
        found = NUM_THREADS.findall(text)
        if len(found) != 1:
            raise RuntimeError(f"{name}: {len(found)} keys \"num_threads\", expected 1")
        old[name] = int(found[0][1])
        with open(path, "w") as handle:
            handle.write(NUM_THREADS.sub(lambda m: m.group(1) + str(value), text))
    return old


def check_config(base, backend, arms):
    """Errors that stop a cell before anything is written: the entry config.json of the backend must name the files
    the arms edit, and each of them must hold the key "num_threads" exactly once."""
    entry = os.path.join(base, "config.json") if backend == "cpu" else os.path.join(base, "gpu", "config.json")
    if not os.path.isfile(entry):
        return [f"{entry} does not exist"]
    text = open(entry).read()
    prefix = "" if backend == "cpu" else "../"
    errors = []
    names = {"config_odometry": f"config_odometry_localization_{backend}.json", "config_preprocess": "config_preprocess.json"}
    for key, name in names.items():
        if not re.search(rf'"{key}"\s*:\s*"{re.escape(prefix + name)}"', text):
            errors.append(f"{entry}: {key} is not {prefix + name}")
    for name in sorted({n for arm in arms for n in arm_keys(arm, backend)} | {names["config_odometry"]}):
        path = os.path.join(base, name)
        count = len(NUM_THREADS.findall(open(path).read())) if os.path.isfile(path) else 0
        if count != 1:
            errors.append(f"{name}: {count} keys \"num_threads\", expected 1")
    return errors


def loadavg():
    with open(os.environ.get("THREAD_SWEEP_LOADAVG", "/proc/loadavg")) as handle:
        return float(handle.read().split()[0])


def wait_load(limit, wait, poll=5.0):
    """The reading that let the run start, or None after `wait` s."""
    deadline = time.monotonic() + wait
    while True:
        value = loadavg()
        if value < limit:
            return value
        if time.monotonic() >= deadline:
            return None
        time.sleep(poll)


def percentile(values, q):
    """Linear interpolation (numpy's default)."""
    s = sorted(values)
    if not s:
        return None
    pos = (len(s) - 1) * q
    lo = int(pos)
    hi = min(lo + 1, len(s) - 1)
    return s[lo] + (s[hi] - s[lo]) * (pos - lo)


def frame_stats(path):
    with open(path) as handle:
        rows = [r for r in csv.DictReader(handle) if r["result"] == "estimated"][1:]
    out = {"frames": len(rows)}
    for column in ("t_odometry_ms", "t_preprocess_ms"):
        values = [float(r[column]) for r in rows]
        out[column] = {"median": statistics.median(values) if values else None, "p95": percentile(values, 0.95)}
    return out


def odometry_threads(config, backend):
    """The value of "num_threads" in the odometry file of a config tree."""
    text = open(os.path.join(config, f"config_odometry_localization_{backend}.json")).read()
    found = NUM_THREADS.findall(text)
    return int(found[0][1]) if len(found) == 1 else None


def one_run(args, cell_dir, rnd, order, arm, configs, waited=None):
    run_dir = os.path.join(cell_dir, f"r{rnd}_{arm}")
    os.makedirs(run_dir)
    record = {"arm": arm, "round": rnd, "order": order, "backend": args.backend, "load": args.load,
              "keys": arm_keys(arm, args.backend), "expected_num_threads": odometry_threads(configs[arm], args.backend),
              "load_start": waited, "load_before": loadavg()}
    config = configs[arm] if args.backend == "cpu" else os.path.join(configs[arm], "gpu")
    replay = [args.replay, "--data", args.data, "--config", config, "--map", args.map, "--out", run_dir,
              "--init-pose", *args.init_pose]
    loops = []
    try:
        if args.load == "loaded":
            for _ in range(args.loops):  # one by one, so the finally kills the ones started
                loops.append(subprocess.Popen(["sh", "-c", "while :; do :; done"]))
            time.sleep(args.loop_lead)
        with open(run_dir + ".log", "w") as log:
            record["replay_exit"] = subprocess.run(replay, stdout=log, stderr=subprocess.STDOUT, check=False).returncode
    finally:
        record["loops_started"] = len(loops)
        record["loops_alive"] = sum(1 for p in loops if p.poll() is None)
        for p in loops:
            p.kill()
        for p in loops:
            p.wait()
    record["load_after"] = loadavg()
    evaluate = [sys.executable, args.evaluate, "--est",
                os.path.join(run_dir, "traj_localization.txt"), "--gt", args.gt, "--frames",
                os.path.join(run_dir, "frames.csv"), "--out", run_dir, *shlex.split(args.eval_args)]
    with open(run_dir + ".eval.log", "w") as log:
        record["eval_exit"] = subprocess.run(evaluate, stdout=log, stderr=subprocess.STDOUT, check=False).returncode
    try:
        effective = json.load(open(os.path.join(run_dir, "replay_args.json")))["effective"]
        record["effective"] = {"backend": effective.get("backend"), "num_threads": effective.get("num_threads")}
    except (OSError, ValueError, KeyError):
        record["effective"] = None
    try:
        record["stats"] = frame_stats(os.path.join(run_dir, "frames.csv"))
    except (OSError, KeyError, ValueError):
        record["stats"] = None
    json.dump(record, open(os.path.join(run_dir, "run.json"), "w"), indent=2)
    print(f"thread_sweep: {os.path.basename(cell_dir)} r{rnd} {arm}: replay {record['replay_exit']}, "
          f"eval {record['eval_exit']}, load {record['load_before']:.2f} -> {record['load_after']:.2f}", flush=True)


def cmd_run(args):
    arms = ARMS[args.backend]
    cell = f"{args.name}_{args.backend}_{args.load}"
    cell_dir = os.path.join(args.out, cell)
    plan = [(rnd, i, arms[(rnd - 1 + i) % len(arms)]) for rnd in range(1, args.rounds + 1) for i in range(len(arms))]
    if args.print:
        for rnd, i, arm in plan:
            print(f"{cell} r{rnd} {arm} {json.dumps(arm_keys(arm, args.backend))}")
        return 0
    if os.path.exists(cell_dir):
        print(f"thread_sweep: {cell_dir} exists; a result is never overwritten", file=sys.stderr)
        return 2
    errors = check_config(args.config, args.backend, arms)
    if errors:
        for error in errors:
            print(f"thread_sweep: {error}", file=sys.stderr)
        return 2
    os.makedirs(os.path.join(cell_dir, "configs"))
    configs = {}
    for arm in arms:
        configs[arm] = os.path.join(cell_dir, "configs", arm)
        thread_config(args.config, configs[arm], arm_keys(arm, args.backend))
    json.dump({"cell": cell, "arms": list(arms), "rounds": args.rounds, "argv": sys.argv, "cpus": len(os.sched_getaffinity(0)),
               "loops": args.loops if args.load == "loaded" else 0, "load_limit": args.load_limit},
              open(os.path.join(cell_dir, "cell.json"), "w"), indent=2)
    retry, not_run = [], []
    for attempt in (plan, None):
        todo = attempt if attempt is not None else retry
        for rnd, i, arm in todo:
            waited = wait_load(args.load_limit, args.load_wait) if args.load == "quiet" else None
            if args.load == "quiet" and waited is None:
                if attempt is not None:
                    print(f"thread_sweep: r{rnd} {arm} not started (load); once more at the end", flush=True)
                    retry.append((rnd, i, arm))
                else:
                    not_run.append(f"r{rnd}_{arm}")
                continue
            one_run(args, cell_dir, rnd, i, arm, configs, waited)
    if not_run:
        json.dump(sorted(not_run), open(os.path.join(cell_dir, "not_run_load.json"), "w"))
        print(f"thread_sweep: NOT RUN (load): {', '.join(not_run)}", file=sys.stderr)
        return 1
    return 0


def read_cell(cell_dir):
    runs = []
    for name in sorted(os.listdir(cell_dir)):
        path = os.path.join(cell_dir, name, "run.json")
        if os.path.isfile(path):
            runs.append(json.load(open(path)))
    return json.load(open(os.path.join(cell_dir, "cell.json"))), runs


def run_failed(run):
    return run["replay_exit"] != 0 or run["eval_exit"] != 0 or not run.get("stats")


def void_reason(run, cell):
    """Why a run does not count, or None. A failed run is not void: it is a failure of its arm (the rule), unless
    the loops of a loaded run died, which voids whatever the run did."""
    if run["load"] == "loaded" and run.get("loops_alive") != cell["loops"]:
        return f"{run.get('loops_alive')} of {cell['loops']} loops alive at the end"
    if run_failed(run):
        return None
    eff = run.get("effective")
    if eff is None or eff.get("backend") != run["backend"]:
        return "replay_args.json backend does not match"
    expected = run.get("expected_num_threads")
    if expected is None or eff.get("num_threads") != expected:
        return f"effective num_threads {eff.get('num_threads')} != {expected}"
    return None


def judge_cell(cell, runs):
    """Per arm: medians, R against S, rounds faster, verdict; and the noise check. Lines of the rule."""
    valid = [r for r in runs if void_reason(r, cell) is None]
    failed = {r["arm"] for r in valid if run_failed(r)}
    by_arm = {}
    for r in valid:
        if not run_failed(r):
            by_arm.setdefault(r["arm"], {})[r["round"]] = r["stats"]

    def med(arm, column, stat):
        values = [s[column][stat] for s in by_arm.get(arm, {}).values() if s[column][stat] is not None]
        return statistics.median(values) if values else None

    out = {"void": [{"run": f"r{r['round']}_{r['arm']}", "reason": void_reason(r, cell)} for r in runs
                    if void_reason(r, cell)], "arms": {}}
    # The noise of each column and statistic: R(S2) of the median of run medians and of run p95.
    out["noise"] = {}
    for column in ("t_odometry_ms", "t_preprocess_ms"):
        for stat in ("median", "p95"):
            s, s2 = med("S", column, stat), med("S2", column, stat)
            out["noise"][f"{column}.{stat}"] = s2 / s if s and s2 else None

    def inside(key):
        value = out["noise"][key]
        return value is not None and NOISE[0] <= value <= NOISE[1]

    rounds = cell.get("rounds")
    baseline_ok = all(len(by_arm.get(a, {})) == rounds and a not in failed for a in ("S", "S2"))
    out["noise_R"] = out["noise"]["t_odometry_ms.median"]
    out["resolved"] = baseline_ok and inside("t_odometry_ms.median")
    out["baseline_ok"] = baseline_ok
    for arm in cell["arms"]:
        column = "t_preprocess_ms" if arm.startswith("P") else "t_odometry_ms"
        row = {"column": column, "median": med(arm, column, "median"), "p95": med(arm, column, "p95"),
               "runs": len(by_arm.get(arm, {})), "failed": arm in failed}
        if arm not in ("S", "S2"):
            base_m, base_p = med("S", column, "median"), med("S", column, "p95")
            row["R"] = row["median"] / base_m if row["median"] and base_m else None
            row["R_p95"] = row["p95"] / base_p if row["p95"] and base_p else None
            pairs = [(by_arm[arm][k][column]["median"], by_arm["S"][k][column]["median"])
                     for k in by_arm.get(arm, {}) if k in by_arm.get("S", {})]
            row["faster_rounds"] = sum(1 for a, b in pairs if a < b)
            row["pairs"] = len(pairs)
            row["p95_resolved"] = inside(f"{column}.p95")
            if row["failed"]:
                row["verdict"] = "regression"
            elif not baseline_ok or not inside(f"{column}.median"):
                row["verdict"] = "not resolved"
            elif row["runs"] < rounds:
                row["verdict"] = "incomplete"
            elif (row["R"] is not None and row["R"] > REGRESSION) or \
                    (row["p95_resolved"] and row["R_p95"] is not None and row["R_p95"] > REGRESSION):
                row["verdict"] = "regression"
            elif row["R"] is not None and row["R"] <= GAIN and row["faster_rounds"] >= GAIN_ROUNDS:
                row["verdict"] = "gain"
            else:
                row["verdict"] = "neutral"
        out["arms"][arm] = row
    return out


def fmt(value, digits=3):
    return "n/a" if value is None else f"{value:.{digits}f}"


def cmd_report(args):
    cells = {}
    for name in sorted(os.listdir(args.root)):
        if os.path.isfile(os.path.join(args.root, name, "cell.json")):
            cell, runs = read_cell(os.path.join(args.root, name))
            cells[name] = {"runs": len(runs), **judge_cell(cell, runs)}
    lines = []
    for name, c in cells.items():
        lines.append(f"### {name}\n")
        noise = ", ".join(f"{k} {fmt(v)}" for k, v in c["noise"].items())
        lines.append(f"Runs: {c['runs']}. Noise R(S2): {noise}. Odometry median "
                     f"{'resolved' if c['resolved'] else 'NOT RESOLVED'}"
                     f"{'' if c['baseline_ok'] else ' (S or S2 failed or incomplete)'}. Void: {len(c['void'])}.\n")
        lines.append("| Arm | Column | Median of medians [ms] | Median of p95 [ms] | R | R p95 | Faster rounds | Verdict |")
        lines.append("|---|---|---|---|---|---|---|---|")
        for arm, row in c["arms"].items():
            lines.append(f"| {arm} | {row['column']} | {fmt(row['median'])} | {fmt(row['p95'])} | {fmt(row.get('R'))} | "
                         f"{fmt(row.get('R_p95'))} | {row.get('faster_rounds', '')}{'/' + str(row['pairs']) if 'pairs' in row else ''} | "
                         f"{row.get('verdict', '')}{' (failed run)' if row['failed'] else ''}"
                         f"{' (p95 noise outside the band)' if row.get('p95_resolved') is False else ''} |")
        for v in c["void"]:
            lines.append(f"\n- void {v['run']}: {v['reason']}")
        lines.append("")
    text = "\n".join(lines)
    if args.out:
        open(args.out + ".md", "w").write(text)
        json.dump(cells, open(args.out + ".json", "w"), indent=2)
    else:
        print(text)
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="cmd", required=True)
    run = sub.add_parser("run")
    run.add_argument("--name", required=True, help="data label of the cell, e.g. synthetic or room")
    for key in ("--data", "--map", "--config", "--gt", "--out"):
        run.add_argument(key, required=True)
    run.add_argument("--init-pose", nargs=7, required=True)
    run.add_argument("--backend", choices=("cpu", "gpu"), required=True)
    run.add_argument("--load", choices=("quiet", "loaded"), required=True)
    run.add_argument("--rounds", type=int, default=5)
    run.add_argument("--eval-args", default="")
    run.add_argument("--replay", default="/ws/build/core/tools/glim_localization_replay")
    run.add_argument("--evaluate", default=os.path.join(REPO, "scripts", "evaluate.py"))
    run.add_argument("--load-limit", type=float, default=1.0)
    run.add_argument("--load-wait", type=float, default=300.0)
    run.add_argument("--loops", type=int, default=len(os.sched_getaffinity(0)))
    run.add_argument("--loop-lead", type=float, default=5.0)
    run.add_argument("--print", action="store_true", help="print the plan, run nothing")
    report = sub.add_parser("report")
    report.add_argument("root")
    report.add_argument("--out")
    args = parser.parse_args(argv)
    if args.cmd == "run" and args.rounds < 1:
        parser.error("--rounds must be at least 1")
    return cmd_run(args) if args.cmd == "run" else cmd_report(args)


if __name__ == "__main__":
    sys.exit(main())
