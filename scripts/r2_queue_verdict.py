#!/usr/bin/env python3
"""Verdict of the queue bound run (max_queued_frames 5) on real data: per-run files to a verdict JSON.

The rule (cells, void runs, guards, pass lines P1 to P4, the judged statuses) is fixed before the run
(the second queue-bound rule of the issue on the queue bound); the lines are the named constants below and must
not move afterwards. Pure Python, no ROS and no numpy.

Input: ROOT holds one directory per run (any name), each with these three files.
  status.csv  header: stamp,state,pose_age,input_backlog_drops,processing_time,reset_count,first_pose_wait_drops,
              clock_seen
              one row per ~/status message; stamp in seconds; state is TRACKING, LOST, ...;
              pose_age in sim seconds; input_backlog_drops is the node's running count; reset_count is the
              node's running count of resets; first_pose_wait_drops (int) is above 0 on the status of a frame
              dropped while waiting for the first pose; clock_seen [s] is the last /clock value the recorder had seen
              when it received the status (NaN before the first /clock message).
  pose.csv    header: stamp,x,y,z,qx,qy,qz,qw   one row per ~/pose message
  run.json    cell (U1, B1, UL, BL, UL8 or BL8), rate, bound, run_index (1 to 3), attempt (1 or 2),
              scans_played, scans_received, scans_with_pose, final_state (last status),
              scans_received_source (stopping_line, diagnostics or none), harness_failed (optional bool),
              clock_end (the last /clock value of the run, null if none was received),
              stopping_summary (the numbers of the node's stopping line, among them without_gyro; null without it),
              active_before_play (bool), stopping_summary_status_count (clouds minus backlog drops),
              pose_age_max (/diagnostics), load1 (1-min load)
              Keys a failed run may lack are read with safe defaults (never a KeyError).
Output: the verdict JSON (--out, and on stdout). Exit code 0 pass, 1 fail, 2 undetermined.

Choices the rule text must state:
  - Frame statuses are all rows minus each row whose reset_count differs from the previous row's (0 before the
    first row; that row is the reset status). A frame dropped while waiting for the first pose was received and
    is in clouds, not in backlog; its wait row is its only status and stays in the count. P2 compares this count
    with stopping_summary_status_count. Missing reset_count or a missing summary: the check fails (the run is not
    void). The count is known to be put off by an extra status from publish_lost() (LOST, which fails P3 anyway)
    and by a cloud the TimeKeeper rejected (it has no status).
  - Void runs also include: scans_received_source "none" or scans_received null (scans_received_unknown), and
    harness_failed true.
  - Only finite pose_age values of judged statuses are read (P2, G-load, reported ages, predictions). A status is
    judged for its age iff its clock_seen is finite and at most clock_end - JUDGED_MARGIN_S (exactly the limit is
    judged; NaN is not). After the player ends /clock stops and a later status reads the stopped clock: its age is
    too small. The ages of the frames the node works off after the player ends are not judged in any cell.
  - A P2 window without a finite judged age fails P2, and so does a BL run with fewer than P2_MIN_AGES judged
    finite ages in the P2 window (from COMPARE_FROM_S after the first pose; the ages before it do not count). G-load takes the maximum
    finite age over the judged statuses of each UL run; with none it fails.
  - Clock guard: a finite pose_age below 0 or above AGE_CLOCK_MAX_S (exactly 0 and exactly the limit pass) in any
    valid run means the age mixes two time bases (header stamp against the node clock). The result is
    undetermined with the reason clock_mismatch, decided first, over all rows, before any age is read. NaN is
    ignored.
  - A valid run without a clock_seen column or with a null clock_end makes the result undetermined with the
    reason clock_unobserved (after the clock guard).
  - P4 (separate from "5 is a sound starting value", which is P1, P2 and P3): in every valid run of every cell
    the stopping summary has without_gyro 0. 1 fails; a missing summary or a missing without_gyro fails. Neither
    voids the run. P1, P3, P4 and the drop and status counts of P2 read the whole run, not the judged statuses.
    P4 reads no age, so it is reported also when the result is undetermined for clock_mismatch or clock_unobserved.
    Its statement is undetermined, before pass or fail, when a cell needed for the verdict lacks its
    RUNS_PER_CELL valid runs (the verdict is undetermined then too).
  - A run with no status or no pose is a valid run; it fails the lines it cannot meet (no status:
    no drop count and no final state). It is not void.
  - P2 "from 3 s on" counts from the first pose stamp of the run, as the reference comparison does. No pose: P2 fails.
  - A run is LOST if any status row is LOST or its final_state is LOST (G-load, P1, P3).
  - The P2 limit is scaled by rate/4 at the fallback (4.0 s at 8x).
  - The pose error is the maximum over the common stamps, with no minimum count; zero common stamps fails P1/P3.
Usage: r2_queue_verdict.py ROOT [--out verdict.json]
"""
import argparse
import csv
import glob
import json
import math
import os
import sys

# ---- the lines of the rule ---------------------------------------------------------------------------
SCANS_EXPECTED = 302            # fewer scans played: void run
MAX_NOT_RECEIVED = 0.02         # more than this share of played scans not received: void run
MAX_ATTEMPTS = 2                # one rerun per run index; both are reported
RUNS_PER_CELL = 3
COMPARE_FROM_S = 3.0            # poses compared from this long after the first pose
NOISE_TRANS_M = 0.05            # G-noise, and P1
NOISE_ROT_DEG = 0.5
LOAD_AGE_MIN_S = 2.0            # G-load: the maximum finite pose_age over the judged statuses of each UL run, at least
JUDGED_MARGIN_S = 1.0           # a status is judged for its age iff clock_seen <= clock_end - this
P2_MIN_AGES = 50                # a BL run with fewer judged finite ages fails P2
P4_WITHOUT_GYRO = 0             # without_gyro of the stopping summary of every valid run
FALLBACK_RATE = 8.0             # the single fallback, decided from UL alone
P1_POSE_SLACK = 1               # scans with a pose at least received minus this
P2_AGE_MAX_S = 2.0              # at 4x; from COMPARE_FROM_S on. Scaled by rate / P2_RATE at the fallback rate
P2_RATE = 4.0
P3_TRANS_M = 0.10
P3_ROT_DEG = 1.0
CELLS = {"U1": (0, 1.0), "B1": (5, 1.0), "UL": (0, 4.0), "BL": (5, 4.0),
         "UL8": (0, FALLBACK_RATE), "BL8": (5, FALLBACK_RATE)}
AGE_CLOCK_MAX_S = 1e6           # a finite pose_age of a valid run outside [0, this] means two time bases: undetermined
# reported only (the predictions), never judged
PRED_B1_AGE_MAX_S = 0.2         # all ages: judged statuses only
PRED_UL_AGE_MAX_S = (5.0, 25.0)
PRED_UL_POSE_SLACK = 2          # scans with a pose at least received minus this
PRED_BL_AGE_MAX_S = (0.5, 1.3)
PRED_BL_MIN_AGES = 100
PRED_BL_DROPPED = (0.15, 0.50)


def read_csv(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def load_run(d):
    run = json.load(open(os.path.join(d, "run.json")))
    run["dir"] = d
    for k, v in (("cell", ""), ("run_index", 0), ("attempt", 1), ("scans_played", 0), ("active_before_play", False),
                 ("scans_received", None), ("scans_received_source", None), ("scans_with_pose", 0),
                 ("final_state", None), ("stopping_summary_status_count", None), ("harness_failed", False)):
        run.setdefault(k, v)
    with open(os.path.join(d, "status.csv"), newline="") as f:
        reader = csv.DictReader(f)
        st = list(reader)
        run["clock_column"] = "clock_seen" in (reader.fieldnames or [])
    run.setdefault("clock_end", None)
    run.setdefault("stopping_summary", None)
    run["status"] = [dict(stamp=float(r["stamp"]), state=r["state"], age=float(r["pose_age"]),
                          clock_seen=float(r["clock_seen"]) if r.get("clock_seen") not in (None, "") else math.nan,
                          drops=int(float(r["input_backlog_drops"])),
                          reset=int(float(r["reset_count"])) if r.get("reset_count") not in (None, "") else None,
                          wait=int(float(r["first_pose_wait_drops"])) if r.get("first_pose_wait_drops") not in (None, "") else None)
                     for r in st]
    run["pose"] = {round(float(r["stamp"]) * 1e6): [float(r[k]) for k in ("x", "y", "z", "qx", "qy", "qz", "qw")]
                   for r in read_csv(os.path.join(d, "pose.csv"))}
    return run


def void_reasons(run):
    out = []
    if run.get("harness_failed"):
        out.append("harness_failed")
    if not run.get("active_before_play"):
        out.append("node_not_active_before_play")
    played, received = run.get("scans_played") or 0, run.get("scans_received")
    if played < SCANS_EXPECTED:
        out.append("fewer_scans_played")
    if received is None or run.get("scans_received_source") == "none":
        out.append("scans_received_unknown")
    elif played - received > MAX_NOT_RECEIVED * played:
        out.append("scans_not_received")
    return out


def pose_error(run, ref):
    """Max translation (m) and rotation (deg) error at equal stamps, from COMPARE_FROM_S after the first pose."""
    if not run["pose"] or not ref["pose"]:
        return None
    t0 = max(min(run["pose"]), min(ref["pose"])) + COMPARE_FROM_S * 1e6
    common = [k for k in run["pose"] if k in ref["pose"] and k >= t0]
    if not common:
        return None
    dt = dr = 0.0
    for k in common:
        a, b = run["pose"][k], ref["pose"][k]
        dt = max(dt, math.dist(a[:3], b[:3]))
        na, nb = math.hypot(*a[3:]), math.hypot(*b[3:])
        dot = abs(sum(x * y for x, y in zip(a[3:], b[3:]))) / (na * nb)
        dr = max(dr, math.degrees(2 * math.acos(min(1.0, dot))))
    return {"trans_m": dt, "rot_deg": dr, "n": len(common)}


def within(err, trans, rot):
    return err is not None and err["trans_m"] <= trans and err["rot_deg"] <= rot


def lost(run):
    return run["final_state"] == "LOST" or any(s["state"] == "LOST" for s in run["status"])


def final_drops(run):
    return run["status"][-1]["drops"] if run["status"] else None


def tracking_end(run):
    return bool(run["status"]) and not lost(run) and run["final_state"] == "TRACKING"


def finite(x):
    return [a for a in x if math.isfinite(a)]


def judged(run, s):
    """Whether the status s is judged for its age: clock_seen finite and at most clock_end - JUDGED_MARGIN_S."""
    end = run["clock_end"]
    return end is not None and math.isfinite(s["clock_seen"]) and s["clock_seen"] <= end - JUDGED_MARGIN_S


def judged_ages(run):
    """Finite ages of the judged statuses of the whole run."""
    return finite(s["age"] for s in run["status"] if judged(run, s))


def late_ages(run):
    """Finite ages of the judged statuses from COMPARE_FROM_S after the first pose; empty without a pose."""
    if not run["pose"]:
        return []
    t0 = (min(run["pose"]) + COMPARE_FROM_S * 1e6) / 1e6
    return finite(s["age"] for s in run["status"] if s["stamp"] >= t0 and judged(run, s))


def load_age(run):
    """Maximum finite age over the judged statuses; -inf (fails G-load) with none."""
    a = judged_ages(run)
    return max(a) if a else -math.inf


def gyro_ok(run):
    """P4 for one run: the stopping summary counts P4_WITHOUT_GYRO frames without gyro. A missing summary fails."""
    summary = run.get("stopping_summary")
    return isinstance(summary, dict) and summary.get("without_gyro") == P4_WITHOUT_GYRO


def select_valid(runs):
    """Per run index the first valid attempt (at most MAX_ATTEMPTS); all attempts are listed."""
    by = {}
    for r in sorted(runs, key=lambda r: (r["run_index"], r["attempt"])):
        by.setdefault(r["run_index"], []).append(r)
    valid, listing = {}, []
    for i, rs in sorted(by.items()):
        for r in rs:
            v = void_reasons(r) if r["attempt"] <= MAX_ATTEMPTS else ["attempt_beyond_one_rerun"]
            listing.append({"run_index": i, "attempt": r["attempt"], "void": v, "dir": r["dir"]})
            if not v and i not in valid:
                valid[i] = r
    ok = all(i in valid for i in range(1, RUNS_PER_CELL + 1))
    return {i: valid[i] for i in valid if i <= RUNS_PER_CELL}, ok, listing


def p2_limit(rate):
    return P2_AGE_MAX_S * rate / P2_RATE


def check_p1(run, ref):
    err = pose_error(run, ref)
    c = {"drops_zero": final_drops(run) == 0 and bool(run["status"]), "tracking_end": tracking_end(run),
         "poses_complete": run["scans_with_pose"] >= run["scans_received"] - P1_POSE_SLACK,
         "pose_within": within(err, NOISE_TRANS_M, NOISE_ROT_DEG)}
    return {"checks": c, "pass": all(c.values()), "error": err}


def frame_status_count(run):
    """Statuses of frames: rows minus reset rows (wait rows stay); None without the reset column."""
    if any(s["reset"] is None for s in run["status"]):
        return None
    n, prev = 0, 0
    for s in run["status"]:
        if s["reset"] == prev:
            n += 1
        prev = s["reset"]
    return n


def p4_report(cells, missing):
    """P4 over the valid runs of every cell; undetermined when a needed cell lacks its valid runs."""
    runs = {n: {i: gyro_ok(r) for i, r in c["valid"].items()} for n, c in cells.items() if c["valid"]}
    ok = bool(runs) and all(all(v.values()) for v in runs.values())
    return {"runs": runs, "pass": ok}, ("undetermined" if missing or not runs else "pass" if ok else "fail")


def check_p2(run, limit):
    ages = late_ages(run)
    c = {"drops_above_zero": bool(run["status"]) and final_drops(run) > 0,
         "age_bounded": bool(ages) and max(ages) <= limit,
         "ages_enough": len(ages) >= P2_MIN_AGES,
         "status_count_matches": run["stopping_summary_status_count"] is not None
         and frame_status_count(run) == run["stopping_summary_status_count"]}
    return {"checks": c, "pass": all(c.values()), "age_max_from_3s": max(ages) if ages else None}


def check_p3(run, ref):
    err = pose_error(run, ref)
    c = {"tracking_end": tracking_end(run), "pose_within": within(err, P3_TRANS_M, P3_ROT_DEG)}
    return {"checks": c, "pass": all(c.values()), "error": err}


def reported(cell, run):
    ages = judged_ages(run)
    rec = {"scans_received": run["scans_received"], "scans_with_pose": run["scans_with_pose"],
           "drops": final_drops(run), "age_max": max(ages) if ages else None, "age_final": ages[-1] if ages else None,
           "judged_ages": len(ages), "window_ages": len(late_ages(run)), "without_gyro": (run.get("stopping_summary") or {}).get("without_gyro"),
           "pose_age_max_diag": run.get("pose_age_max"), "load1": run.get("load1")}
    n = run["scans_received"] or 1
    rec["processed_share"] = run["scans_with_pose"] / n
    rec["dropped_share"] = (rec["drops"] or 0) / n
    if rec["age_max"] is None:
        rec["prediction_ok"] = False
    elif cell == "B1":
        rec["prediction_ok"] = rec["drops"] == 0 and rec["age_max"] < PRED_B1_AGE_MAX_S
    elif cell.startswith("UL"):
        rec["prediction_ok"] = (PRED_UL_AGE_MAX_S[0] <= rec["age_max"] <= PRED_UL_AGE_MAX_S[1]
                                and rec["without_gyro"] == P4_WITHOUT_GYRO
                                and run["scans_with_pose"] >= (run["scans_received"] or 0) - PRED_UL_POSE_SLACK)
    elif cell.startswith("BL"):
        rec["prediction_ok"] = (PRED_BL_AGE_MAX_S[0] <= rec["age_max"] <= PRED_BL_AGE_MAX_S[1]
                                and rec["window_ages"] >= PRED_BL_MIN_AGES
                                and PRED_BL_DROPPED[0] <= rec["dropped_share"] <= PRED_BL_DROPPED[1])
    return rec


def build_verdict(runs):
    cells, reasons = {}, []
    for name in CELLS:
        valid, ok, listing = select_valid([r for r in runs if r["cell"] == name])
        cells[name] = {"valid": valid, "complete": ok, "runs": listing}

    def need(name):
        if not cells[name]["complete"]:
            reasons.append(f"cell_{name}_without_{RUNS_PER_CELL}_valid_runs")
        return cells[name]["complete"]

    # clock guard, then the clock observation: before any age is read by G-load or P2
    valid_runs = [r for c in cells.values() for r in c["valid"].values()]
    early = None
    if any(not 0.0 <= a <= AGE_CLOCK_MAX_S for r in valid_runs for a in finite(s["age"] for s in r["status"])):
        early = "clock_mismatch"
    elif any(not r["clock_column"] or r["clock_end"] is None for r in valid_runs):
        early = "clock_unobserved"
    if early:
        p4, p4_state = p4_report(cells, any(not cells[n]["complete"] for n in ("U1", "B1", "UL", "BL")))
        for c in cells.values():
            c["valid"] = sorted(c["valid"])
        return {"overall": "undetermined", "undetermined_reasons": [early], "guards": {}, "lines": {},
                "cells": cells, "bl_cell": "BL", "reported": {}, "p4": p4,
                "statements": {"starting_value_5_is_sound": "undetermined", "gyro_horizon_keeps_the_poses": p4_state}}

    # guards; G-load and its fallback are decided from UL alone
    guards = {}
    ref = cells["U1"]["valid"].get(1)
    u1_ok = need("U1")
    if u1_ok:
        errs = {i: pose_error(cells["U1"]["valid"][i], ref) for i in (2, 3)}
        guards["g_noise"] = {"errors": errs, "pass": all(within(e, NOISE_TRANS_M, NOISE_ROT_DEG) for e in errs.values())}
        if not guards["g_noise"]["pass"]:
            reasons.append("g_noise_failed")
    bl, rate = "BL", CELLS["BL"][1]
    if need("UL"):
        ul_runs = cells["UL"]["valid"].values()
        guards["g_load"] = {"ages": {r["run_index"]: load_age(r) for r in ul_runs},  # -inf: no finite age
                            "lost": any(lost(r) for r in ul_runs),
                            "age_ok": all(load_age(r) >= LOAD_AGE_MIN_S for r in ul_runs)}
        if guards["g_load"]["lost"]:
            reasons.append("g_load_ul_lost")
        elif not guards["g_load"]["age_ok"]:
            guards["g_load"]["fallback"] = True
            bl, rate = "BL8", FALLBACK_RATE
            if need("UL8"):
                r8 = cells["UL8"]["valid"].values()
                guards["g_load_fallback"] = {"ages": {r["run_index"]: load_age(r) for r in r8},
                                             "lost": any(lost(r) for r in r8),
                                             "age_ok": all(load_age(r) >= LOAD_AGE_MIN_S for r in r8)}
                if guards["g_load_fallback"]["lost"] or not guards["g_load_fallback"]["age_ok"]:
                    reasons.append("g_load_failed_at_fallback")
        g = guards["g_load"]
        g["pass"] = not g["lost"] and (g["age_ok"] or (guards.get("g_load_fallback", {}).get("age_ok", False)
                                                      and not guards["g_load_fallback"]["lost"]))
    b1_ok, bl_ok = need("B1"), need(bl)

    lines = {}
    if ref is not None and b1_ok:
        res = {i: check_p1(r, ref) for i, r in cells["B1"]["valid"].items()}
        lines["P1"] = {"runs": res, "pass": all(x["pass"] for x in res.values())}
    if bl_ok:
        if ref is not None:
            res = {i: check_p3(r, ref) for i, r in cells[bl]["valid"].items()}
            lines["P3"] = {"runs": res, "pass": all(x["pass"] for x in res.values())}
        res = {i: check_p2(r, p2_limit(rate)) for i, r in cells[bl]["valid"].items()}
        lines["P2"] = {"runs": res, "pass": all(x["pass"] for x in res.values()), "age_limit_s": p2_limit(rate)}

    p4, p4_state = p4_report(cells, any(r.startswith("cell_") for r in reasons))
    rep = {n: {i: reported(n, r) for i, r in c["valid"].items()} for n, c in cells.items() if c["valid"]}
    if reasons or len(lines) < 3:
        overall = "undetermined"
    else:
        overall = "pass" if all(v["pass"] for v in lines.values()) else "fail"
    for c in cells.values():
        c["valid"] = sorted(c["valid"])
    # two statements, never merged: P1 to P3 for "5 is a sound starting value", P4 for the 30 s gyro horizon
    statements = {"starting_value_5_is_sound": overall,
                  "gyro_horizon_keeps_the_poses": p4_state}
    return {"overall": overall, "undetermined_reasons": reasons, "guards": guards, "lines": lines,
            "cells": cells, "bl_cell": bl, "reported": rep, "p4": p4, "statements": statements}


def strict(x):
    """Copy of x with every non-finite float (inf, -inf, NaN) as None, so the JSON is strict."""
    if isinstance(x, float):
        return x if math.isfinite(x) else None
    if isinstance(x, dict):
        return {k: strict(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [strict(v) for v in x]
    return x


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("root")
    ap.add_argument("--out")
    a = ap.parse_args()
    runs = [load_run(os.path.dirname(p)) for p in sorted(glob.glob(os.path.join(a.root, "*", "run.json")))]
    v = build_verdict(runs)
    text = json.dumps(strict(v), indent=2, default=str, allow_nan=False)
    if a.out:
        open(a.out, "w").write(text + "\n")
    print(text)
    return {"pass": 0, "fail": 1, "undetermined": 2}[v["overall"]]


if __name__ == "__main__":
    sys.exit(main())
