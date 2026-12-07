#!/usr/bin/env python3
"""Record one run of the R2 input queue bound (scripts/r2_queue_run.sh).

  queue_recorder.py bag-info <bag> <points topic> <start offset s>
  queue_recorder.py record --out <dir> --meta <json> --node-log <file> [--last-stamp <s>] [--done-file <file>]
                           [--progress-file <file>] [--ready-file <file>] [--node <name>]

bag-info prints one JSON line about the part of the bag the player plays from the start offset (the log time
of the first message of the bag plus the offset, as `ros2 bag play --start-offset`): "scans" (point clouds in it),
"first_stamp" and "last_stamp" (header stamps [s]).

record runs until SIGINT or SIGTERM and writes to <dir>:
- status.csv, one row per message of ~/status, 8 columns: stamp [s], state (INITIALIZING, TRACKING, DEGRADED or LOST),
  pose_age [s] (nan for a status without a paired frame), input_backlog_drops, processing_time [s], reset_count,
  first_pose_wait_drops (the last two as the message has them) and clock_seen [s] (the last /clock value the
  recorder had seen when the status arrived; nan before the first /clock message; the player's clock stops when
  the player ends, so a status published after that reads a stopped clock and its pose_age is too small: the
  verdict judges a status for its age only if clock_seen <= clock_end - 1.0). To count the statuses of frames, drop each row whose
  reset_count differs from that of the previous row (0 before the first row): it is the status of a reset. A row
  with first_pose_wait_drops above 0 is the status of a received frame (dropped while waiting for the first pose),
  which clouds counts, so it stays. The rest equals clouds minus backlog drops of the stopping line
  (stopping_summary_status_count) only for a run without LOST and without silent drops. The silent drops are a stamp
  below min_stamp, a DROP while lost and DROP_KEEP, sparse or rejected init frames, and the TimeKeeper rejects (no
  status); publish_lost() re-publishes a status that this count takes for a frame status;
- pose.csv: stamp, x, y, z, qx, qy, qz, qw of every message of ~/pose;
- run.json: the --meta fields as they are, plus the numbers below.
--done-file is created once a status has a stamp at or after --last-stamp (the queue is drained: the last scan
was estimated); a scan dropped by the bound gets no status, so the caller also needs a quiet-time rule.

run.json (written at the stop; the node log is read then, so stop the node first):
  scans_received            "point clouds" of the node's stopping line in the log, else the last
                            "glim_localization: input" received count of /diagnostics, else 0 (never null);
                            scans_received_source says which: stopping_line, diagnostics or none
  harness_failed            true when the harness stopped before it wrote its fields (then scans_played is 0): void
  scans_with_pose           rows of pose.csv
  final_state               state of the last row of status.csv, null without one
  clock_end                 the last /clock value of the run, null if no /clock message was received
  pose_age_max              the largest "pose_age_max" value of /diagnostics (nan is skipped), null without one
  status_count              rows of status.csv
  stopping_summary_status_count
                            point clouds received minus the frames dropped by the input backlog: the statuses the
                            node's stopping line implies. Only the backlog drop suppresses a status; the drops
                            without gyro, unpaired and stale lose only the pose. Statuses of a reset or of a
                            frame dropped while waiting for the first pose come on top. Null without the line.
  stopping_summary          the numbers of the line: imu, clouds, without_gyro, unpaired, stale, backlog, tf_failures
"drain" (in the meta) is last_stamp when a status stamp reached the header stamp of the last scan; it shows quiet
when the status stamp differs from the header stamp (a point time offset or a rewritten stamp), though the queue
drained. scans_played is the bag's count from the start offset, assumed from the exit 0 of the player, not measured.
The meta fields (cell, player_qos: {path, sha256} of the player's QoS override file or null, rate, bound, run_index, attempt, scans_played, active_before_play, load1, ...) come from
the caller. rclpy only (the ROS setup of the container must be sourced).
"""
import argparse
import json
import math
import os
import re
import signal
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

STOPPING = re.compile(
    r"stopping: received (\d+) IMU samples and (\d+) point clouds \(first cloud stamp [^)]*\); "
    r"dropped frames: (\d+) without gyro, (\d+) unpaired, (\d+) stale, (\d+) by the input backlog; "
    r"(\d+) TF lookup failures")
STATE_NAMES = {0: "INITIALIZING", 1: "TRACKING", 2: "DEGRADED", 3: "LOST"}


STATUS_HEADER = ("stamp,state,pose_age,input_backlog_drops,processing_time,reset_count,first_pose_wait_drops,"
                 "clock_seen\n")


def status_row(row):
    """One line of status.csv from (stamp, state, pose_age, drops, processing_time, reset_count, wait_drops,
    clock_seen); clock_seen is nan before the first /clock message."""
    return "%.9f,%s,%r,%d,%r,%d,%d,%r\n" % row


def stopping_summary(text):
    """The numbers of the last "stopping:" line of the node log, or None."""
    found = STOPPING.findall(text)
    if not found:
        return None
    keys = ("imu", "clouds", "without_gyro", "unpaired", "stale", "backlog", "tf_failures")
    return dict(zip(keys, (int(v) for v in found[-1])))


def finite(value):
    return value is not None and not math.isnan(value) and not math.isinf(value)


def build_result(meta, status_count, pose_count, final_state, ages, input_received, log_text, clock_end=None):
    """The content of run.json from what was recorded.

    meta: the caller's fields. A meta without "scans_played" is that of a run the harness did not finish: it gets
    "harness_failed": true (the caller puts cell, rate, bound, run_index and attempt in it from the start).
    """
    result = {"harness_failed": "scans_played" not in meta, "scans_played": 0, "active_before_play": False,
              "load1": None, "final_state": None, "player_qos": None}
    result.update(meta)
    summary = stopping_summary(log_text)
    if summary:
        received, source = summary["clouds"], "stopping_line"
    elif input_received:
        received, source = input_received[-1], "diagnostics"
    else:
        received, source = 0, "none"
    finite_ages = [a for a in ages if finite(a)]
    result.update({
        "scans_received": received,
        "scans_received_source": source,
        "scans_with_pose": pose_count,
        "final_state": final_state,
        "pose_age_max": max(finite_ages) if finite_ages else None,
        "status_count": status_count,
        "clock_end": clock_end,
        "stopping_summary": summary,
        # Only the backlog drop suppresses a status; the other drops (without gyro, unpaired, stale) drop only the pose
        "stopping_summary_status_count": None if summary is None else summary["clouds"] - summary["backlog"],
    })
    return result


def bag_info(bag, topic, offset):
    import rosbag2_py
    from bench_recorder import cdr_stamp_ns  # imports rclpy: only here, so that the module loads without ROS
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id=""), rosbag2_py.ConverterOptions("", ""))
    start_ns = reader.get_metadata().starting_time.nanoseconds + int(round(offset * 1e9))
    reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    stamps = []
    while reader.has_next():
        _, data, t_ns = reader.read_next()
        if t_ns >= start_ns:
            stamps.append(cdr_stamp_ns(data))
    if not stamps:
        raise SystemExit(f"no message of {topic} from the start offset {offset} s")
    return {"scans": len(stamps), "first_stamp": stamps[0] * 1e-9, "last_stamp": stamps[-1] * 1e-9}


def record(args):
    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from glim_localization_msgs.msg import LocalizationStatus
    from rosgraph_msgs.msg import Clock
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.signals import SignalHandlerOptions

    stop = []
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.append(True))
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("queue_recorder")
    statuses, poses, ages, input_received = [], [], [], []
    done = []
    clock = []  # the last /clock value (a list, for the closures)

    def on_status(msg):
        if args.progress_file:
            open(args.progress_file, "w").close()
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        statuses.append((stamp, STATE_NAMES.get(msg.state, str(msg.state)), msg.pose_age,
                         msg.input_backlog_drops, msg.processing_time, msg.reset_count, msg.first_pose_wait_drops,
                         clock[0] if clock else math.nan))
        if args.last_stamp is not None and not done and stamp >= args.last_stamp - 1e-6 and msg.pose_age == msg.pose_age:
            done.append(True)
            if args.done_file:
                open(args.done_file, "w").close()

    def on_clock(msg):
        clock[:] = [msg.clock.sec + msg.clock.nanosec * 1e-9]

    def on_pose(msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        poses.append((msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, p.x, p.y, p.z, q.x, q.y, q.z, q.w))

    def on_diagnostics(msg):
        for status in msg.status:
            values = {kv.key: kv.value for kv in status.values}
            try:
                ages.append(float(values["pose_age_max"]))
            except (KeyError, ValueError):
                pass
            if status.name == "glim_localization: input":
                try:
                    input_received.append(int(values["received"]))
                except (KeyError, ValueError):
                    pass

    # Reliable and deep, so that every status and pose of the node reaches the recorder
    qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10000, reliability=ReliabilityPolicy.RELIABLE)
    node.create_subscription(LocalizationStatus, f"{args.node}/status", on_status, qos)
    node.create_subscription(PoseWithCovarianceStamped, f"{args.node}/pose", on_pose, qos)
    node.create_subscription(DiagnosticArray, "/diagnostics", on_diagnostics, qos)
    # The player publishes /clock best effort (the clock QoS), which a reliable subscription would not match
    clock_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1000, reliability=ReliabilityPolicy.BEST_EFFORT)
    node.create_subscription(Clock, "/clock", on_clock, clock_qos)
    if args.ready_file:
        open(args.ready_file, "w").close()
    while not stop:
        rclpy.spin_once(node, timeout_sec=0.1)
    # What arrived while the node stopped (its last status and /diagnostics)
    end = time.monotonic() + 0.5
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)

    os.makedirs(args.out, exist_ok=True)
    with open(os.path.join(args.out, "status.csv"), "w") as handle:
        handle.write(STATUS_HEADER)
        handle.writelines(status_row(row) for row in statuses)
    with open(os.path.join(args.out, "pose.csv"), "w") as handle:
        handle.write("stamp,x,y,z,qx,qy,qz,qw\n")
        handle.writelines("%.9f,%s\n" % (row[0], ",".join(repr(v) for v in row[1:])) for row in poses)

    with open(args.meta) as handle:
        meta = json.load(handle)
    text = ""
    if args.node_log and os.path.exists(args.node_log):
        with open(args.node_log, errors="replace") as handle:
            text = handle.read()
    result = build_result(meta, len(statuses), len(poses), statuses[-1][1] if statuses else None, ages,
                          input_received, text, clock[0] if clock else None)
    with open(os.path.join(args.out, "run.json"), "w") as handle:
        json.dump(result, handle, indent=2)
    node.destroy_node()
    rclpy.shutdown()
    print(f"queue_recorder: {len(statuses)} statuses, {len(poses)} poses, final {result['final_state']}")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="command", required=True)
    info = sub.add_parser("bag-info")
    info.add_argument("bag")
    info.add_argument("topic")
    info.add_argument("offset", type=float)
    rec = sub.add_parser("record")
    rec.add_argument("--out", required=True)
    rec.add_argument("--meta", required=True, help="JSON file with the fields the caller knows; read at the stop")
    rec.add_argument("--node-log")
    rec.add_argument("--node", default="/glim_localization")
    rec.add_argument("--last-stamp", type=float)
    rec.add_argument("--done-file")
    rec.add_argument("--progress-file", help="touched at every status (the caller measures the quiet time)")
    rec.add_argument("--ready-file")
    args = parser.parse_args()
    if args.command == "bag-info":
        print(json.dumps(bag_info(args.bag, args.topic, args.offset)))
    else:
        record(args)


if __name__ == "__main__":
    main()
