#!/usr/bin/env python3
"""Record what the benchmark measures of one localization node (scripts/sim_benchmark.sh, docs/benchmark.md).

  bench_recorder.py --pid <node pid> --cloud-topic <topic> --pose-topic <topic> --out <dir> [--node-input] [--node-tiles]

Runs next to the node, in the same container (the same /proc), until SIGINT or SIGTERM, then writes:
- clouds.csv: the header stamp and the receive time of every cloud;
- poses.csv: the header stamp, the receive time and the pose of every pose message;
- traj.txt: the poses in TUM format (stamp x y z qx qy qz qw);
- resources.json: utime + stime of the node process at the first and the last cloud, VmHWM at the end,
  and VmRSS sampled at 1 Hz; with --node-input also "input" (below).
--node-input (glim_localization only) also subscribes to /diagnostics and keeps the LAST entry named
"glim_localization: input" (the node's own count of received clouds, published about once per
diagnostics_period and once more at a graceful stop). resources.json then has "input": {"received": <int>,
"missing_by_stamp": <int or null>, "entries": <number of entries seen>, "recv_ns": <receive time of the last
entry, the clock of clouds.csv>}, or "input": null when no entry arrived. Without the flag (the baseline) the
key is absent, and without an entry it is null: in both cases the count is UNKNOWN, never 0.
The count is complete if an entry arrived after the last cloud (recv_ns greater than the last receive time of
clouds.csv); a reader that needs that must test it and call the count unknown otherwise. It normally holds,
because the recorder stops 3 s after the player and an entry comes every 1 s of wall time; it does not hold if
the node stalled for about 2 s or more, exited, or diagnostics_period is about 3 s or more. The count is not
a proof of anything about the transport.
Receive times are CLOCK_MONOTONIC in ns. The cloud subscription is raw and only the stamp is parsed from
the CDR bytes, so the recorder never deserializes the points. Latency and the other numbers are computed
from these files by scripts/compare_methods.py. rclpy only.
"""
import argparse
import json
import os
import signal
import struct
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import PointCloud2


def cdr_stamp_ns(data):
    """The header stamp of a serialized message whose first field is a std_msgs/Header."""
    # 4-byte encapsulation header (byte 1: 0 big endian, 1 little endian), then int32 sec, uint32 nanosec.
    order = "<" if data[1] & 1 else ">"
    sec, nanosec = struct.unpack_from(order + "iI", data, 4)
    return sec * 1000000000 + nanosec


INPUT_ENTRY = "glim_localization: input"
DIAGNOSTICS_TOPIC = "/diagnostics"


def input_from_status(name, values):
    """The received count of an entry of /diagnostics, or None when it is not the input entry or malformed.

    values: {key: value} strings of DiagnosticStatus.values. A missing or non-numeric "received" is None
    (unknown), never 0.
    """
    if name != INPUT_ENTRY:
        return None
    try:
        received = int(values["received"])
    except (KeyError, ValueError):
        return None
    if received < 0:
        return None
    try:
        missing = int(values["missing_by_stamp"])
    except (KeyError, ValueError):
        missing = None
    return {"received": received, "missing_by_stamp": missing}


class InputCount:
    """The last input entry seen, the number of entries and the receive time of the last one."""

    def __init__(self):
        self.last = None
        self.entries = 0

    def add(self, name, values, recv_ns):
        found = input_from_status(name, values)
        if found is not None:
            self.last = dict(found, recv_ns=recv_ns)
            self.entries += 1

    def result(self):
        """The value of "input" in resources.json: None (unknown, never 0) when no entry arrived."""
        return None if self.last is None else dict(self.last, entries=self.entries)


def tiles_from_status(values):
    """The number of map tiles used by the frame of a localization entry of /diagnostics (about once per second), or
    None: no such entry, malformed, or 0 (no frame was matched with the map)."""
    try:
        return int(values["num_tiles"]) or None
    except (KeyError, TypeError, ValueError):
        return None


def tiles_result(tiles):
    """The value of "tiles" in resources.json: None (unknown, never 0) without a sample."""
    tiles = sorted(tiles)
    return {"samples": len(tiles), "min": tiles[0], "median": tiles[len(tiles) // 2], "max": tiles[-1]} if tiles else None


def cpu_ticks(pid):
    with open(f"/proc/{pid}/stat") as handle:
        fields = handle.read().rsplit(")", 1)[1].split()
    return int(fields[11]) + int(fields[12])  # utime, stime (fields 14 and 15 of proc(5))


def status_kb(pid, key):
    with open(f"/proc/{pid}/status") as handle:
        for line in handle:
            if line.startswith(key + ":"):
                return int(line.split()[1])
    return None


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--pid", type=int, required=True, help="the node process")
    parser.add_argument("--cloud-topic", required=True)
    parser.add_argument("--pose-topic", required=True, help="geometry_msgs/PoseWithCovarianceStamped")
    parser.add_argument("--out", required=True)
    parser.add_argument("--node-input", action="store_true",
                        help="record the received count of the node's /diagnostics entry (glim_localization)")
    parser.add_argument("--node-tiles", action="store_true",
                        help="record the map tiles used per frame, sampled from /diagnostics (with --node-input)")
    parser.add_argument("--ready-file", help="created once the subscriptions exist")
    args = parser.parse_args()

    stop = []
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.append(True))
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("bench_recorder")

    clouds = []  # (stamp_ns, recv_ns)
    poses = []  # (stamp_ns, recv_ns, x, y, z, qx, qy, qz, qw)
    cpu = {}
    rss = []
    node_input = InputCount()
    tiles = []

    def on_cloud(data):
        now = time.monotonic_ns()
        clouds.append((cdr_stamp_ns(data), now))
        try:
            ticks = cpu_ticks(args.pid)
        except OSError:
            return
        cpu.setdefault("first", (now, ticks))
        cpu["last"] = (now, ticks)

    def on_pose(msg):
        now = time.monotonic_ns()
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        poses.append((msg.header.stamp.sec * 1000000000 + msg.header.stamp.nanosec, now,
                      p.x, p.y, p.z, q.x, q.y, q.z, q.w))

    def on_diagnostics(msg):
        now = time.monotonic_ns()
        for status in msg.status:
            values = {kv.key: kv.value for kv in status.values}
            node_input.add(status.name, values, now)
            if tiles_from_status(values) is not None:
                tiles.append(tiles_from_status(values))

    def sample_rss():
        try:
            rss.append((time.monotonic_ns(), status_kb(args.pid, "VmRSS")))
        except OSError:
            pass

    # Reliable (the player publishes reliable, sim/config/bench_play_qos.yaml) and deep queues, so that the
    # recorder sees every cloud of the bag: a cloud that the node's own best effort subscription drops then
    # counts as a scan without a pose.
    cloud_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=50, reliability=ReliabilityPolicy.RELIABLE)
    pose_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1000, reliability=ReliabilityPolicy.RELIABLE)
    node.create_subscription(PointCloud2, args.cloud_topic, on_cloud, cloud_qos, raw=True)
    node.create_subscription(PoseWithCovarianceStamped, args.pose_topic, on_pose, pose_qos)
    if args.node_input:
        node.create_subscription(DiagnosticArray, DIAGNOSTICS_TOPIC, on_diagnostics,
                                 QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=100,
                                            reliability=ReliabilityPolicy.RELIABLE))
    node.create_timer(1.0, sample_rss)
    sample_rss()
    if args.ready_file:
        open(args.ready_file, "w").close()

    while not stop:
        rclpy.spin_once(node, timeout_sec=0.1)

    os.makedirs(args.out, exist_ok=True)
    hwm = None
    try:
        hwm = status_kb(args.pid, "VmHWM")
    except OSError:
        pass
    with open(os.path.join(args.out, "clouds.csv"), "w") as handle:
        handle.write("stamp_ns,recv_ns\n")
        handle.writelines(f"{s},{r}\n" for s, r in clouds)
    with open(os.path.join(args.out, "poses.csv"), "w") as handle:
        handle.write("stamp_ns,recv_ns,x,y,z,qx,qy,qz,qw\n")
        handle.writelines(",".join([str(p[0]), str(p[1])] + [repr(v) for v in p[2:]]) + "\n" for p in poses)
    with open(os.path.join(args.out, "traj.txt"), "w") as handle:
        handle.writelines(f"{p[0] * 1e-9:.9f} " + " ".join(f"{v:.9f}" for v in p[2:]) + "\n" for p in poses)
    resources = {
        "pid": args.pid,
        "clk_tck": os.sysconf("SC_CLK_TCK"),
        "cpu_first": cpu.get("first"),  # [recv_ns, utime + stime ticks] at the first cloud
        "cpu_last": cpu.get("last"),
        "vm_hwm_kb": hwm,
        "rss_kb": rss,  # [monotonic ns, VmRSS kB] at 1 Hz
    }
    if args.node_input:  # without the flag the key is absent: unknown
        resources["input"] = node_input.result()
    if args.node_tiles:
        resources["tiles"] = tiles_result(tiles)
    with open(os.path.join(args.out, "resources.json"), "w") as handle:
        json.dump(resources, handle)
    node.destroy_node()
    rclpy.shutdown()
    print(f"bench_recorder: {len(clouds)} clouds, {len(poses)} poses, VmHWM {hwm} kB")


if __name__ == "__main__":
    main()
