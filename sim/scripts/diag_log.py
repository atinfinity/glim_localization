#!/usr/bin/env python3
"""Log the localization status and the input count of the node over time (issue 146; read by rss_sampler.py judge-node).

  diag_log.py --out <diag.jsonl> [--ready-file <file>]

Runs next to the node until SIGINT or SIGTERM. bench_recorder.py keeps only the LAST input entry of /diagnostics and no
state, so a run of one hour has no `received` / `missing_by_stamp` per time and no LOST in it; this is a second subscriber to
the same topic, nothing of the benchmark is changed. One JSON line per entry of /diagnostics that has a "state" or a
"received" value: {"recv_ns" (CLOCK_MONOTONIC, the clock of clouds.csv), "state", "received", "missing_by_stamp"}; a value
the entry does not have is absent. rclpy only.
"""
import argparse
import json
import signal
import time


def entry_from_status(values, recv_ns):
    """The line for one DiagnosticStatus ({key: value} strings), or None when it has neither a state nor a count."""
    entry = {"recv_ns": recv_ns}
    if values.get("state"):
        entry["state"] = values["state"]
    for key in ("received", "missing_by_stamp"):
        try:
            entry[key] = int(values[key])
        except (KeyError, ValueError):
            pass
    return entry if len(entry) > 1 else None


def main():
    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.signals import SignalHandlerOptions

    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--out", required=True)
    parser.add_argument("--ready-file")
    args = parser.parse_args()
    stop = []
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.append(True))
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("diag_log")
    with open(args.out, "w") as handle:
        def on_diagnostics(msg):
            now = time.monotonic_ns()
            for status in msg.status:
                entry = entry_from_status({kv.key: kv.value for kv in status.values}, now)
                if entry is not None:
                    handle.write(json.dumps(entry) + "\n")
                    handle.flush()
        node.create_subscription(DiagnosticArray, "/diagnostics", on_diagnostics,
                                 QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=100, reliability=ReliabilityPolicy.RELIABLE))
        if args.ready_file:
            open(args.ready_file, "w").close()
        while not stop:
            rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
