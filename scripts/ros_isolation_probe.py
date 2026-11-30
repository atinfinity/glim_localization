#!/usr/bin/env python3
"""A DDS probe for scripts/check_ros_isolation.sh (see docs/build.md, "Parallel containers").

  ros_isolation_probe.py talk   --token T [--topic /iso_probe] [--seconds N]
  ros_isolation_probe.py listen --token T --expect some|none --seconds N [--min K] [--full] [--topic /iso_probe]

`talk` publishes the token as a std_msgs/String every 0.1 s, from the node `iso_talker`, for N seconds
(0 = until killed). `listen` counts the messages that carry the token for N seconds and prints one line,
`count=<n> nodes=<names of the other nodes it saw>`. `--expect some` passes with at least K messages
(default 1) and ends as soon as K are in (with `--full` it listens for the whole time and counts all);
`--expect none` passes with 0 messages and without the node
`iso_talker` in the graph, and always runs the full time. Exit 0 = the expectation held, 1 = it did not.

Runs with the system Python of the ROS 2 image (rclpy), after sourcing /opt/ros/jazzy/setup.bash.
"""
import argparse
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

TALKER_NODE = 'iso_talker'
LISTENER_NODE = 'iso_listener'


def talk(args):
    node = Node(TALKER_NODE)
    pub = node.create_publisher(String, args.topic, 10)
    msg = String()
    msg.data = args.token
    deadline = time.monotonic() + args.seconds if args.seconds > 0 else None
    while rclpy.ok() and (deadline is None or time.monotonic() < deadline):
        pub.publish(msg)
        time.sleep(0.1)
    node.destroy_node()
    return 0


def listen(args):
    node = Node(LISTENER_NODE)
    count = 0

    def on_msg(msg):
        nonlocal count
        if msg.data == args.token:
            count += 1

    node.create_subscription(String, args.topic, on_msg, 10)
    need = args.min if args.expect == 'some' else None
    deadline = time.monotonic() + args.seconds
    while rclpy.ok() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        if need is not None and not args.full and count >= need:
            break
    seen = sorted(n for n in node.get_node_names() if n != LISTENER_NODE)
    print('count=%d nodes=%s' % (count, ','.join(seen)))
    node.destroy_node()
    if args.expect == 'some':
        return 0 if count >= need else 1
    return 0 if count == 0 and TALKER_NODE not in seen else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    sub = parser.add_subparsers(dest='mode', required=True)
    for name in ('talk', 'listen'):
        p = sub.add_parser(name)
        p.add_argument('--token', required=True)
        p.add_argument('--topic', default='/iso_probe')
        p.add_argument('--seconds', type=float, default=0.0 if name == 'talk' else 15.0)
    sub.choices['listen'].add_argument('--expect', choices=('some', 'none'), required=True)
    sub.choices['listen'].add_argument('--min', type=int, default=1)
    sub.choices['listen'].add_argument('--full', action='store_true')
    args = parser.parse_args()
    rclpy.init()
    try:
        return talk(args) if args.mode == 'talk' else listen(args)
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
