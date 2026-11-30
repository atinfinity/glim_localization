#!/usr/bin/env python3
"""Wait until the ROS graph shows the endpoints a playback needs, then resume the paused bag player.

  wait_graph.py --timeout 120 --resume --margin 2 \
      --node-log node.log --node-matched /imu --node-matched /points \
      pub:/clock:rosbag2_player sub:/os_cloud_node/imu:glim_localization sub:/clock:rviz ...

Every condition is `pub:<topic>:<node name prefix>` (the topic has a publisher of such a node) or
`sub:<topic>:<node name prefix>` (a subscription). The graph is polled until all hold or --timeout s have
passed; then the script lists what is missing and exits 1 (the run must fail: discovery was not established).
That this script sees the player says nothing about the node under test, whose discovery of the player can lag by
seconds (the graph showed the endpoints 0.5 s of data before the node's first IMU sample). Where the node reports its
own match (glim_localization_node logs "matched publishers on <topic>: N"), --node-log and --node-matched wait for
that line; a --margin of seconds is spun after it for the other direction (the player's writers match the node's
readers independently). GLIM's node logs nothing about its matches: there only the margin is left, and the start
checks of viz_probe.py verdict tell afterwards whether the node got the start of the data.
--single-publisher TOPIC (repeatable) fails when the topic has other than exactly one publisher just before the
resume: a player left over from an earlier run is a second one, and it could have satisfied the conditions.
With --resume, the paused player (`ros2 bag play --start-paused`) is resumed through /rosbag2_player/resume.
The graph shows what the nodes' own discovery sees; a QoS mismatch is not visible in it.
"""
import argparse
import os
import re
import sys
import time


def parse_condition(text):
    """'pub:/a:node' -> ('pub', '/a', 'node')."""
    kind, _, rest = text.partition(':')
    topic, _, prefix = rest.rpartition(':')
    if kind not in ('pub', 'sub') or not topic.startswith('/') or not prefix:
        raise ValueError(f'bad condition {text!r}: use pub:<topic>:<node prefix> or sub:<topic>:<node prefix>')
    return kind, topic, prefix


def unmet(conditions, endpoints):
    """The conditions without an endpoint. `endpoints(kind, topic)` returns the node names."""
    return [f'{kind}:{topic}:{prefix}' for kind, topic, prefix in conditions
            if not any(name.lstrip('/').startswith(prefix) for name in endpoints(kind, topic))]


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('conditions', nargs='*')
    parser.add_argument('--timeout', type=float, default=120.0)
    parser.add_argument('--resume', action='store_true')
    parser.add_argument('--node-log', default=None)
    parser.add_argument('--node-matched', action='append', default=[])
    parser.add_argument('--single-publisher', action='append', default=[], metavar='TOPIC')
    parser.add_argument('--margin', type=float, default=0.0)
    args = parser.parse_args()
    conditions = [parse_condition(c) for c in args.conditions]

    import rclpy
    from rclpy.node import Node
    from rosbag2_interfaces.srv import Resume

    rclpy.init()
    node = Node('bag_viz_wait')

    def endpoints(kind, topic):
        info = (node.get_publishers_info_by_topic if kind == 'pub' else node.get_subscriptions_info_by_topic)(topic)
        return [i.node_name for i in info if i.node_name != 'bag_viz_wait']

    deadline = time.monotonic() + args.timeout
    missing = unmet(conditions, endpoints)
    while missing and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
        missing = unmet(conditions, endpoints)
    if missing:
        print('wait_graph: FAIL: not discovered within %.0f s: %s' % (args.timeout, ', '.join(missing)), file=sys.stderr)
        sys.exit(1)
    print(f'wait_graph: {len(conditions)} condition(s) hold')
    for topic in args.node_matched:
        pattern = re.compile(rf'matched publishers on {re.escape(topic)}: [1-9]')
        while not (os.path.exists(args.node_log) and pattern.search(open(args.node_log).read())):
            if time.monotonic() > deadline:
                print(f'wait_graph: FAIL: the node did not log a match on {topic} within {args.timeout:.0f} s',
                      file=sys.stderr)
                sys.exit(1)
            rclpy.spin_once(node, timeout_sec=0.2)
        print(f'wait_graph: the node matched {topic}')
    margin_end = time.monotonic() + args.margin
    while time.monotonic() < margin_end:
        rclpy.spin_once(node, timeout_sec=0.1)
    for topic in args.single_publisher:  # a player left over from an earlier run could satisfy the conditions
        names = endpoints('pub', topic)
        if len(names) != 1:
            print(f'wait_graph: FAIL: {topic} has {len(names)} publishers ({", ".join(names)}), need exactly 1',
                  file=sys.stderr)
            sys.exit(1)
    if args.resume:
        client = node.create_client(Resume, '/rosbag2_player/resume')
        if not client.wait_for_service(timeout_sec=max(1.0, deadline - time.monotonic())):
            print('wait_graph: FAIL: no /rosbag2_player/resume service', file=sys.stderr)
            sys.exit(1)
        future = client.call_async(Resume.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
        if not future.done():
            print('wait_graph: FAIL: the resume call did not return', file=sys.stderr)
            sys.exit(1)
        print('wait_graph: resumed the player')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
