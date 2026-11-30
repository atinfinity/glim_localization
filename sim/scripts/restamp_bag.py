#!/usr/bin/env python3
"""Copy a sim_eval bag with the log time of every message set to its header stamp.

  restamp_bag.py <bag> <out bag> [--not-before-topic <topic>]

record.sh records faster than real time, so the log times of its bag are wall times of the recorder
while the header stamps are simulation time from 0. `ros2 bag play --clock` publishes /clock from the
log time; after this copy, /clock, the header stamps and use_sim_time nodes agree. Every topic of the
bag has a std_msgs/Header, except a headerless /tf_static, which is written at the first stamp (a headerless
message on another topic fails). The output is MCAP. The input storage (mcap or sqlite3) is read from the
metadata.yaml of the bag, mcap when there is none.

With --not-before-topic T, the header-stamped messages older than the first stamp of topic T are left out
(a real bag may start the LiDAR 0.1 s before the first IMU sample; a localizer cannot use those frames).
The number left out is printed. Without the option every message is copied.
"""
import argparse
import os
import sys

HEADERLESS_OK = ('/tf_static',)  # the only topic that may have messages without a header


def storage_of(bag):
    """The storage_identifier of the metadata.yaml of a bag directory ('mcap' when it has none)."""
    meta = os.path.join(bag, 'metadata.yaml')
    if os.path.isfile(meta):
        with open(meta) as handle:
            for line in handle:
                if line.strip().startswith('storage_identifier:'):
                    return line.split(':', 1)[1].strip() or 'mcap'
    return 'mcap'


def select(stamped, headerless, not_before_topic=None):
    """Order and filter the messages. `stamped` is a list of (stamp ns, topic, data), `headerless` a list of
    (topic, data). Returns (messages, number left out): the stamped ones sorted by stamp, without those older
    than the first one of not_before_topic, with the headerless ones in front at the first kept stamp. Raises
    ValueError when a headerless message is not on a topic of HEADERLESS_OK, when not_before_topic has no message,
    or when nothing is left."""
    for topic, _ in headerless:
        if topic not in HEADERLESS_OK:
            raise ValueError(f'a message on {topic} has no header: only {", ".join(HEADERLESS_OK)} may be headerless')
    msgs = sorted(stamped, key=lambda m: m[0])
    left_out = 0
    if not_before_topic is not None:
        first = next((s for s, topic, _ in msgs if topic == not_before_topic), None)
        if first is None:
            raise ValueError(f'no message on {not_before_topic}')
        kept = [m for m in msgs if m[0] >= first]
        left_out = len(msgs) - len(kept)
        msgs = kept
    if not msgs:
        raise ValueError('the bag has no message with a header')
    return [(msgs[0][0], topic, data) for topic, data in headerless] + msgs, left_out


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('bag')
    parser.add_argument('out')
    parser.add_argument('--not-before-topic', default=None)
    args = parser.parse_args()
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    src, dst = args.bag, args.out
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=src, storage_id=storage_of(src)),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    topics = reader.get_all_topics_and_types()
    types = {t.name: get_message(t.type) for t in topics}
    stamped = []
    headerless = []
    while reader.has_next():
        topic, data, _ = reader.read_next()
        msg = deserialize_message(data, types[topic])
        if not hasattr(msg, 'header'):
            headerless.append((topic, data))
            continue
        stamp = msg.header.stamp
        stamped.append((stamp.sec * 1000000000 + stamp.nanosec, topic, data))
    try:
        msgs, left_out = select(stamped, headerless, args.not_before_topic)
    except ValueError as exc:
        sys.exit(f'restamp_bag: {exc}')
    if args.not_before_topic is not None:
        first = next(s for s, topic, _ in msgs if topic == args.not_before_topic)
        print(f'restamp_bag: left out {left_out} messages older than the first on '
              f'{args.not_before_topic} ({first * 1e-9:.6f} s)')
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=dst, storage_id='mcap'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    for i, t in enumerate(topics):
        writer.create_topic(rosbag2_py.TopicMetadata(i, t.name, t.type, 'cdr'))
    for stamp, topic, data in msgs:
        writer.write(topic, data, stamp)
    print(f'restamp_bag: {len(msgs)} messages, {msgs[0][0] * 1e-9:.3f} to {msgs[-1][0] * 1e-9:.3f} s')


if __name__ == '__main__':
    main()
