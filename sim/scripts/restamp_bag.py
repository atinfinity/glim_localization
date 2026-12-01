#!/usr/bin/env python3
"""Copy a sim_eval bag with the log time of every message set to its header stamp.

  restamp_bag.py <bag> <out bag> [--not-before-topic <topic>] [--max-seconds <s>] [--window-s <s>]

record.sh records faster than real time, so the log times of its bag are wall times of the recorder
while the header stamps are simulation time from 0. `ros2 bag play --clock` publishes /clock from the
log time; after this copy, /clock, the header stamps and use_sim_time nodes agree. Every topic of the
bag has a std_msgs/Header, except a headerless /tf_static, which is written at the first stamp (a headerless
message on another topic fails). The output is MCAP. The input storage (mcap or sqlite3) is read from the
metadata.yaml of the bag, mcap when there is none.

With --not-before-topic T, the header-stamped messages older than the first stamp of topic T are left out
(a real bag may start the LiDAR 0.1 s before the first IMU sample; a localizer cannot use those frames).
The number left out is printed. Without the option every message is copied.

--max-seconds S keeps the messages up to S seconds after the first stamp read (a cut of a long bag; issue 146; it stops
reading 5 s of stamps later). Without
--window-s the whole bag is read into memory and sorted (as before). With --window-s W the messages are written in
stamp order from a window of W seconds, so a bag of 36 GB needs the window only: a message older than one already written
is an error (the log order is not within W seconds of the stamp order). The headerless messages of HEADERLESS_OK are
written at the first stamp seen, so they need the first window to hold the oldest stamp; --not-before-topic is not
supported with --window-s.
"""
import argparse
import heapq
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


def stream_sorted(messages, window_ns):
    """Yield (stamp, topic, data) in stamp order from an iterator of them whose disorder is at most window_ns. A message
    older than the last one yielded raises ValueError. Holds only the messages of the last window_ns."""
    heap, last, newest, count = [], None, None, 0
    for stamp, topic, data in messages:
        if last is not None and stamp < last:
            raise ValueError(f'a message at {stamp * 1e-9:.6f} s on {topic} comes after one at {last * 1e-9:.6f} s: '
                             f'the window of {window_ns * 1e-9:g} s is too small')
        heapq.heappush(heap, (stamp, count, topic, data))
        count += 1
        newest = stamp if newest is None else max(newest, stamp)
        while heap[0][0] < newest - window_ns:
            last, _, topic_out, data_out = heapq.heappop(heap)
            yield last, topic_out, data_out
    while heap:
        last, _, topic_out, data_out = heapq.heappop(heap)
        yield last, topic_out, data_out


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('bag')
    parser.add_argument('out')
    parser.add_argument('--not-before-topic', default=None)
    parser.add_argument('--max-seconds', type=float, default=None)
    parser.add_argument('--window-s', type=float, default=None)
    args = parser.parse_args()
    if args.window_s is not None and (args.not_before_topic is not None or args.window_s <= 0):
        parser.error('--window-s is positive and cannot be used with --not-before-topic')
    if args.max_seconds is not None and not args.max_seconds > 0:
        parser.error('--max-seconds must be positive')
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    src, dst = args.bag, args.out
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=src, storage_id=storage_of(src)),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    topics = reader.get_all_topics_and_types()
    types = {t.name: get_message(t.type) for t in topics}
    headerless = []

    def read_stamped():
        first = None
        while reader.has_next():
            topic, data, _ = reader.read_next()
            msg = deserialize_message(data, types[topic])
            if not hasattr(msg, 'header'):
                headerless.append((topic, data))
                continue
            stamp = msg.header.stamp.sec * 1000000000 + msg.header.stamp.nanosec
            first = stamp if first is None else first
            if args.max_seconds is not None and stamp > first + args.max_seconds * 1e9:
                if stamp > first + (args.max_seconds + 5) * 1e9:
                    return  # the log order is within seconds of the stamp order: nothing later is wanted
                continue
            yield stamp, topic, data

    if args.window_s is not None:
        writer = rosbag2_py.SequentialWriter()
        writer.open(rosbag2_py.StorageOptions(uri=dst, storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
        for i, t in enumerate(topics):
            writer.create_topic(rosbag2_py.TopicMetadata(i, t.name, t.type, 'cdr'))
        written, written_first, tf_written = 0, None, False
        try:
            for stamp, topic, data in stream_sorted(read_stamped(), int(args.window_s * 1e9)):
                if not tf_written:  # the headerless messages are known after the first window has been read
                    for h_topic, h_data in headerless:
                        if h_topic not in HEADERLESS_OK:
                            sys.exit(f'restamp_bag: a message on {h_topic} has no header')
                        writer.write(h_topic, h_data, stamp)
                    tf_written = True
                writer.write(topic, data, stamp)
                written += 1
                written_first = stamp if written_first is None else written_first
        except ValueError as exc:
            sys.exit(f'restamp_bag: {exc}')
        if not written:
            sys.exit('restamp_bag: the bag has no message with a header')
        print(f'restamp_bag: {written} messages from {written_first * 1e-9:.3f} s (window {args.window_s:g} s)')
        return
    stamped = list(read_stamped())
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
