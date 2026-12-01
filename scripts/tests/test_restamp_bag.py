import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "sim", "scripts"))
import restamp_bag  # noqa: E402


def test_storage_of_reads_the_metadata_and_defaults_to_mcap(tmp_path):
    assert restamp_bag.storage_of(str(tmp_path)) == "mcap"
    (tmp_path / "metadata.yaml").write_text("rosbag2_bagfile_information:\n  storage_identifier: sqlite3\n")
    assert restamp_bag.storage_of(str(tmp_path)) == "sqlite3"
    (tmp_path / "metadata.yaml").write_text("rosbag2_bagfile_information:\n  storage_identifier: \n")
    assert restamp_bag.storage_of(str(tmp_path)) == "mcap"


STAMPED = [(30, "/points", b"c"), (10, "/imu", b"a"), (20, "/points", b"b"), (40, "/imu", b"d")]


def test_select_sorts_and_puts_the_headerless_tf_static_at_the_first_stamp():
    msgs, left = restamp_bag.select(STAMPED, [("/tf_static", b"t")])
    assert left == 0
    assert msgs == [(10, "/tf_static", b"t"), (10, "/imu", b"a"), (20, "/points", b"b"), (30, "/points", b"c"),
                    (40, "/imu", b"d")]


def test_select_with_not_before_topic_leaves_out_the_older_messages():
    stamped = STAMPED + [(5, "/points", b"early")]
    msgs, left = restamp_bag.select(stamped, [("/tf_static", b"t")], "/imu")
    assert left == 1
    assert [m[0] for m in msgs] == [10, 10, 20, 30, 40]  # the tf_static goes to the first kept stamp
    msgs, left = restamp_bag.select(stamped, [("/tf_static", b"t")], "/points")
    assert left == 0 and msgs[0] == (5, "/tf_static", b"t")


def test_select_fails_on_a_headerless_message_of_another_topic():
    with pytest.raises(ValueError, match="/odom has no header"):
        restamp_bag.select(STAMPED, [("/tf_static", b"t"), ("/odom", b"o")])


def test_select_fails_without_messages_or_without_the_reference_topic():
    with pytest.raises(ValueError, match="no message on /nothing"):
        restamp_bag.select(STAMPED, [], "/nothing")
    with pytest.raises(ValueError, match="no message with a header"):
        restamp_bag.select([], [("/tf_static", b"t")])
    with pytest.raises(ValueError, match="no message with a header"):
        restamp_bag.select([], [])


def test_stream_sorted_orders_within_the_window_and_holds_only_the_window():
    msgs = [(10, "/imu", b"a"), (30, "/points", b"c"), (20, "/points", b"b"), (50, "/imu", b"e"), (40, "/imu", b"d"), (70, "/imu", b"f")]
    out = list(restamp_bag.stream_sorted(iter(msgs), 15))
    assert [m[0] for m in out] == [10, 20, 30, 40, 50, 70] and out[1] == (20, "/points", b"b")
    assert list(restamp_bag.stream_sorted(iter([]), 15)) == []
    assert [m[2] for m in restamp_bag.stream_sorted(iter([(5, "/a", b"1"), (5, "/b", b"2")]), 1)] == [b"1", b"2"]  # equal stamps keep their order


def test_stream_sorted_is_lazy_and_refuses_a_message_older_than_one_already_written():
    pulled = []

    def source():
        for m in [(10, "/a", b"1"), (100, "/a", b"2"), (200, "/a", b"3")]:
            pulled.append(m[0])
            yield m
    stream = restamp_bag.stream_sorted(source(), 20)
    assert next(stream)[0] == 10 and pulled == [10, 100]  # 10 left the window when 100 arrived, nothing was read ahead
    with pytest.raises(ValueError, match="window of 2e-08 s is too small"):
        list(restamp_bag.stream_sorted(iter([(10, "/a", b"1"), (100, "/a", b"2"), (200, "/a", b"3"), (50, "/a", b"4")]), 20))
