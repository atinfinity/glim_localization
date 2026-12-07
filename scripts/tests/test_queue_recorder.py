import json
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "sim", "scripts"))
import queue_recorder  # noqa: E402  (loads without ROS)

# The format of localization_node.cpp ("stopping: ..."), behind the launch prefix
LINE = ("[glim_localization_node-1] [INFO] [1796485242.343098337] [glim_localization]: stopping: received 1206 IMU "
        "samples and 121 point clouds (first cloud stamp 0.000); dropped frames: 1 without gyro, 2 unpaired, "
        "3 stale, 4 by the input backlog; 5 TF lookup failures\n")
META = {"cell": "BL", "rate": 4.0, "bound": 5, "run_index": 1, "attempt": 1, "scans_played": 121,
        "active_before_play": True, "load1": 0.5, "player_exit": 0, "drain": "last_stamp"}


def test_stopping_line_is_parsed():
    assert queue_recorder.stopping_summary("noise\n" + LINE + "more\n") == {
        "imu": 1206, "clouds": 121, "without_gyro": 1, "unpaired": 2, "stale": 3, "backlog": 4, "tf_failures": 5}
    assert queue_recorder.stopping_summary("no summary here") is None


def test_status_count_is_clouds_minus_backlog_only():
    result = queue_recorder.build_result(META, 120, 117, "TRACKING", [0.1, float("nan"), 0.4], [], LINE)
    assert result["stopping_summary_status_count"] == 117  # 121 - 4; the pose-only drops do not count
    assert result["status_count"] == 120
    assert result["scans_with_pose"] == 117
    assert result["pose_age_max"] == 0.4
    assert result["final_state"] == "TRACKING"
    assert result["harness_failed"] is False
    assert result["scans_played"] == 121


def test_scans_received_falls_back_and_is_never_null():
    result = queue_recorder.build_result(META, 0, 0, None, [], [50, 90], LINE)
    assert (result["scans_received"], result["scans_received_source"]) == (121, "stopping_line")
    result = queue_recorder.build_result(META, 0, 0, None, [], [50, 90], "")
    assert (result["scans_received"], result["scans_received_source"]) == (90, "diagnostics")
    assert result["stopping_summary_status_count"] is None
    result = queue_recorder.build_result(META, 0, 0, None, [], [], "")
    assert (result["scans_received"], result["scans_received_source"]) == (0, "none")
    assert result["pose_age_max"] is None


def test_a_failed_harness_still_has_its_identity():
    meta = {"cell": "UL", "rate": 4.0, "bound": 0, "run_index": 2, "attempt": 3, "harness_failed": True}
    result = queue_recorder.build_result(meta, 0, 0, None, [], [], "")
    assert result["harness_failed"] is True
    assert (result["cell"], result["run_index"], result["attempt"]) == ("UL", 2, 3)
    assert result["scans_played"] == 0 and result["active_before_play"] is False
    assert result["scans_received"] == 0
    json.dumps(result)
    assert not math.isnan(result["scans_received"])


def frame_statuses(lines):
    """The count rule: all rows minus each row whose reset_count changed (a wait row is a received frame, it stays)."""
    header, *rows = [line.rstrip("\n").split(",") for line in lines]
    index = {name: i for i, name in enumerate(header)}
    count, previous = 0, 0
    for row in rows:
        reset = int(row[index["reset_count"]])
        if reset == previous:
            count += 1
        previous = reset
    return count


def test_status_rows_carry_the_reset_and_wait_counts():
    nan = float("nan")
    rows = [(0.01, "INITIALIZING", nan, 0, 0.0, 1, 0, nan),  # the reset of the initial pose
            (0.0, "INITIALIZING", 0.1, 0, 0.01, 1, 0, 0.5),
            (0.1, "TRACKING", 0.05, 1, 0.01, 1, 0, 0.6),
            (0.1, "TRACKING", nan, 1, 0.0, 1, 2, 0.7),  # dropped while waiting for the first pose
            (4.999, "TRACKING", nan, 1, 0.0, 2, 0, 5.0),  # a later reset
            (5.0, "TRACKING", 0.05, 1, 0.01, 2, 0, 5.02)]
    lines = [queue_recorder.STATUS_HEADER] + [queue_recorder.status_row(r) for r in rows]
    assert queue_recorder.STATUS_HEADER.split(",")[-3:] == ["reset_count", "first_pose_wait_drops", "clock_seen\n"]
    assert lines[1] == "0.010000000,INITIALIZING,nan,0,0.0,1,0,nan\n"
    assert frame_statuses(lines) == 4  # the wait row stays


def test_status_csv_has_eight_columns_and_clock_seen_is_nan_before_the_first_clock():
    header = queue_recorder.STATUS_HEADER.rstrip("\n").split(",")
    assert len(header) == 8 and header[-1] == "clock_seen"
    nan = float("nan")
    first = queue_recorder.status_row((0.1, "TRACKING", 0.05, 0, 0.01, 1, 0, nan)).rstrip("\n").split(",")
    later = queue_recorder.status_row((0.2, "TRACKING", 0.05, 0, 0.01, 1, 0, 12.5)).rstrip("\n").split(",")
    assert len(first) == len(later) == 8
    assert math.isnan(float(first[-1])) and float(later[-1]) == 12.5


def test_clock_end_is_in_run_json_and_null_without_a_clock():
    assert queue_recorder.build_result(META, 0, 0, None, [], [], "", 29.92)["clock_end"] == 29.92
    assert queue_recorder.build_result(META, 0, 0, None, [], [], "")["clock_end"] is None
    assert queue_recorder.build_result(META, 0, 0, None, [], [], "", None)["clock_end"] is None
    assert queue_recorder.build_result(META, 0, 0, None, [], [], LINE)["stopping_summary"]["without_gyro"] == 1


def test_player_qos_is_null_by_default_and_kept_when_given():
    assert queue_recorder.build_result(META, 0, 0, None, [], [], "")["player_qos"] is None
    qos = {"path": "/q.yaml", "sha256": "ab" * 32}
    assert queue_recorder.build_result(dict(META, player_qos=qos), 0, 0, None, [], [], "")["player_qos"] == qos
    failed = queue_recorder.build_result({"cell": "UL", "player_qos": qos, "harness_failed": True}, 0, 0, None, [], [], "")
    assert failed["player_qos"] == qos
