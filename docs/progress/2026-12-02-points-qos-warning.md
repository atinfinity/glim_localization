# Warning when the point cloud subscription receives nothing ([#167](https://github.com/atinfinity/glim_localization/issues/167))

## Change

The default of `points_qos` stays best effort (owner decision in [#167](https://github.com/atinfinity/glim_localization/issues/167)). The R2 node now tells when that choice, or another one, leaves it without clouds. Until the first cloud of an activation, it reads the publishers of the points topic once a second (`get_publishers_info_by_topic`) and warns at most once per activation for each of:
- **QoS mismatch**: the subscription's actual reliability is reliable and at least one publisher is best effort. DDS does not match them, so that publisher delivers nothing.
- **No cloud**: a publisher has been on the topic for 5 s and no cloud came. The clock restarts when the topic loses all its publishers. Not raised after the mismatch warning, which already explains the silence.

Both name the topic, the reliability and durability of the subscription (and the configured depth) and of every publisher (with its node name), and the key `glim_ros.points_qos` in `config_ros.json`. The timer stops at the first cloud. The rule is a plain C++ class (`PointsQosWatch`, `glim_localization_ros2/include/glim_localization_ros2/points_qos_watch.hpp`); the core is not touched. [ros2.md](../ros2.md) describes the warnings next to `points_qos`.

## Decisions

- **Graph polling, not the incompatible QoS event.** The event (`incompatible_qos_callback`) says which policy failed but not the topic's other publishers, and it does not cover a publisher that matches and sends nothing. Polling covers both conditions with one rule that can be tested without ROS, and costs one graph query a second only until the first cloud.
- **Reliability only for the mismatch.** It is the case of the issue (a reliable subscription against the usual best effort LiDAR driver). Other incompatible policies (for example a transient local subscription against a volatile publisher) end up in the no cloud warning, whose message lists the durability too.
- **5 s, not a parameter.** Long enough for a driver that starts publishing after it advertises, short enough to be seen at start. A parameter can come later if someone needs another value.
- **R2 only.** R1 subscribes inside GLIM (`glim_ros2`), which is not modified.

## Verification

Docker on the Mac (arm64), image `glim_localization:main-4f81643`:
- `test_points_qos_watch` (gtest, no ROS, 7 cases): the rule.
- `test_r2_points_qos_warning` (launch test): the node with a reliable subscription warns "no point cloud on /points 5 s after a publisher appeared" for a reliable publisher that sends nothing, and, after deactivate and activate with a best effort publisher added, the mismatch warning with both reliabilities and `glim_ros.points_qos.reliability`.
- `scripts/test_colcon.sh`: PASS, every gtest, launch test and linter of the ROS packages (34 s with a warm build).
- Mutants of `PointsQosWatch`: 10 of 10 killed by `test_points_qos_watch` (the reliability term, the best effort count, the once flags of both warnings, the restart of the clock, `>=` against `>` at 5 s, the end at the first cloud, and the clock started without a publisher).
- Not tested: other RMWs than Fast DDS (the default of the image), and amd64 (left to CI).

## Open

- R1 has no such check.
