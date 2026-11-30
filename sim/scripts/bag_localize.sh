#!/bin/bash
# Localize a real bag with glim_localization_node (R2) or GLIM's node with the extension (R1), for the RViz2
# capture of scripts/bag_viz.sh (inside the development image, glim_localization:dev):
#   sim/scripts/bag_localize.sh <out dir> <r2|r1-bag|r1-live> <rate>
# Needs <out>/bag (restamp_bag.py) and the data mounted by bag_viz.sh (/data/map, /data/config, /data/ref.txt,
# TUM). Builds the core and the ROS packages first when they are not built. Writes <out>/config (the data
# config with the shipped R1 or R2 config_ros.json, the topics of the data config and the first pose of the
# reference as init_T_world_imu) and <out>/viz/logs (node.log, play.log, status.log, build.log).
#   r2        localization.launch.py use_sim_time:=true, ros2 bag play --clock
#   r1-live   localization_r1.launch.py use_sim_time:=true (glim_rosnode), ros2 bag play --clock
#   r1-bag    localization_r1.launch.py bag:=<bag> (glim_rosbag at playback_speed <rate>, no /clock)
# r2 and r1-live: the player starts paused and is resumed (sim/scripts/wait_graph.py) when the graph shows its
# publishers matched by the node, the probe and RViz2, within BAG_VIZ_DISCOVERY_TIMEOUT (default 120 s); otherwise
# the run fails. R2 also waits for its own "matched publishers" log lines; both wait a margin (BAG_VIZ_MARGIN, 2 s for
# R2, 5 s for R1, whose node reports no match).
# BAG_VIZ_DELAY (default 25 s) is the `delay` of glim_rosbag (r1-bag), for the capture container to discover it. BAG_VIZ_START_OFFSET (default 0.0 s,
# r1-bag only) is the `start_offset` of glim_rosbag: it skips that much of the start of the bag.
set -eo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
out="${1:?usage: bag_localize.sh <out dir> <r2|r1-bag|r1-live> <rate>}"
mode="${2:?usage: bag_localize.sh <out dir> <r2|r1-bag|r1-live> <rate>}"
rate="${3:?usage: bag_localize.sh <out dir> <r2|r1-bag|r1-live> <rate>}"
viz="${out}/viz"
: "${GLIM_LOC_PYTHON:?GLIM_LOC_PYTHON is not set (run inside the dev container)}"
for f in "${out}/bag" /data/map /data/config /data/ref.txt; do
  test -e "${f}" || { echo "FAIL: ${f} is missing" >&2; exit 1; }
done
case "${mode}" in
  r2) prefix=/glim_localization; node_name=glim_localization ;;
  r1-bag|r1-live) prefix=/glim_ros; node_name=glim_ros ;;
  *) echo "FAIL: mode must be r2, r1-bag or r1-live" >&2; exit 2 ;;
esac
mkdir -p "${viz}/logs"

if [[ ! -f /ws/build/colcon/install/setup.bash ]]; then
  echo "bag_localize: building the core and the ROS packages (logs/build.log)"
  { GLIM_LOC_CORE_TESTS=skip "${repo_root}/scripts/build_core.sh" && "${repo_root}/scripts/build_colcon.sh"; } \
    > "${viz}/logs/build.log" 2>&1 || { echo "FAIL: build (${viz}/logs/build.log)" >&2; exit 1; }
fi
# shellcheck disable=SC1091
source /ws/build/colcon/install/setup.bash

env -u PYTHONPATH "${GLIM_LOC_PYTHON}" - "${repo_root}" "${out}" "${mode}" "${rate}" "${BAG_VIZ_DELAY:-25}" "${BAG_VIZ_START_OFFSET:-0.0}" <<'PY'
import json
import os
import re
import shutil
import sys

repo_root, out, mode, rate, delay, start_offset = sys.argv[1:7]
shipped = os.path.join(repo_root, "glim_localization_ros2", "config")
dest = os.path.join(out, "config")
shutil.rmtree(dest, ignore_errors=True)
shutil.copytree("/data/config", dest)
shutil.copy(os.path.join(shipped, "r2" if mode == "r2" else "r1", "config_ros.json"), dest)
topics = json.load(open("/data/config/config_ros.json"))["glim_ros"]
with open("/data/ref.txt") as handle:
    row = next(line for line in handle if line.strip() and not line.startswith("#")).split()
odom = json.load(open(os.path.join(dest, "config.json")))["global"]["config_odometry"]
edits = {
    "config_ros.json": [(r'"imu_topic": "[^"]*"', '"imu_topic": "%s"' % topics["imu_topic"]),
                        (r'"points_topic": "[^"]*"', '"points_topic": "%s"' % topics["points_topic"])],
    odom: [(r'"map_path": "[^"]*",', '"map_path": "",\n    "init_T_world_imu": [' + ", ".join(row[1:8]) + "],")],
}
if mode == "r1-bag":
    edits["config_ros.json"].append((r'"glim_ros": \{', '"glim_ros": {\n    "playback_speed": %s,' % rate))
for name, subs in edits.items():
    path = os.path.join(dest, name)
    text = open(path).read()
    for pattern, repl in subs:
        text, n = re.subn(pattern, lambda _m, r=repl: r, text, count=1)
        assert n == 1, (name, pattern)
    open(path, "w").write(text)
if mode == "r1-bag":  # glim_rosbag waits `delay` s before it reads the bag
    text = open(os.path.join(shipped, "localization_r1.param.yaml")).read()
    text, n = re.subn(r"^(\s*delay:) .*$", r"\1 %s" % delay, text, count=1, flags=re.M)
    assert n == 1
    text, n = re.subn(r"^(\s*start_offset:) .*$", r"\1 %s" % start_offset, text, count=1, flags=re.M)
    assert n == 1
    open(os.path.join(out, "r1.param.yaml"), "w").write(text)
PY

# The longest a playback may take: the bag at its rate with 50 % and a minute to spare (a stuck player or node fails)
play_limit="$(python3 -c 'import json, sys; print(int(json.load(open(sys.argv[1]))["duration_s"] / float(sys.argv[2]) * 1.5) + 60)' \
  "${out}/bag_info.json" "${rate}")"
wait_bounded() {  # <pid> <seconds> <what>: wait for a background job, at most that long
  local end=$((SECONDS + $2))
  while kill -0 "$1" 2>/dev/null; do
    (( SECONDS < end )) || { echo "FAIL: $3 did not finish within $2 s" >&2; return 1; }
    sleep 1
  done
  wait "$1"
}

# Background jobs of a script ignore SIGINT, so they are stopped with SIGTERM.
case "${mode}" in
  r2)
    ros2 launch glim_localization_ros2 localization.launch.py use_sim_time:=true \
      config_path:="${out}/config" map_path:=/data/map > "${viz}/logs/node.log" 2>&1 &
    ready="active: waiting for" ;;
  r1-live)
    ros2 launch glim_localization_ros2 localization_r1.launch.py use_sim_time:=true \
      config_path:="${out}/config" map_path:=/data/map > "${viz}/logs/node.log" 2>&1 &
    ready="published ~/map" ;;
  r1-bag)
    ros2 launch glim_localization_ros2 localization_r1.launch.py bag:="${out}/bag" \
      config_path:="${out}/config" map_path:=/data/map params_file:="${out}/r1.param.yaml" \
      > "${viz}/logs/node.log" 2>&1 &
    ready="" ;;
esac
node=$!
ros2 topic echo "${prefix}/status" glim_localization_msgs/msg/LocalizationStatus > "${viz}/logs/status.log" 2>&1 &
echo_pid=$!
trap 'kill -TERM ${node} ${echo_pid} 2>/dev/null || true' EXIT
# bash is PID 1 in the container, which ignores signals without a handler: exit so that the trap runs.
trap 'exit 130' INT TERM

if [[ -n "${ready}" ]]; then
  for _ in $(seq 240); do
    grep -q "${ready}" "${viz}/logs/node.log" && break
    kill -0 ${node} 2>/dev/null || { cat "${viz}/logs/node.log" >&2; exit 1; }
    sleep 0.5
  done
  grep -q "${ready}" "${viz}/logs/node.log" || { echo "FAIL: the node did not start" >&2; exit 1; }
  # The player starts paused (it publishes /clock at the first stamp meanwhile). It is resumed only when the graph
  # shows its publishers matched by the node, the probe and RViz2: messages published before that are lost.
  # The bags of real recordings have no offered QoS profile, so the player would offer /tf_static volatile, which a
  # late reader (RViz2's TF listener, transient local) does not get. Latch it like a static transform broadcaster.
  cat > "${out}/qos_overrides.yaml" <<'YAML'
/tf_static:
  history: keep_all
  reliability: reliable
  durability: transient_local
YAML
  ros2 bag play "${out}/bag" --clock 100 --rate "${rate}" --start-paused \
    --qos-profile-overrides-path "${out}/qos_overrides.yaml" > "${viz}/logs/play.log" 2>&1 &
  player=$!
  trap 'kill -TERM ${node} ${echo_pid} ${player} 2>/dev/null || true' EXIT
  read -r points_topic imu_topic < <(env -u PYTHONPATH "${GLIM_LOC_PYTHON}" -c \
    'import json; t = json.load(open("/data/config/config_ros.json"))["glim_ros"]; print(t["points_topic"], t["imu_topic"])')
  conds=(pub:/clock:rosbag2_player "pub:${points_topic}:rosbag2_player" "pub:${imu_topic}:rosbag2_player"
         "sub:${points_topic}:${node_name}" "sub:${imu_topic}:${node_name}" "sub:/clock:${node_name}" sub:/clock:rviz)
  for topic in map aligned_points pose odometry; do
    conds+=("sub:${prefix}/${topic}:viz_probe" "sub:${prefix}/${topic}:rviz")
  done
  # R2 logs its own matches (waited for); GLIM's node does not, so R1 only gets the longer margin
  if [[ "${mode}" == r2 ]]; then
    match=(--node-log "${viz}/logs/node.log" --node-matched "${points_topic}" --node-matched "${imu_topic}")
    margin=${BAG_VIZ_MARGIN:-2}
  else
    match=()
    margin=${BAG_VIZ_MARGIN:-5}
  fi
  python3 "${repo_root}/sim/scripts/wait_graph.py" --timeout "${BAG_VIZ_DISCOVERY_TIMEOUT:-120}" --resume \
    --margin "${margin}" "${match[@]}" \
    --single-publisher /clock --single-publisher "${points_topic}" --single-publisher "${imu_topic}" "${conds[@]}" \
    || { echo "FAIL: discovery was not established, the run is invalid" >&2; exit 1; }
  echo "bag_localize: playing the bag at rate ${rate}"
  wait_bounded ${player} "${play_limit}" "the player" || { echo "FAIL: the player (${viz}/logs/play.log)" >&2; exit 1; }
  sleep 2
  kill -0 ${node} 2>/dev/null || { tail -n 20 "${viz}/logs/node.log" >&2; echo "FAIL: the node exited" >&2; exit 1; }
else
  echo "bag_localize: glim_rosbag reads the bag after ${BAG_VIZ_DELAY:-25} s (rate ${rate})"
  wait_bounded ${node} $((play_limit + ${BAG_VIZ_DELAY:-25} + 60)) "the launch" \
    || { tail -n 20 "${viz}/logs/node.log" >&2; echo "FAIL: the launch exited with an error or did not finish" >&2; exit 1; }
  sleep 2
fi
grep -E "\[glim_localization\]|/initialpose" "${viz}/logs/node.log" | tail -n 5 || true
echo "bag_localize: done"
