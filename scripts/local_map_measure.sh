#!/bin/bash
# Measurement driver of the local map rule (issue 229, docs/progress/2026-12-07-local-map-plan.md). Inside the dev container
# after build_colcon.sh (the harness local_map_measure is built under BUILD_TESTING; yard record runs on the host):
#   scripts/local_map_measure.sh --print [subcommand]   the planned commands, nothing is run
#   scripts/local_map_measure.sh map [--fallback]        map M (10 M points, 1000 m) or the fallback (5 M, 700 m)
#   scripts/local_map_measure.sh pilot                   node and harness on map M, today's config -> pilot.json (the 5 GB switch)
#   scripts/local_map_measure.sh route                   harness, 4 arms x 3: false, today, option 1, option 2
#   scripts/local_map_measure.sh node-static             the real R2 node, 3 arms x 3: false, today, option 1
#   scripts/local_map_measure.sh yard record <name>      HOST: record the Gazebo yard once (sim_eval.sh)
#   scripts/local_map_measure.sh yard <name>             the R2 node on that bag, arms A (publish_map false), B (option 1, stress,
#                                                        viewer), C (today), order A B C x 3
# Then: scripts/local_map_verdict.py <root>. Output root: LOCAL_MAP_ROOT (default out/local_map_measure), one directory per run
# (route/<arm>_<i>, node_static/<arm>_<i>, yard/<arm>_<i>); a directory that has any file is never reused (exit 2): move a bad run
# away (name it <arm>_<i>.invalid-<k>, the verdict lists it) and repeat it. Measured runs need <root>/pilot.json.
# Session checks before every measured run (scripts/bench_session.sh): the load of this machine below LOCAL_MAP_LOAD_LIMIT
# (default 1.0, waits LOCAL_MAP_LOAD_WAIT s, default 300; no reading is not a quiet host) and, where docker answers, only the
# containers of LOCAL_MAP_EXPECTED_CONTAINERS (comma list, default none). Inside the dev container, where every measured run is,
# docker is absent: the script then says that the host driver must do the container check (docker ps and the load before and
# after every run); it does not skip it silently.
# LOCAL_MAP_MEASURE_BIN: the harness binary. The route is the harness' (800 m diagonal, 2 m/s, 60 s standing).
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
root="${LOCAL_MAP_ROOT:-${repo_root}/out/local_map_measure}"
bin="${LOCAL_MAP_MEASURE_BIN:-/ws/build/colcon/build/glim_localization_ros2/local_map_measure}"
compiler="${LOCAL_MAP_MAP_COMPILER:-/ws/build/core/tools/map_compiler}"
load_limit="${LOCAL_MAP_LOAD_LIMIT:-1.0}"
load_wait="${LOCAL_MAP_LOAD_WAIT:-300}"
expected="${LOCAL_MAP_EXPECTED_CONTAINERS:-}"
py=(env -u PYTHONPATH "${GLIM_LOC_PYTHON:-python3}")
print_only=0
# shellcheck source=scripts/bench_session.sh
source "${repo_root}/scripts/bench_session.sh"

die() { echo "local_map_measure: $1" >&2; exit "${2:-1}"; }
run() { if ((print_only)); then printf '+ '; printf '%q ' "$@"; echo; else "$@"; fi; }

# The settings of an arm: key=value of the localization_ros object, every key spelled out
arm_keys() {
  case "$1" in
    false | A) echo publish_map=false publish_local_map=false ;;
    today | C) echo publish_map=true map_cloud_voxel=0.5 publish_local_map=false ;;
    opt1) echo publish_map=true map_cloud_voxel=2.0 publish_local_map=true ;;
    opt2) echo publish_map=false publish_local_map=true ;;
    B) echo publish_map=true map_cloud_voxel=2.0 publish_local_map=true local_map_update_distance=0.5 local_map_min_period=0.1 ;;
    *) die "unknown arm $1" 2 ;;
  esac
}
# set_keys <config_ros.json> key=value...: each key must be there exactly once (the file has comments, so no JSON parser)
set_keys() {
  ((print_only)) && { echo "+ set_keys $*"; return; }
  python3 - "$@" << 'PY'
import re, sys
path, text = sys.argv[1], open(sys.argv[1]).read()
for kv in sys.argv[2:]:
    key, value = kv.split("=", 1)
    text, n = re.subn(r'("%s"\s*:\s*)[^,\n}]+' % re.escape(key), lambda m: m.group(1) + value, text)
    assert n == 1, (key, n)
open(path, "w").write(text)
PY
}
# make_config <arm> <dir> [extra key=value]: the shipped config tree in <dir>, R2 (<dir>/r2, whose config.json reads ../r1)
# with only the localization_ros keys of the arm changed
make_config() {
  local arm="$1" dir="$2"
  shift 2
  run mkdir -p "${dir}"
  local share='<share>'
  ((print_only)) || share="$(ros2 pkg prefix --share glim_localization_ros2)"
  run cp -r "${share}/config/." "${dir}/"
  # shellcheck disable=SC2046
  set_keys "${dir}/r2/config_ros.json" $(arm_keys "${arm}") "$@"
}
fresh() {  # <dir>: the run directory must not hold anything yet
  ((print_only)) && return 0
  [[ ! -d "$1" || -z "$(ls -A "$1")" ]] || die "$1 already has files; move it away, a result is never overwritten" 2
}
need_pilot() {  # prints the label of the map every measured run uses
  ((print_only)) && { echo M; return; }
  [[ -f "${root}/pilot.json" ]] || die "no ${root}/pilot.json: run pilot first" 2
  local label
  label="$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["map_used"])' "${root}/pilot.json")"
  [[ "${label}" == M || "${label}" == fallback ]] || die "pilot.json: map_used is ${label}" 2
  [[ -d "${root}/maps/${label}" ]] || die "${root}/maps/${label} is missing: run map" 2
  echo "${label}"
}
session() {  # the checks before one measured run; any failure stops the session
  ((print_only)) && { echo "+ session checks (load < ${load_limit}, containers: ${expected:-none})"; return; }
  local rc=0
  if command -v docker > /dev/null 2>&1; then
    bench_foreign "${expected}" || die "foreign or missing containers" 6
  else
    echo "local_map_measure: no docker in this container: the container check is not done here; the host driver must check" \
      "docker ps (one container) and the load before and after this run"
  fi
  bench_wait_load "${load_limit}" "${load_wait}" || rc=$?
  case "${rc}" in
    0) echo "local_map_measure: load ${BENCH_LOAD_READ}" ;;
    1) die "the load stayed above ${load_limit} for ${load_wait} s (last ${BENCH_LOAD_READ}): not started" 8 ;;
    *) die "the load cannot be read" 8 ;;
  esac
}
ros_env() {
  ((print_only)) && return 0
  local setup="${LOCAL_MAP_COLCON_SETUP:-/ws/build/colcon/install/setup.bash}"
  [[ -f "${setup}" ]] || die "the ROS packages are not built (${setup}): run build_colcon.sh" 1
  set +u
  # shellcheck disable=SC1090
  source "${setup}"
  set -u
  export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
}
bg() {  # <log> <command...>: in the background, the pid in bg_pid
  if ((print_only)); then printf '+ '; printf '%q ' "${@:2}"; echo "> $1 &"; return; fi
  "${@:2}" > "$1" 2>&1 &
  bg_pid=$!
}
viewer_start() {  # <dir> <node name>: a process of its own, so its memory is not the node's
  local topics=(--map-topic "/$2/map" --local-topic "/$2/local_map")
  ((print_only)) && { echo "+ ${bin} view ${topics[*]} --out $1 &"; return; }
  mkdir -p "$1"
  bg "$1/viewer.log" "${bin}" view "${topics[@]}" --out "$1"
  viewer_pid="${bg_pid}"
  sleep 3
}
viewer_stop() {  # TERM: the viewer writes messages.csv when it ends
  ((print_only)) && { echo "+ stop the viewer (TERM)"; return; }
  kill -TERM "${viewer_pid}" 2> /dev/null || true
  wait "${viewer_pid}" 2> /dev/null || true
}
# The node and its launch, by pid only (no pattern kill): TERM, then wait up to 30 s for both to end
stop_node() {
  [[ -n "${node_pid}${launch_pid}" ]] || return 0
  local p
  for p in ${node_pid} ${launch_pid}; do kill -TERM "${p}" 2> /dev/null || true; done
  for _ in $(seq 60); do
    { [[ -n "${node_pid}" ]] && kill -0 "${node_pid}" 2> /dev/null; } || { [[ -n "${launch_pid}" ]] && kill -0 "${launch_pid}" 2> /dev/null; } || break
    sleep 0.5
  done
  [[ -z "${launch_pid}" ]] || wait "${launch_pid}" 2> /dev/null || true
  if [[ -n "${node_pid}" ]] && kill -0 "${node_pid}" 2> /dev/null; then return 1; fi
  node_pid="" launch_pid=""
}
reps() { if ((print_only)); then echo 1; else echo 1 2 3; fi; }  # --print shows the first round of 3

cmd_map() {
  local label=M points=10000000 size=1000
  [[ "${1:-}" != --fallback ]] || { label=fallback points=5000000 size=700; }
  [[ ! -e "${root}/maps/${label}" ]] || die "${root}/maps/${label} exists" 2
  run mkdir -p "${root}/maps"
  run "${py[@]}" "${repo_root}/scripts/make_synthetic_cloud.py" "${root}/maps/${label}.pcd" --points "${points}" --size "${size}"
  run "${compiler}" "${root}/maps/${label}.pcd" "${root}/maps/${label}"
}

# One run of the harness: <arm> <map label> <dir> (the viewer runs beside it, a process of its own)
harness_run() {
  local arm="$1" label="$2" dir="$3"
  fresh "${dir}"
  make_config "${arm}" "${dir}/config"
  session
  viewer_start "${dir}" local_map_measure
  # --wait-subscribers 1: with the local map on, the route starts only once the viewer has joined
  # ~/local_map (the harness fails after 30 s). Without it there is no wait; ~/map is latched
  run "${bin}" drive --arm "${arm}" --map "${root}/maps/${label}" --node-name local_map_measure \
    --config "${dir}/config/r2" --wait-subscribers 1 --out "${dir}"
  ((print_only)) || sleep 2
  viewer_stop
}
# One run of the real R2 node without input: <arm> <map label> <dir>; writes <dir>/result.json
node_run() {
  local arm="$1" label="$2" dir="$3"
  fresh "${dir}"
  make_config "${arm}" "${dir}/config"
  session
  viewer_start "${dir}/view" glim_localization
  bg "${dir}/node.log" ros2 launch glim_localization_ros2 localization.launch.py config_path:="${dir}/config/r2" map_path:="${root}/maps/${label}"
  launch_pid="${bg_pid:-}"
  if ((print_only)); then
    echo "+ wait for '${active_line}' in node.log (configure and activate done), sleep 30, read VmHWM of the node from /proc/<pid>/status"
  else
    # Only the line of on_activate counts: "published ~/map" is logged at configure, before an activation that may fail
    for _ in $(seq 1200); do  # 10 minutes: loading map M takes a while
      grep -qF "${active_line}" "${dir}/node.log" && break
      kill -0 "${launch_pid}" 2> /dev/null || die "the launch exited: ${dir}/node.log" 1
      sleep 0.5
    done
    grep -qF "${active_line}" "${dir}/node.log" || die "the node did not activate within 10 minutes: no result" 1
    node_pid="$(pgrep -f 'lib/glim_localization_ros2/glim_localization_node( |$)')" || die "no node process" 1
    [[ "${node_pid}" != *$'\n'* ]] || { node_pid=""; die "more than one node process" 1; }
    sleep 30
    kill -0 "${node_pid}" || die "the node died: not a number" 1
    local kb
    kb="$(awk '/^VmHWM:/ {print $2}' "/proc/${node_pid}/status")"
    [[ "${kb}" =~ ^[0-9]+$ ]] || die "no VmHWM" 1
    printf '{"arm": "%s", "map": "%s", "vm_hwm_kb": %s}\n' "${arm}" "${label}" "${kb}" > "${dir}/result.json"
    stop_node || die "the node did not end within 30 s after TERM" 1
  fi
  viewer_stop
}

cmd_pilot() {
  ros_env
  [[ ! -e "${root}/pilot.json" ]] || die "${root}/pilot.json exists" 2
  [[ -d "${root}/maps/M" ]] || ((print_only)) || die "${root}/maps/M is missing: run map" 2
  node_run today M "${root}/pilot/node"
  harness_run today M "${root}/pilot/harness"
  ((print_only)) && { echo "+ write pilot.json: map_used = fallback if either VmHWM * 1024 > 5000000000 bytes, else M"; return; }
  python3 - "${root}" << 'PY'
import json, sys
root = sys.argv[1]
node = json.load(open(root + "/pilot/node/result.json"))["vm_hwm_kb"]
harness = json.load(open(root + "/pilot/harness/run.json"))["vm_hwm_kb"]
used = "fallback" if max(node, harness) * 1024 > 5_000_000_000 else "M"
json.dump({"map_used": used, "threshold_bytes": 5_000_000_000, "node_vm_hwm_kb": node, "harness_vm_hwm_kb": harness},
          open(root + "/pilot.json", "w"), indent=2)
print("pilot: node %d kB, harness %d kB -> map %s" % (node, harness, used))
PY
}

cmd_route() {
  ros_env
  local label rep arm
  label="$(need_pilot)"
  for rep in $(reps); do for arm in false today opt1 opt2; do harness_run "${arm}" "${label}" "${root}/route/${arm}_${rep}"; done; done
}
cmd_node_static() {
  ros_env
  local label rep arm
  label="$(need_pilot)"
  for rep in $(reps); do for arm in false today opt1; do node_run "${arm}" "${label}" "${root}/node_static/${arm}_${rep}"; done; done
}

cmd_yard() {
  local mode="$1" name="${2:-}"  # record | run
  [[ "${name}" =~ ^[A-Za-z0-9_.-]+$ ]] || die "usage: yard record <name> | yard <name>" 2
  if [[ "${mode}" == record ]]; then
    SIM_WORLD=sim_eval_yard run "${repo_root}/scripts/sim_eval.sh" "${name}"
    return
  fi
  ros_env
  need_pilot > /dev/null
  local out="${repo_root}/out/${name}" bag="${root}/yard_bags/${name}" rep arm dir
  # r2_queue_run.sh needs log time = header stamp (use_sim_time): the benchmark's restamped copy of the recording, one per name
  if [[ ! -d "${bag}" ]]; then
    run mkdir -p "${root}/yard_bags"
    run python3 "${repo_root}/sim/scripts/restamp_bag.py" "${out}/bag" "${bag}"
  fi
  for rep in $(reps); do for arm in A B C; do
    dir="${root}/yard/${arm}_${rep}"
    fresh "${dir}"
    run "${py[@]}" "${repo_root}/sim/scripts/ros_config.py" "${out}" "${dir}/config"
    # shellcheck disable=SC2046
    set_keys "${dir}/config/config_ros.json" $(arm_keys "${arm}")
    session
    [[ "${arm}" != B ]] || viewer_start "${dir}/view" glim_localization
    # --bound 0 is the shipped max_queued_frames; the topics, the QoS file and the initial pose (in the config) are the sim bag's
    run "${repo_root}/scripts/r2_queue_run.sh" --out "${dir}" --bag "${bag}" --map "${out}/map" --cell "${arm}" --bound 0 \
      --rate 1 --run "${rep}" --config "${dir}/config" --points-topic /sim_eval/lidar/points \
      --play-topics "/sim_eval/imu /sim_eval/lidar/points" --player-qos "${repo_root}/sim/config/bench_play_qos.yaml"
    [[ "${arm}" != B ]] || viewer_stop
  done; done
}

# The line on_activate of the node logs (localization_node.cpp) once configure and activate succeeded
active_line="]: active: waiting for "
viewer_pid="" bg_pid="" node_pid="" launch_pid=""
on_exit() {  # a failed run leaves no process of its own behind: the viewer, the node and its launch, each by pid
  [[ -z "${viewer_pid}" ]] || kill -TERM "${viewer_pid}" 2> /dev/null || true
  stop_node || echo "local_map_measure: the node ${node_pid} did not end after TERM" >&2
}
trap on_exit EXIT
case "${1:-}" in
  --print)
    print_only=1
    shift
    for c in "${@:-map pilot route node-static yard}"; do
      for sub in ${c}; do
        echo "## ${sub}"
        case "${sub}" in
          map) cmd_map; cmd_map --fallback ;;
          pilot) cmd_pilot ;;
          route) cmd_route ;;
          node-static) cmd_node_static ;;
          yard) cmd_yard record yard229; cmd_yard run yard229 ;;
          *) die "unknown subcommand ${sub}" 2 ;;
        esac
      done
    done ;;
  map) shift; cmd_map "$@" ;;
  pilot) cmd_pilot ;;
  route) cmd_route ;;
  node-static) cmd_node_static ;;
  yard) if [[ "${2:-}" == record ]]; then cmd_yard record "${3:-}"; else cmd_yard run "${2:-}"; fi ;;
  *) die "usage: local_map_measure.sh --print [subcommand] | map [--fallback] | pilot | route | node-static | yard record <name> | yard <name>" 2 ;;
esac
