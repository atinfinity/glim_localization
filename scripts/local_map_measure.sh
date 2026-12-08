#!/bin/bash
# Measurement driver of the local map rule (issue 229, docs/progress/2026-12-07-local-map-plan.md; its retry with a 3.0 m
# overview, issue 310, docs/progress/2026-12-08-local-map-retry-rule.md). Run on the HOST after
# build_colcon.sh in the dev container (the harness local_map_measure is built under BUILD_TESTING):
#   scripts/local_map_measure.sh --print [subcommand]   the planned commands, nothing is run
#   scripts/local_map_measure.sh map [--fallback]        map M (10 M points, 1000 m) or the fallback (5 M, 700 m)
#   scripts/local_map_measure.sh pilot                   node and harness on map M, today's config -> pilot.json (the 5 GB switch)
#   scripts/local_map_measure.sh route                   harness, 4 arms x 3: false, today, option 1, option 2
#   scripts/local_map_measure.sh node-static             the real R2 node, 3 arms x 3: false, today, option 1
#   scripts/local_map_measure.sh yard record <name>      record the Gazebo yard once (sim_eval.sh)
#   scripts/local_map_measure.sh yard <name>             the R2 node on that bag, arms A (publish_map false), B (option 1, stress,
#                                                        viewer), C (today), order A B C x 3
# Then: scripts/local_map_verdict.py <root>. Output root: LOCAL_MAP_ROOT, a path inside the repository and relative to it (the
# container sees the repository only; default out/local_map_measure), one directory per run (route/<arm>_<i>,
# node_static/<arm>_<i>, yard/<arm>_<i>); a result is never overwritten. The host skips a run directory that holds a run with an
# ok host_check.json and stops (exit 2, before any check) at one that has files without it: move that bad run away (name it
# <arm>_<i>.invalid-<k>, the verdict lists it) and call the same subcommand again, which repeats only the missing runs.
# Measured runs need <root>/pilot.json.
# Host driver: every run (each map, each pilot run, each arm and repetition, the restamped yard bag) is one container of its
# own, started with LOCAL_MAP_DOCKER_RUN (a command prefix, default scripts/docker_run.sh; split on spaces). Around each
# container the session checks of the benchmark (scripts/bench_session.sh) run on the host. Before: bench_foreign (only the
# containers of LOCAL_MAP_EXPECTED_CONTAINERS, comma list; keep it empty: the run's own container, from compose run --rm,
# exists neither before nor after the run), bench_wait_load (the live 1 minute load of the host below LOCAL_MAP_HOST_LOAD_LIMIT,
# waiting up to LOCAL_MAP_LOAD_WAIT s, default 300; no reading is not a quiet host) and bench_foreign again. After:
# bench_foreign and bench_wait_load. The host load is /proc/loadavg (limit default 1.0) or, on a host without it (the Mac),
# the Mac's own load from `sysctl -n vm.loadavg` (limit default 4.0, as in the earlier Mac sessions); BENCH_LOADAVG, a file,
# and BENCH_PROC_LOADAVG are refused here. The sysctl fallback of bench_session.sh is opt-in; only this host side turns it on.
# The load and the containers are logged before and after each run, and a run directory gets host_check.json (before, after,
# ok). Foreign or missing containers, or a load that stays high, before a run: the run is not started and the session stops
# (6, 8). Foreign or missing containers after a run: host_check.json says ok false (the verdict reads the run as invalid) and
# the session stops (6). A load that stays high after a run keeps the run and stops the session (8).
# Inside the container the subcommand `one` does a single run, and only when the host driver started it
# (LOCAL_MAP_HOST_CHECKED=1, else exit 2); it reads the load there (the container's /proc/loadavg, below LOCAL_MAP_LOAD_LIMIT,
# default 1.0) once more right before the run.
# LOCAL_MAP_MEASURE_BIN: the harness binary. The route is the harness' (800 m diagonal, 2 m/s, 60 s standing).
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
root_rel="${LOCAL_MAP_ROOT:-out/local_map_measure}"
root="${repo_root}/${root_rel}"
bin="${LOCAL_MAP_MEASURE_BIN:-/ws/build/colcon/build/glim_localization_ros2/local_map_measure}"
compiler="${LOCAL_MAP_MAP_COMPILER:-/ws/build/core/tools/map_compiler}"
load_limit="${LOCAL_MAP_LOAD_LIMIT:-1.0}"
load_wait="${LOCAL_MAP_LOAD_WAIT:-300}"
host_limit="${LOCAL_MAP_HOST_LOAD_LIMIT:-}"
expected="${LOCAL_MAP_EXPECTED_CONTAINERS:-}"
py=(env -u PYTHONPATH "${GLIM_LOC_PYTHON:-python3}")
read -r -a docker_run <<< "${LOCAL_MAP_DOCKER_RUN:-${repo_root}/scripts/docker_run.sh}"
print_only=0
# shellcheck source=scripts/bench_session.sh
source "${repo_root}/scripts/bench_session.sh"

die() { echo "local_map_measure: $1" >&2; exit "${2:-1}"; }
[[ "${root_rel}" != /* && "/${root_rel}/" != */../* ]] || die "LOCAL_MAP_ROOT must be a path inside the repository, relative to it" 2
run() { if ((print_only)); then printf '+ '; printf '%q ' "$@"; echo; else "$@"; fi; }

# The settings of an arm: key=value of the localization_ros object, every key spelled out. The ~/map voxel of option 1 and B
# is 3.0 m since issue 310 (2.0 m in the runs of issue 229). "today" (and C) is the shipped config before issue 310 changed it
# to option 1; every key is set here, so the arms do not follow the shipped config
overview_voxel=3.0
arm_keys() {
  case "$1" in
    false | A) echo publish_map=false publish_local_map=false ;;
    today | C) echo publish_map=true map_cloud_voxel=0.5 publish_local_map=false ;;
    opt1) echo publish_map=true map_cloud_voxel=${overview_voxel} publish_local_map=true ;;
    opt2) echo publish_map=false publish_local_map=true ;;
    B) echo publish_map=true map_cloud_voxel=${overview_voxel} publish_local_map=true local_map_update_distance=0.5 local_map_min_period=0.1 ;;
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
session() {  # inside the container, right before the measured part: the load once more (the containers: the host driver's)
  ((print_only)) && { echo "+ load < ${load_limit} in the container"; return; }
  local rc=0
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
  viewer_pid=""
}
# The node and its launch, by pid only (no pattern kill). Before the node pid is known, the node is found as a child of the
# launch (pgrep -P: ros2 launch starts it directly). TERM, up to 30 s, then KILL: never waits for ever. 1 when KILL was needed.
stop_node() {
  [[ -n "${node_pid}${launch_pid}" ]] || return 0
  local p pids="${node_pid}" alive="" killed=0
  [[ -n "${node_pid}" || -z "${launch_pid}" ]] || pids="$(pgrep -P "${launch_pid}" | tr '\n' ' ')" || true
  pids="${pids} ${launch_pid}"
  for p in ${pids}; do kill -TERM "${p}" 2> /dev/null || true; done
  for _ in $(seq 60); do
    alive=""
    for p in ${pids}; do kill -0 "${p}" 2> /dev/null && alive="${alive} ${p}"; done
    [[ -n "${alive}" ]] || break
    sleep 0.5
  done
  if [[ -n "${alive}" ]]; then
    for p in ${alive}; do kill -KILL "${p}" 2> /dev/null || true; done
    killed=1
  fi
  [[ -z "${launch_pid}" ]] || wait "${launch_pid}" 2> /dev/null || true  # ended or killed: this returns
  node_pid="" launch_pid=""
  return "${killed}"
}
reps() { if ((print_only)); then echo 1; else echo 1 2 3; fi; }  # --print shows the first round of 3

map_build() {  # <label>: M or fallback
  local label="$1" points=10000000 size=1000
  [[ "${label}" == M ]] || { label=fallback points=5000000 size=700; }
  [[ ! -e "${root}/maps/${label}" ]] || ((print_only)) || die "${root}/maps/${label} exists" 2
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
    stop_node || { rm -f "${dir}/result.json"; die "the node did not end within 30 s after TERM and was killed: no result" 1; }
  fi
  viewer_stop
}

# --- Inside the container: one run, started by the host driver ------------------------------------------------------------
yard_bag() {  # <name>: r2_queue_run.sh needs log time = header stamp (use_sim_time): the restamped copy, one per recording name
  local out="${repo_root}/out/$1" bag="${root}/yard_bags/$1"
  [[ ! -e "${bag}" ]] || ((print_only)) || die "${bag} exists" 2
  run mkdir -p "${root}/yard_bags"
  run python3 "${repo_root}/sim/scripts/restamp_bag.py" "${out}/bag" "${bag}"
}
yard_run() {  # <name> <arm> <rep>
  local name="$1" arm="$2" rep="$3"
  local out="${repo_root}/out/${name}" bag="${root}/yard_bags/${name}" dir="${root}/yard/${arm}_${rep}"
  fresh "${dir}"
  # --arm R: the clouds reliable, depth 5 (arm R of #159). The shipped best effort input loses clouds of the reliable player
  # before the node (#229: 565 to 597 of 601 in every yard run), and a scan without a status makes the run invalid
  run "${py[@]}" "${repo_root}/sim/scripts/ros_config.py" "${out}" "${dir}/config" --arm R
  # shellcheck disable=SC2046
  set_keys "${dir}/config/config_ros.json" $(arm_keys "${arm}")
  session
  [[ "${arm}" != B ]] || viewer_start "${dir}/view" glim_localization
  # --bound 0 is the shipped max_queued_frames; the topics, the QoS file and the initial pose (in the config) are the sim bag's
  run "${repo_root}/scripts/r2_queue_run.sh" --out "${dir}" --bag "${bag}" --map "${out}/map" --cell "${arm}" --bound 0 \
    --rate 1 --run "${rep}" --config "${dir}/config" --points-topic /sim_eval/lidar/points \
    --play-topics "/sim_eval/imu /sim_eval/lidar/points" --player-qos "${repo_root}/sim/config/bench_play_qos.yaml"
  [[ "${arm}" != B ]] || viewer_stop
}
# one map <label> | harness <arm> <label> <dir> | node <arm> <label> <dir> | yard-bag <name> | yard <name> <arm> <rep>
# (<dir> relative to the root)
cmd_one() {
  if ! ((print_only)) && [[ "${LOCAL_MAP_HOST_CHECKED:-}" != 1 ]]; then
    die "LOCAL_MAP_HOST_CHECKED=1 is not set: a measured run starts only from the host driver, which checks the containers \
and the load before and after it. Run scripts/local_map_measure.sh <subcommand> on the host" 2
  fi
  local what="${1:-}"
  shift || true
  # On a native Linux host the container user (root) owns what the run writes, and the host driver could not write
  # host_check.json next to it: on_exit hands the output root back to the owner of the repository (on the Mac, Docker
  # Desktop keeps the host owner and the chown changes nothing)
  if ! ((print_only)) && ((EUID == 0)); then
    hand_back=1
  fi
  case "${what}" in
    map) map_build "$1" ;;
    harness) ros_env; harness_run "$1" "$2" "${root}/$3" ;;
    node) ros_env; node_run "$1" "$2" "${root}/$3" ;;
    yard-bag) yard_bag "$1" ;;
    yard) ros_env; yard_run "$1" "$2" "$3" ;;
    *) die "unknown run: one ${what} $*" 2 ;;
  esac
}

# --- On the host: one container per run, the session checks of the benchmark around each --------------------------------
host_only() {
  ((print_only)) && return 0
  [[ "${LOCAL_MAP_HOST_CHECKED:-}" != 1 ]] || die "$1 runs on the host; inside the container only 'one' runs" 2
  command -v docker > /dev/null 2>&1 || die "$1 runs on the host: it starts one container per run and checks the \
containers and the load before and after each (docker is missing here)" 2
  [[ -z "${BENCH_LOADAVG:-}" ]] || die "BENCH_LOADAVG is set: the host driver reads the live load only, never a file" 2
  [[ -z "${BENCH_PROC_LOADAVG:-}" ]] || die "BENCH_PROC_LOADAVG is set: the host driver reads the live load only, never a file" 2
  BENCH_LOAD_SYSCTL=1  # the host side only (not exported): on the Mac, its own load from sysctl
  if [[ -z "${host_limit}" ]]; then
    host_limit=1.0
    [[ "$(bench_load_source)" != "sysctl vm.loadavg" ]] || host_limit=4.0
  fi
  echo "local_map_measure: host load from $(bench_load_source), limit ${host_limit}"
}
host_check_ok() {  # <dir>: 0 when <dir>/host_check.json says ok with run exit 0
  python3 - "$1/host_check.json" << 'PY' 2> /dev/null
import json, sys
c = json.load(open(sys.argv[1]))
sys.exit(0 if c.get("ok") is True and c.get("run_exit") == 0 else 1)
PY
}
host_seen=""
host_look() {  # <when> <run>: log the load and the containers
  local load names
  load="$(bench_loadavg)" || load=unreadable
  load="${load} ($(bench_load_source))"
  names="$(docker ps --format '{{.Names}}' | paste -sd, -)" || names=unreadable
  host_seen="load ${load}; containers [${names}]"
  echo "local_map_measure: $1 $2: ${host_seen}"
}
host_foreign() {  # <when> <run>: dies (6) on a foreign or missing container
  local diff
  diff="$(bench_foreign "${expected}")" || die "$1 $2: foreign or missing containers, or docker does not answer: ${diff//$'\n'/ }; \
not started" 6
}
host_load() {  # <when> <run> <what happens>: dies (8) when the load stays high or cannot be read
  local rc=0
  bench_wait_load "${host_limit}" "${load_wait}" || rc=$?
  case "${rc}" in
    0) ;;
    1) die "$1 $2: the host load stayed above ${host_limit} for ${load_wait} s (last ${BENCH_LOAD_READ}): $3" 8 ;;
    *) die "$1 $2: the host load cannot be read ($(bench_load_source)): $3" 8 ;;
  esac
}
host_run() {  # <run directory relative to the root, or ""> <arguments of one...>
  local rel="$1"
  shift
  local what="one $*"
  if ((print_only)); then
    echo "+ host before: ${rel:+skip ${rel} if it holds an ok host_check.json, stop if it has other files; }bench_foreign \
'${expected}', bench_wait_load <host limit> ${load_wait}, bench_foreign; log load, containers"
    echo "+ ${docker_run[*]} env LOCAL_MAP_HOST_CHECKED=1 LOCAL_MAP_ROOT=${root_rel} ... scripts/local_map_measure.sh ${what}"
    cmd_one "$@"
    echo "+ host after: bench_foreign, bench_wait_load; log load, containers${rel:+; write ${rel}/host_check.json}"
    return
  fi
  if [[ -n "${rel}" && -d "${root}/${rel}" && -n "$(ls -A "${root}/${rel}")" ]]; then  # on the host, before any check
    if host_check_ok "${root}/${rel}"; then
      echo "local_map_measure: ${rel} holds a run with an ok host_check.json: kept, skipped"
      return 0
    fi
    die "${root}/${rel} has files without an ok host_check.json: move it away (${rel}.invalid-<k>) and call the subcommand \
again; nothing is overwritten" 2
  fi
  host_foreign before "${what}"
  host_load before "${what}" "not started"
  host_foreign before "${what}"
  host_look before "${what}"
  local before="${host_seen}" rc=0 frc=0 diff v
  local pass=(LOCAL_MAP_HOST_CHECKED=1 "LOCAL_MAP_ROOT=${root_rel}" "LOCAL_MAP_LOAD_LIMIT=${load_limit}"
    "LOCAL_MAP_LOAD_WAIT=${load_wait}")
  for v in LOCAL_MAP_MEASURE_BIN LOCAL_MAP_MAP_COMPILER LOCAL_MAP_COLCON_SETUP; do
    [[ -z "${!v:-}" ]] || pass+=("${v}=${!v}")
  done
  "${docker_run[@]}" env "${pass[@]}" scripts/local_map_measure.sh one "$@" || rc=$?
  diff="$(bench_foreign "${expected}")" || frc=$?
  host_look after "${what}"
  if [[ -n "${rel}" && -d "${root}/${rel}" ]]; then  # empty or absent when this run started (checked above)
    python3 - "${root}/${rel}/host_check.json" "${before}" "${host_seen}" "${expected}" "${frc}" "${rc}" << 'PY'
import json, sys
path, before, after, expected, frc, rc = sys.argv[1:]
json.dump({"before": before, "after": after, "expected_containers": expected, "ok": frc == "0", "run_exit": int(rc)},
          open(path, "w"), indent=2)
PY
  fi
  [[ "${frc}" -eq 0 ]] || die "after ${what}: foreign or missing containers, or docker does not answer: ${diff//$'\n'/ }; \
the run is invalid (host_check.json ok false): move it away and repeat it" 6
  [[ "${rc}" -eq 0 ]] || die "${what} failed (exit ${rc})" "${rc}"
  host_load after "${what}" "the run is kept; the session stops"
  echo "local_map_measure: after ${what}: load ${BENCH_LOAD_READ}"
}

cmd_map() {
  host_only map
  local label=M
  [[ "${1:-}" != --fallback ]] || label=fallback
  ((print_only)) || [[ ! -e "${root}/maps/${label}" ]] || die "${root}/maps/${label} exists" 2
  host_run "" map "${label}"
}
cmd_pilot() {
  host_only pilot
  [[ ! -e "${root}/pilot.json" ]] || die "${root}/pilot.json exists" 2
  [[ -d "${root}/maps/M" ]] || ((print_only)) || die "${root}/maps/M is missing: run map" 2
  host_run pilot/node node today M pilot/node
  host_run pilot/harness harness today M pilot/harness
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
  host_only route
  local label rep arm
  label="$(need_pilot)"
  for rep in $(reps); do for arm in false today opt1 opt2; do
    host_run "route/${arm}_${rep}" harness "${arm}" "${label}" "route/${arm}_${rep}"
  done; done
}
cmd_node_static() {
  host_only node-static
  local label rep arm
  label="$(need_pilot)"
  for rep in $(reps); do for arm in false today opt1; do
    host_run "node_static/${arm}_${rep}" node "${arm}" "${label}" "node_static/${arm}_${rep}"
  done; done
}
cmd_yard() {
  local mode="$1" name="${2:-}"  # record | run
  [[ "${name}" =~ ^[A-Za-z0-9_.-]+$ ]] || die "usage: yard record <name> | yard <name>" 2
  if [[ "${mode}" == record ]]; then
    SIM_WORLD=sim_eval_yard run "${repo_root}/scripts/sim_eval.sh" "${name}"
    return
  fi
  host_only yard
  need_pilot > /dev/null
  local rep arm
  if ((print_only)) || [[ ! -d "${root}/yard_bags/${name}" ]]; then host_run "" yard-bag "${name}"; fi
  for rep in $(reps); do for arm in A B C; do
    host_run "yard/${arm}_${rep}" yard "${name}" "${arm}" "${rep}"
  done; done
}

# The line on_activate of the node logs (localization_node.cpp) once configure and activate succeeded
active_line="]: active: waiting for "
viewer_pid="" bg_pid="" node_pid="" launch_pid=""
on_exit() {  # a failed run stops what it started, each by pid: the viewer, the node (or the children of the launch), the launch
  [[ -z "${viewer_pid}" ]] || kill -TERM "${viewer_pid}" 2> /dev/null || true
  stop_node || echo "local_map_measure: the node did not end within 30 s after TERM and was killed" >&2
  # After the processes are stopped, so that nothing they write on TERM stays root's (one EXIT trap only: this one)
  ((hand_back == 0)) || chown -R "$(stat -c %u:%g "${repo_root}")" "${root}" 2> /dev/null || true
}
hand_back=0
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
          yard) cmd_yard record yard310; cmd_yard run yard310 ;;
          *) die "unknown subcommand ${sub}" 2 ;;
        esac
      done
    done ;;
  map) shift; cmd_map "$@" ;;
  pilot) cmd_pilot ;;
  route) cmd_route ;;
  node-static) cmd_node_static ;;
  yard) if [[ "${2:-}" == record ]]; then cmd_yard record "${3:-}"; else cmd_yard run "${2:-}"; fi ;;
  one) shift; cmd_one "$@" ;;
  *) die "usage: local_map_measure.sh --print [subcommand] | map [--fallback] | pilot | route | node-static | yard record <name> \
| yard <name> (on the host) | one ... (in the container, from the host driver)" 2 ;;
esac
