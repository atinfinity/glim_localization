#!/bin/bash
# One run of the R2 node with a bound on its input queue (max_queued_frames), played from a bag at a rate. Inside the
# dev container, after build_colcon.sh:
#   scripts/r2_queue_run.sh --out <dir> --bag <bag> --map <map> --cell <name> --bound <n> --rate <r> --run <i> \
#     [--attempt <n>] [--start-offset <s>] [--config <dir>] [--points-topic <t>] [--play-topics "<t> ..."] \
#     [--drain-timeout <s>] [--quiet <s>] [--player-qos <file>]
# Steps: the shipped launch with use_sim_time and a copy of the shipped parameter file whose max_queued_frames is
# --bound (shipped QoS, shipped config unless --config); sim/scripts/queue_recorder.py; wait until the node is active;
# `ros2 bag play --clock 200 --rate R --start-offset S` started paused, resumed once it is visible and the node has
# matched it; wait until the queue has drained (a status at the stamp of the last scan, or no status for --quiet s
# after the player ended, or --drain-timeout s); deactivate and stop the node, then the recorder.
# Writes <out>/{status.csv,pose.csv,run.json,node.log,play.log,launch.txt} (the 7 columns of status.csv, how to count its frame statuses and the run.json keys are in queue_recorder.py, plus
# run.json "drain": last_stamp, quiet or timeout, and "player_exit"). <out> is emptied of these names first.
# --player-qos: a QoS override file for the player (`ros2 bag play --qos-profile-overrides-path`); its topics must be the
# played topics (sim/config/os1_128_queue_player_qos.yaml is for the OS1-128 bag). run.json "player_qos": its path, SHA-256 and "applied" (an override line in play.log for every played topic; else
# harness_failed is true), or null. The keys of the file must equal the played topics (exit 2 before the launch).
# A run that did not play (the node was not active, or the player failed) still has a run.json, with scans_played 0.
# scans_played is the count of the bag from the start offset, assumed from the exit 0 of the player (not measured); drain
# can show quiet when the status stamp differs from the header stamp of the last scan (a point time offset).
# Exit 0 when run.json was written, whatever the result; the verdict reads it. Exit 1 on a failure of the harness.
set -eo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
usage="usage: r2_queue_run.sh --out <dir> --bag <bag> --map <map> --cell <name> --bound <n> --rate <r> --run <i> [--attempt <n>] [--start-offset <s>] [--config <dir>] [--points-topic <t>] [--play-topics \"<t> ...\"] [--drain-timeout <s>] [--quiet <s>] [--player-qos <file>]"
out="" bag="" map="" cell="" bound="" rate="" run_index="" attempt=1 start_offset=0 config="" player_qos=""
points_topic=/points play_topics="/imu /points /initialpose" drain_timeout=180 quiet=5
while [[ $# -gt 0 ]]; do
  [[ $# -ge 2 ]] || { echo "${usage}" >&2; exit 2; }
  case "$1" in
    --out) out="$2" ;; --bag) bag="$2" ;; --map) map="$2" ;; --cell) cell="$2" ;; --bound) bound="$2" ;;
    --rate) rate="$2" ;; --run) run_index="$2" ;; --attempt) attempt="$2" ;; --start-offset) start_offset="$2" ;;
    --config) config="$2" ;; --points-topic) points_topic="$2" ;; --play-topics) play_topics="$2" ;;
    --drain-timeout) drain_timeout="$2" ;; --quiet) quiet="$2" ;; --player-qos) player_qos="$2" ;;
    *) echo "${usage}" >&2; exit 2 ;;
  esac
  shift 2
done
for v in out bag map cell bound rate run_index; do
  [[ -n "${!v}" ]] || { echo "${usage}" >&2; exit 2; }
done
# The numbers go into JSON, commands and bash arithmetic: only plain numbers (.5 and 4. are fine), the rate above 0.
# Integers are normalized in base 10 (01 and 08 are valid JSON and not octal)
number='^([0-9]+\.?[0-9]*|\.[0-9]+)$'
for v in bound run_index attempt drain_timeout quiet; do
  [[ "${!v}" =~ ^[0-9]+$ ]] || { echo "FAIL: --${v//_/-} must be a non-negative integer, got '${!v}'" >&2; exit 2; }
  printf -v "${v}" '%d' "$((10#${!v}))"
done
for v in rate start_offset; do
  [[ "${!v}" =~ ${number} ]] || { echo "FAIL: --${v//_/-} must be a number, got '${!v}'" >&2; exit 2; }
  printf -v "${v}" '%.10g' "${!v}"
done
awk -v r="${rate}" 'BEGIN { exit !(r > 0) }' || { echo "FAIL: --rate must be above 0, got '${rate}'" >&2; exit 2; }
[[ "${cell}" =~ ^[A-Za-z0-9_-]+$ ]] || { echo "FAIL: --cell must be letters, digits, _ and -, got '${cell}'" >&2; exit 2; }
test -e "${bag}" || { echo "FAIL: ${bag} is missing" >&2; exit 1; }
[[ -z "${player_qos}" || -f "${player_qos}" ]] || { echo "FAIL: --player-qos ${player_qos} is not a file" >&2; exit 1; }
if [[ -n "${player_qos}" ]]; then  # the keys of the override file must be exactly the played topics (an extra key is ignored, a missing one is not overridden)
  python3 - "${player_qos}" "${play_topics}" << 'PY' || exit 2
import sys, yaml
d = yaml.safe_load(open(sys.argv[1]))
if not isinstance(d, dict) or not d:
    sys.exit("FAIL: --player-qos is not a mapping of topics")
keys, topics = {str(k) for k in d}, set(sys.argv[2].split())
if keys != topics:
    sys.exit("FAIL: --player-qos keys differ from the played topics: only in the file: " + " ".join(sorted(keys - topics))
             + "; only played: " + " ".join(sorted(topics - keys)))
PY
fi
test -e "${map}" || { echo "FAIL: ${map} is missing" >&2; exit 1; }
colcon_setup="${QUEUE_RUN_COLCON_SETUP:-/ws/build/colcon/install/setup.bash}"
test -f "${colcon_setup}" || { echo "FAIL: the ROS packages are not built (run build_colcon.sh)" >&2; exit 1; }
set +u
# shellcheck disable=SC1090
source "${colcon_setup}"
set -u
# Keep DDS discovery on this host, so that runs in other containers on one network do not meet
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
node=/glim_localization
node_exe=lib/glim_localization_ros2/glim_localization_node
recorder="${repo_root}/sim/scripts/queue_recorder.py"

out="$(realpath -m -- "${out}")"
mkdir -p "${out}"
rm -f "${out}"/{status.csv,pose.csv,run.json,meta.json,node.log,play.log,recorder.log,stop.log,launch.txt,params.yaml,.ready,.done,.progress}

# The shipped parameter file with the bound; exactly one line changes
shipped="$(ros2 pkg prefix --share glim_localization_ros2)/config/localization.param.yaml"
python3 - "${shipped}" "${out}/params.yaml" "${bound}" << 'PY'
import re, sys
text = open(sys.argv[1]).read()
new, n = re.subn(r"(?m)^(\s*max_queued_frames:\s*)\S+", r"\g<1>" + sys.argv[3], text)
assert n == 1, "max_queued_frames not found exactly once in " + sys.argv[1]
open(sys.argv[2], "w").write(new)
PY
launch=(ros2 launch glim_localization_ros2 localization.launch.py use_sim_time:=true
        params_file:="${out}/params.yaml" map_path:="${map}")
[[ -z "${config}" ]] || launch+=(config_path:="${config}")
printf '%q ' "${launch[@]}" > "${out}/launch.txt"
echo >> "${out}/launch.txt"

# The override file of the player: path and SHA-256 for run.json (null without one)
player_qos_json="$(python3 - "${player_qos}" << 'PY'
import hashlib, json, os, sys
path = sys.argv[1]
print(json.dumps({"path": os.path.realpath(path), "sha256": hashlib.sha256(open(path, "rb").read()).hexdigest()} if path else None))
PY
)"
player_qos_args=()
[[ -z "${player_qos}" ]] || player_qos_args=(--qos-profile-overrides-path "${player_qos}")

# What the player plays: the scans from the start offset, and the stamp of the last one
info="$(python3 "${recorder}" bag-info "${bag}" "${points_topic}" "${start_offset}")"
scans_in_bag="$(python3 -c 'import json, sys; print(json.loads(sys.argv[1])["scans"])' "${info}")"
last_stamp="$(python3 -c 'import json, sys; print(json.loads(sys.argv[1])["last_stamp"])' "${info}")"
echo "r2_queue_run: ${cell} run ${run_index} attempt ${attempt}: bound ${bound}, rate ${rate}, ${scans_in_bag} scans from ${start_offset} s"

pgrep -f "${node_exe}( |$)" > /dev/null && { echo "FAIL: a glim_localization_node is already running" >&2; exit 1; }
launch_pid="" recorder_pid="" player_pid=""
stop_all() {
  if [[ -n "${player_pid}" ]]; then kill -TERM "${player_pid}" 2> /dev/null || true; wait "${player_pid}" 2> /dev/null || true; player_pid=""; fi
  if [[ -n "${launch_pid}" ]]; then
    # Deactivate first: the node logs its stopping summary there, and a signal alone does not run it
    for _ in 1 2 3; do
      timeout 30 ros2 lifecycle set "${node}" deactivate >> "${out}/stop.log" 2>&1 || true
      ros2 lifecycle get "${node}" 2>> "${out}/stop.log" | tee -a "${out}/stop.log" | grep -q '^inactive' && break
    done
    for _ in $(seq 20); do grep -q 'stopping: received' "${out}/node.log" && break; sleep 0.5; done  # the launch writes the log late
    sleep 1
    # TERM to `ros2 launch` alone can orphan the node (it would answer the next run), so stop the node itself first
    pkill -TERM -f "${node_exe}( |$)" 2> /dev/null || true
    for _ in $(seq 40); do pgrep -f "${node_exe}( |$)" > /dev/null || break; sleep 0.5; done
    pkill -KILL -f "${node_exe}( |$)" 2> /dev/null || true
    kill -TERM "${launch_pid}" 2> /dev/null || true
    for _ in $(seq 60); do kill -0 "${launch_pid}" 2> /dev/null || break; sleep 0.5; done
    kill -KILL "${launch_pid}" 2> /dev/null || true
    wait "${launch_pid}" 2> /dev/null || true
    launch_pid=""
  fi
}
cleanup() {
  stop_all
  if [[ -n "${recorder_pid}" ]]; then kill -TERM "${recorder_pid}" 2> /dev/null || true; wait "${recorder_pid}" 2> /dev/null || true; fi
}
trap cleanup EXIT
# bash is PID 1 in the container, which ignores signals without a handler: exit so that the trap runs
trap 'exit 130' INT TERM

"${launch[@]}" > "${out}/node.log" 2>&1 &
launch_pid=$!
# Replaced before the recorder stops; a harness that fails first leaves this: run.json then says harness_failed
cat > "${out}/meta.json" << JSON
{"cell": "${cell}", "rate": ${rate}, "bound": ${bound}, "run_index": ${run_index}, "attempt": ${attempt}, "player_qos": ${player_qos_json}, "harness_failed": true}
JSON
python3 "${recorder}" record --out "${out}" --meta "${out}/meta.json" --node-log "${out}/node.log" --node "${node}" \
  --last-stamp "${last_stamp}" --done-file "${out}/.done" --progress-file "${out}/.progress" --ready-file "${out}/.ready" \
  > "${out}/recorder.log" 2>&1 &
recorder_pid=$!
for _ in $(seq 60); do test -e "${out}/.ready" && break; sleep 0.5; done
test -e "${out}/.ready" || { cat "${out}/recorder.log" >&2; echo "FAIL: the recorder did not start" >&2; exit 1; }

active=false
for _ in $(seq 240); do
  if ros2 lifecycle get "${node}" 2> /dev/null | grep -q '^active'; then active=true; break; fi
  kill -0 "${launch_pid}" 2> /dev/null || break
  sleep 0.5
done
echo "r2_queue_run: node active: ${active}"

scans_played=0 player_exit=null drain=none load1=null
if [[ "${active}" == true ]]; then
  # shellcheck disable=SC2086
  ros2 bag play "${bag}" --clock 200 --rate "${rate}" --start-offset "${start_offset}" --start-paused \
    ${player_qos_args[@]+"${player_qos_args[@]}"} --disable-keyboard-controls --topics ${play_topics} > "${out}/play.log" 2>&1 &
  player_pid=$!
  ready=false
  for _ in $(seq 120); do
    kill -0 "${player_pid}" 2> /dev/null || break
    if ros2 service list 2> /dev/null | grep -qx /rosbag2_player/resume \
      && grep -Eq "matched publishers on ${points_topic}: [1-9]" "${out}/node.log"; then ready=true; break; fi
    sleep 0.5
  done
  if [[ "${ready}" == true ]]; then
    sleep 2  # discovery in the other direction (the player's writers and the node's readers)
    ros2 service call /rosbag2_player/resume rosbag2_interfaces/srv/Resume "{}" > /dev/null
    status=0
    wait "${player_pid}" || status=$?
    player_pid=""
    player_exit="${status}"
    [[ "${status}" -ne 0 ]] || scans_played="${scans_in_bag}"
    # Drained: a status at the last scan's stamp; or no status for --quiet s (a dropped last scan has none); or timeout
    drain=timeout
    end=$((SECONDS + drain_timeout))
    quiet_start="${SECONDS}"
    while ((SECONDS < end)); do
      if [[ -e "${out}/.done" ]]; then drain=last_stamp; break; fi
      if [[ -e "${out}/.progress" ]]; then
        age="$(python3 -c 'import os, sys, time; print(int(time.time() - os.path.getmtime(sys.argv[1])))' "${out}/.progress")"
      else
        age=$((SECONDS - quiet_start))
      fi
      if ((age >= quiet && SECONDS - quiet_start >= quiet)); then drain=quiet; break; fi
      sleep 0.5
    done
    load1="$(cut -d' ' -f1 /proc/loadavg)"
  else
    echo "r2_queue_run: the player or the node connection was not ready" >&2
  fi
fi

stop_all  # the node writes its stopping line; the recorder reads it
# With an override file every played topic needs its "Overriding QoS profile" line in play.log; else the run is void
qos_applied=null
if [[ -n "${player_qos}" ]]; then
  qos_applied=true
  for t in ${play_topics}; do
    found=false  # the topic ends the line: /imu_raw does not satisfy /imu
    while IFS= read -r line; do
      line="${line%"${line##*[![:space:]]}"}"
      [[ "${line}" == *"Overriding QoS profile for topic ${t}" ]] && found=true
    done < <(cat "${out}/play.log" 2> /dev/null)
    [[ "${found}" == true ]] || qos_applied=false
  done
  [[ "${qos_applied}" == true ]] || echo "FAIL: the player did not override the QoS of every played topic: the run is void" >&2
fi
python3 - "${out}/meta.json" "${player_qos_json}" "${qos_applied}" << PY
import json, sys
json.dump({
    "cell": "${cell}", "rate": float("${rate}"), "bound": int("${bound}"), "run_index": int("${run_index}"),
    "attempt": int("${attempt}"), "scans_played": int("${scans_played}"), "active_before_play": "${active}" == "true",
    "load1": json.loads("${load1}"), "player_exit": json.loads("${player_exit}"), "drain": "${drain}", "start_offset": float("${start_offset}"),
    "player_qos": dict(json.loads(sys.argv[2]), applied=json.loads(sys.argv[3])) if sys.argv[3] != "null" else None,
    "harness_failed": sys.argv[3] == "false",
}, open(sys.argv[1], "w"), indent=2)
PY
sleep 1
kill -TERM "${recorder_pid}" 2> /dev/null || true
wait "${recorder_pid}" || { cat "${out}/recorder.log" >&2; echo "FAIL: the recorder" >&2; recorder_pid=""; exit 1; }
recorder_pid=""
tail -n 1 "${out}/recorder.log"
test -f "${out}/run.json" || { echo "FAIL: no run.json" >&2; exit 1; }
