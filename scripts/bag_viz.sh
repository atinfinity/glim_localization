#!/bin/bash
# RViz2 capture of R1 or R2 on a real bag (docs/sim_eval.md, "Real bag"). Runs on the host, never in CI:
#   scripts/bag_viz.sh <out name> --mode r2|r1-bag|r1-live --bag <dir> --map <dir> --config <dir> --ref <TUM> [--rate R]
# --bag is a rosbag2 directory (sqlite3 or mcap), --map a compiled map (map_compiler output), --config the
# GLIM config directory of the data (topics and extrinsic), --ref a TUM file of GLIM's own trajectory in the
# map frame: its first pose is the initial pose, and the poses are compared with it. The four paths are mounted
# read-only into the containers; the script writes only out/<out name>/ (emptied at the start; refused unless
# an earlier run of this script made it: marker .bag_viz_out). --rate (default 1.0) is the playback speed.
#   1. restamp (sim image)   viz_probe.py bag-info -> bag_info.json; restamp_bag.py: the bag with log time = header
#      stamp, without the LiDAR frames older than the first IMU sample (a localizer cannot use them) -> bag
#   2. capture (sim image, detached)  Xvfb, rviz2 with the shipped glim_localization_ros2/rviz/localization.rviz
#      (the R1 modes remap its R2 topics to /glim_ros), viz_probe.py run and the screen recording
#   3. localize (dev image)  bag_localize.sh: r2 | r1-live: the node and ros2 bag play --clock,
#      started paused and resumed once the nodes have discovered it (wait_graph.py); r1-bag: glim_rosbag
#   4. verdict (sim image)   viz_probe.py verdict: the pass criteria; exit 1 when one fails
# In r2 and r1-live the capture container publishes the message of RViz's 2D Pose Estimate tool once, 60 s into the
# data (/initialpose, stamp 0, the reference pose moved by 0.3 m and 5 deg). r1-bag sends none (the control).
# Result: out/<out name>/viz/sim_viz.webp and sim_viz.png (never commit them), result.json, probe.json, logs.
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
usage="usage: bag_viz.sh <out name> --mode r2|r1-bag|r1-live --bag <dir> --map <dir> --config <dir> --ref <TUM file> [--rate R]"
[[ $# -ge 1 ]] || { echo "${usage}" >&2; exit 2; }
name="$1"
shift
[[ "${name}" =~ ^[A-Za-z0-9_.-]+$ && "${name}" != . && "${name}" != .. ]] \
  || { echo "bag_viz: out name: letters, digits, _ . -" >&2; exit 2; }
mode="" bag="" map="" config="" ref="" rate=1.0
while [[ $# -gt 0 ]]; do
  [[ $# -ge 2 ]] || { echo "bag_viz: $1 needs a value" >&2; echo "${usage}" >&2; exit 2; }
  case "$1" in
    --mode) mode="$2" ;;
    --bag) bag="$2" ;;
    --map) map="$2" ;;
    --config) config="$2" ;;
    --ref) ref="$2" ;;
    --rate) rate="$2" ;;
    *) echo "bag_viz: unknown option $1" >&2; echo "${usage}" >&2; exit 2 ;;
  esac
  shift 2
done
case "${mode}" in
  r2) prefix=/glim_localization; send=(--send-initialpose) ;;
  r1-live) prefix=/glim_ros; send=(--send-initialpose) ;;
  r1-bag) prefix=/glim_ros; send=() ;;
  *) echo "bag_viz: --mode must be r2, r1-bag or r1-live" >&2; exit 2 ;;
esac
[[ "${rate}" =~ ^[0-9]+(\.[0-9]+)?$ && ! "${rate}" =~ ^0+(\.0+)?$ ]] \
  || { echo "bag_viz: rate must be a positive number" >&2; exit 2; }
for v in bag map config; do
  [[ -d "${!v}" ]] || { echo "bag_viz: --${v} ${!v:-<missing>} is not a directory" >&2; exit 2; }
  printf -v "${v}" '%s' "$(cd "${!v}" && pwd)"
done
[[ -f "${ref}" ]] || { echo "bag_viz: --ref ${ref:-<missing>} is not a file" >&2; exit 2; }
ref="$(cd "$(dirname "${ref}")" && pwd)/$(basename "${ref}")"

host_out="${repo_root}/out/${name}"
# The directory is emptied at the start: an input inside it would be deleted
for v in bag map config ref; do
  case "${!v}/" in
    "${host_out}/"*) echo "bag_viz: --${v} is inside out/${name}, which this script empties" >&2; exit 2 ;;
  esac
done
out="/ws/out/${name}"
compose=(docker compose -f "${repo_root}/docker/sim/compose.yaml")
project="${COMPOSE_PROJECT_NAME:-glim_localization_sim}"
ros_env=(-e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}" -e ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET)
capture="${project}-bagviz-capture"
localize="${project}-bagviz-localize"
remove_containers() { docker rm -f "${capture}" "${localize}" > /dev/null 2>&1 || true; }
run() {  # <service> <command...>: `compose run` with the options of the call before the service
  "${compose[@]}" run --rm -T "$@"
}

# Only a directory this script created (marker) is emptied. The outputs belong to the container user, so
# they are deleted inside a container.
marker_name=.bag_viz_out
if [[ -L "${host_out}" || -L "${host_out}/${marker_name}" ]]; then
  echo "FAIL: ${host_out} or its marker is a symlink" >&2
  exit 1
fi
if [[ -e "${host_out}" && ! -f "${host_out}/${marker_name}" ]]; then
  echo "FAIL: ${host_out} exists and was not created by bag_viz.sh (no ${marker_name}); choose another out name" >&2
  exit 1
fi
mkdir -p "${repo_root}/out"

# `compose build` is not run: it would rebuild the images this script only uses
start=${SECONDS}
echo "bag_viz: 1/4 restamp the bag"
run -v "${bag}:/data/bag:ro" -v "${config}:/data/config:ro" sim bash -c 'set -e; rm -rf "$1"; mkdir -p "$1/viz/logs"
  echo "created by scripts/bag_viz.sh; emptied at the start of every run" > "$1/$2"
  python3 sim/scripts/viz_probe.py bag-info /data/bag /data/config "$1/bag_info.json"
  python3 sim/scripts/restamp_bag.py /data/bag "$1/bag" \
    --not-before-topic "$(python3 -c "import json, sys; print(json.load(open(sys.argv[1]))[\"imu_topic\"])" "$1/bag_info.json")"' _ "${out}" "${marker_name}"
frames="$(python3 -c 'import json, sys; print(json.load(open(sys.argv[1]))["frames"])' "${host_out}/bag_info.json")"
duration="$(python3 -c 'import json, sys; print(json.load(open(sys.argv[1]))["duration_s"])' "${host_out}/bag_info.json")"
seconds="$(python3 -c 'import sys; print(round(float(sys.argv[1]) / float(sys.argv[2]) * 1.1 + 10, 1))' "${duration}" "${rate}")"
speedup="${SIM_VIZ_SPEEDUP:-3}"
size="${SIM_VIZ_SIZE:-1400x900}"  # the window geometry of the shipped config
crop="${SIM_VIZ_CROP:-${size/x/:}:0:0}"  # the whole screen: the shipped config has its panels

remap=""
# The recording starts at the first pose: the paused player already publishes /clock before the playback
wait_topic=/glim_localization/pose
if [[ "${mode}" != r2 ]]; then
  wait_topic=/glim_ros/pose
  # The shipped RViz config shows the R2 node's topics; GLIM's node is glim_ros (see localization_r1.launch.py)
  for topic in map local_map aligned_points pose odometry; do
    remap+=" -r /glim_localization/${topic}:=/glim_ros/${topic}"
  done
fi

echo "bag_viz: 2/4 start the capture (${seconds} s)"
# A container of an earlier run (also one that was interrupted) could play into this run: remove both by name
remove_containers
trap remove_containers EXIT
trap 'exit 130' INT TERM  # the EXIT trap runs, and the containers go with it
"${compose[@]}" run -d --name "${capture}" "${ros_env[@]}" -v "${ref}:/data/ref.txt:ro" \
  -e SIM_VIZ_RVIZ=/ws/src/glim_localization/glim_localization_ros2/rviz/localization.rviz \
  -e SIM_VIZ_REMAP="${remap}" -e SIM_VIZ_WAIT_TOPIC="${wait_topic}" -e SIM_VIZ_CROP="${crop}" \
  -e SIM_VIZ_SIZE="${size}" \
  -e SIM_VIZ_QUALITY -e SIM_VIZ_WAIT \
  sim bash -c 'out="$1"; shift
    python3 sim/scripts/viz_probe.py run --prefix "$1" --ref /data/ref.txt --out "${out}/probe.json" \
      --rviz-config "${SIM_VIZ_RVIZ}" \
      --timeout "$((${SIM_VIZ_WAIT:-1800} + ${2%.*} + 600))" "${@:4}" > "${out}/viz/logs/probe.log" 2>&1 &
    probe=$!
    cap=0
    sim/scripts/viz_capture.sh "${out}" "$2" "$3" || cap=$?
    pr=0
    wait "${probe}" || pr=$?
    echo "viz_capture exit ${cap}, viz_probe exit ${pr}"
    [[ ${cap} == 0 && ${pr} == 0 ]]' _ "${out}" "${prefix}" "${seconds}" "${speedup}" ${send[@]+"${send[@]}"} > /dev/null

echo "bag_viz: 3/4 localize (${mode}, rate ${rate})"
# In the background, so that a capture that died is noticed while the playback goes on
run --name "${localize}" "${ros_env[@]}" -v "${map}:/data/map:ro" -v "${config}:/data/config:ro" -v "${ref}:/data/ref.txt:ro" \
  -e BAG_VIZ_DISCOVERY_TIMEOUT -e BAG_VIZ_MARGIN -e BAG_VIZ_DELAY -e BAG_VIZ_START_OFFSET loc sim/scripts/bag_localize.sh "${out}" "${mode}" "${rate}" &
localize_pid=$!
while kill -0 "${localize_pid}" 2> /dev/null; do
  if [[ "$(docker inspect -f '{{.State.Running}}' "${capture}" 2> /dev/null || echo false)" != true ]] \
     && [[ "$(docker inspect -f '{{.State.ExitCode}}' "${capture}" 2> /dev/null || echo 1)" != 0 ]]; then
    echo "FAIL: the capture died during the playback (out/${name}/viz/logs)" >&2
    docker rm -f "${localize}" > /dev/null 2>&1 || true
    wait "${localize_pid}" || true
    exit 1
  fi
  sleep 2
done
wait "${localize_pid}"

# The playback is over: the capture needs its recording time and the encoding, not the topic wait. Without
# a limit, a capture that never saw the topic (no discovery) would block for SIM_VIZ_WAIT.
deadline=$((SECONDS + $(python3 -c 'import sys; print(int(float(sys.argv[1])) + 300)' "${seconds}")))
while [[ "$(docker inspect -f '{{.State.Running}}' "${capture}")" == true ]]; do
  (( SECONDS < deadline )) || { echo "FAIL: the capture did not finish (out/${name}/viz/logs)" >&2; exit 1; }
  sleep 2
done
status="$(docker inspect -f '{{.State.ExitCode}}' "${capture}")"
docker logs "${capture}" 2>&1 | tail -n 5
[[ "${status}" == 0 ]] || { echo "FAIL: the capture exited with ${status} (out/${name}/viz/logs)" >&2; exit 1; }

echo "bag_viz: 4/4 verdict"
verdict=0
run sim python3 sim/scripts/viz_probe.py verdict --mode "${mode}" --out-dir "${out}" --frames "${frames}" \
  --crop "${crop}" || verdict=$?
echo "bag_viz: done in $((SECONDS - start)) s; out/${name}/viz/sim_viz.webp, sim_viz.png and result.json"
exit "${verdict}"
