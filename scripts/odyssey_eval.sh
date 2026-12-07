#!/bin/bash
# Independent-traversal evaluation on Odyssey: build a GLIM map from one run, localize a second run of the same route on
# it and compare with that run's ground truth. Run inside the container, never in CI (real data):
#   scripts/odyssey_eval.sh <map run dataset> <query run dataset> <out dir> <run name>
# Both datasets come from scripts/odyssey_to_replay.py. Nothing is deleted or overwritten: the map (<out>/map) is built
# once and reused only while its inputs (dataset, mapping config with T_LIDAR_IMU, tools, libraries and GLIM modules, hashed
# by smoke_map_cache.py) are unchanged; otherwise use another <out>. <out>/<run name> must not exist. Steps:
#   1. glim_localization_mapper + map_compiler on the map run
#   2. odyssey_align.py prepare: rigid fit of the GLIM map trajectory to the map run's GT, then the query GT goes into
#      the map frame through both runs' ECEF georeference; the initial pose and velocity come from the query GT
#   3. glim_localization_replay on the query run, REPLAYS times, into <out>/<run name>/replay_1, replay_2, ...
#   4. evaluate.py (absolute error in the map frame, no realignment) and odyssey_align.py compare (reference only)
# The alignment is fixed by the map run alone; the query run's estimate is never used to fit anything in step 4.
# Environment:
#   MAP_ONLY           1: stop after step 1 (build or reuse the map, print mapper_summary.json); <run name> is not made
#   REPLAYS            number of replays (default 1)
#   INIT_OFFSET        start of the localization after the first query frame [s] (default 0)
#   INIT_PERTURB       "dx dy dyaw_deg": known error added to the initial pose in the map frame (default "0 0 0").
#                      The initial pose is the query GT, so without it the start is an oracle.
#   FIT_FROM, FIT_TO   map run stamps [s]: fit the map to the GT on this window only (odyssey_align.py --fit-from/--fit-to; default all)
#   SETTLE             evaluate.py --settle (default 3)
#   REPLAY_ARGS        extra replay arguments
#   LOCALIZATION_CONFIG  directory whose *.json is the localization config (default glim_localization/config)
#   T_LIDAR_IMU        extrinsic written to the configs (default identity: the M300 output is in the LiDAR frame)
#   ODYSSEY_BUILD_DIR  build directory with tools/ (default /ws/build/core)
set -euo pipefail

usage="usage: odyssey_eval.sh <map run dataset> <query run dataset> <out dir> <run name>"
[ "$#" -eq 4 ] || { echo "${usage}" >&2; exit 2; }
for arg in "$@"; do
  case "${arg}" in '' | -*) echo "${usage}" >&2; exit 2 ;; esac
done
case "$4" in */* | . | .. | map | map.incomplete | *[!A-Za-z0-9._-]*) echo "FAIL: bad run name '$4'" >&2; exit 2 ;; esac
map_data="$(realpath -- "$1")"
query_data="$(realpath -- "$2")"
out="$(realpath -m -- "$3")"
run="${out}/$4"
repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
build_dir="${ODYSSEY_BUILD_DIR:-/ws/build/core}"
: "${GLIM_LOC_PYTHON:?GLIM_LOC_PYTHON is not set (run inside the dev container)}"
export PYTHONDONTWRITEBYTECODE=1
py() { env -u PYTHONPATH "${GLIM_LOC_PYTHON}" "$@"; }
t_lidar_imu="${T_LIDAR_IMU:-0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0}"
init_offset="${INIT_OFFSET:-0}"
read -r -a init_perturb <<<"${INIT_PERTURB:-0 0 0}"
replays="${REPLAYS:-1}"
settle="${SETTLE:-3}"
map_only="${MAP_ONLY:-}"
fit_window=()
[ -z "${FIT_FROM:-}" ] || fit_window+=(--fit-from "${FIT_FROM}")
[ -z "${FIT_TO:-}" ] || fit_window+=(--fit-to "${FIT_TO}")
number='^[-+]?([0-9]+\.?[0-9]*|\.[0-9]+)([eE][-+]?[0-9]{1,2})?$'
plain='^[-+]?([0-9]+|[0-9]*\.[0-9]+)$'  # argparse takes -1e-1 and -5. for options
[[ "${map_only}" =~ ^[01]?$ ]] || { echo "FAIL: MAP_ONLY must be empty, 0 or 1, not '${map_only}'" >&2; exit 2; }
[[ "${replays}" =~ ^[1-9][0-9]{0,3}$ ]] || { echo "FAIL: REPLAYS must be a positive integer, not '${replays}'" >&2; exit 2; }
[ "${#init_perturb[@]}" -eq 3 ] || { echo "FAIL: INIT_PERTURB needs 3 numbers" >&2; exit 2; }
for value in "${fit_window[@]}"; do
  [[ "${value}" == --* || "${value}" =~ ${plain} ]] || { echo "FAIL: FIT_FROM and FIT_TO must be plain decimal stamps, not '${value}'" >&2; exit 2; }
done
for value in "${init_perturb[@]}"; do
  [[ "${value}" =~ ${plain} ]] || { echo "FAIL: INIT_PERTURB: '${value}' is not a plain decimal number" >&2; exit 2; }
done
[[ "${init_offset}" =~ ${number} && "${init_offset}" != -* ]] || { echo "FAIL: INIT_OFFSET must be a number >= 0, not '${init_offset}'" >&2; exit 2; }
[[ "${settle}" =~ ${number} && "${settle}" != -* ]] || { echo "FAIL: SETTLE must be a number >= 0, not '${settle}'" >&2; exit 2; }
IFS=', ' read -r -a extrinsic <<<"${t_lidar_imu}"
[ "${#extrinsic[@]}" -eq 7 ] || { echo "FAIL: T_LIDAR_IMU needs 7 numbers" >&2; exit 2; }
for value in "${extrinsic[@]}"; do
  [[ "${value}" =~ ${number} ]] || { echo "FAIL: T_LIDAR_IMU: '${value}' is not a number" >&2; exit 2; }
done

mapper="${build_dir}/tools/glim_localization_mapper"
compiler="${build_dir}/tools/map_compiler"
replay="${build_dir}/tools/glim_localization_replay"
for tool in "${mapper}" "${compiler}" "${replay}"; do
  test -x "${tool}" || { echo "FAIL: ${tool} not built (run build_core.sh first)" >&2; exit 1; }
done
for data in "${map_data}" "${query_data}"; do
  for name in meta.json imu.csv traj_gt.txt geo.json; do
    test -f "${data}/${name}" || { echo "FAIL: ${data} has no ${name} (convert it with odyssey_to_replay.py)" >&2; exit 1; }
  done
  # The ground truth of a dataset is T_world_imu for the extrinsic it was converted with
  py - "${data}/meta.json" "${extrinsic[@]}" <<'PY' || exit 1
import json, sys
try:
    want = [float(v) for v in json.load(open(sys.argv[1]))["conversion"]["T_lidar_imu"]]
except (KeyError, TypeError, ValueError) as error:
    sys.exit("FAIL: %s has no usable conversion.T_lidar_imu (%r)" % (sys.argv[1], error))
got = [float(v) for v in sys.argv[2:]]
if len(want) != 7 or any(abs(a - b) > 1e-9 for a, b in zip(want, got)):
    sys.exit("FAIL: T_LIDAR_IMU is %s but %s was converted with %s" % (got, sys.argv[1], want))
PY
done
case "${out}" in
  "${map_data}" | "${map_data}"/* | "${query_data}" | "${query_data}"/*)
    echo "FAIL: the output directory is inside a dataset: ${out}" >&2; exit 1 ;;
esac
[ ! -e "${run}" ] || { echo "FAIL: ${run} exists; use another run name" >&2; exit 1; }
# The replay applies the pose at the first frame at or after --init-stamp; a stamp 1 us before the frame keeps the
# rounding of the stamps (about 0.2 us in float64) from moving it to the next frame
init_stamps="$(py - "${query_data}" "${init_offset}" <<'PY'
import os, sys
stamps = sorted(int(n[:-4]) for n in os.listdir(os.path.join(sys.argv[1], "points")) if n.endswith(".bin"))
if not stamps or float(sys.argv[2]) * 1e9 > stamps[-1] - stamps[0]:
    sys.exit("FAIL: INIT_OFFSET %s s is after the last query frame" % sys.argv[2])
start = stamps[0] + int(round(float(sys.argv[2]) * 1e9))
frame = min(s for s in stamps if s >= start)
for stamp in (frame, frame - 1000):
    print("%d.%09d" % divmod(stamp, 10**9))
PY
)"
init_stamp="$(sed -n 1p <<<"${init_stamps}")"
init_stamp_replay="$(sed -n 2p <<<"${init_stamps}")"
mkdir -p "${out}"

set_extrinsic() {  # <config_sensors.json>
  py - "$1" "${extrinsic[@]}" <<'PY'
import re, sys
path, value = sys.argv[1], ", ".join(repr(float(v)) for v in sys.argv[2:])
text = open(path).read()
new, n = re.subn(r'"T_lidar_imu"\s*:\s*\[[^\]]*\]', '"T_lidar_imu": [%s]' % value, text)
assert n == 1, "T_lidar_imu not found"
open(path, "w").write(new)
PY
}

elapsed() { awk -v a="$1" -v b="${EPOCHREALTIME}" 'BEGIN { printf "%.1f", b - a }'; }

# 1. Map, built in map.incomplete and renamed when it passed. The key names everything the map depends on.
map="${out}/map"
cache_tool="${repo_root}/scripts/smoke_map_cache.py"
work="$(mktemp -d)"
cp -r "${repo_root}/glim_localization/config/mapping_cpu" "${work}/config_mapping"
set_extrinsic "${work}/config_mapping/config_sensors.json"
py "${cache_tool}" key --out "${work}/key.json" --input "data=${map_data}" --input "mapping_config=${work}/config_mapping" \
  --value "T_LIDAR_IMU=${extrinsic[*]}" --binary "${mapper}" --binary "${compiler}" --modules "${work}/config_mapping" > /dev/null
if [ -e "${map}" ]; then
  reason="$(py "${cache_tool}" check --entry "${map}" --key "${work}/key.json")" || {
    echo "FAIL: ${map} does not match the inputs: ${reason}; use another output directory" >&2; exit 1; }
  echo "== reusing the map in ${map}"
else
  build="${out}/map.incomplete"
  mkdir "${build}" || { echo "FAIL: ${build} is left from a failed build; use another output directory" >&2; exit 1; }
  cp -r "${work}/config_mapping" "${build}/config_mapping"
  echo "== mapper on $(basename "${map_data}")"
  start="${EPOCHREALTIME}"
  status=0
  "${mapper}" --data "${map_data}" --config "${build}/config_mapping" --out "${build}" > "${build}/mapper.log" 2>&1 || status=$?
  grep -v "param \|use default_value" "${build}/mapper.log" | tail -n 8 || true
  if [ "${status}" -ne 0 ] || grep -q '"failed": true' "${build}/mapper_summary.json" 2>/dev/null || [ ! -d "${build}/dump" ]; then
    echo "FAIL: the mapper exited ${status} or reported failed" >&2; exit 1
  fi
  echo "time: mapper $(elapsed "${start}") s"
  start="${EPOCHREALTIME}"
  "${compiler}" "${build}/dump" "${build}/compiled" 2>&1 | tail -3
  echo "time: map_compiler $(elapsed "${start}") s"
  py "${cache_tool}" seal --entry "${build}" --key "${work}/key.json" || { echo "FAIL: the new map failed validation" >&2; exit 1; }
  mv -T "${build}" "${map}"
fi
cat "${map}/mapper_summary.json"
[ "${map_only}" != 1 ] || exit 0

# 2. Alignment and initial state
mkdir "${run}" || { echo "FAIL: ${run} exists; use another run name" >&2; exit 1; }
py "${repo_root}/scripts/odyssey_align.py" prepare --map-data "${map_data}" --map-traj "${map}/traj_glim.txt" \
  --query-data "${query_data}" --out "${run}/align" --init-stamp "${init_stamp}" --init-perturb "${init_perturb[@]}" "${fit_window[@]}"
read -r -a init_pose < "${run}/align/init_pose.txt"
read -r -a init_vel < "${run}/align/init_vel.txt"

# 3. and 4. Localization and evaluation
mkdir "${run}/config_localization"
cp "${LOCALIZATION_CONFIG:-${repo_root}/glim_localization/config}"/*.json "${run}/config_localization/"
set_extrinsic "${run}/config_localization/config_sensors.json"
failed=0
for k in $(seq 1 "${replays}"); do
  rep="${run}/replay_${k}"
  echo "== replay ${k}/${replays} of $(basename "${query_data}") from ${init_stamp}, initial pose error '${init_perturb[*]}'"
  start="${EPOCHREALTIME}"
  status=0
  # shellcheck disable=SC2086  # REPLAY_ARGS is a list of arguments
  "${replay}" --data "${query_data}" --config "${run}/config_localization" --map "${map}/compiled" --out "${rep}" \
    --init-stamp "${init_stamp_replay}" --init-pose "${init_pose[@]}" --init-vel "${init_vel[@]}" \
    ${REPLAY_ARGS:-} > "${rep}.log" 2>&1 || status=$?
  tail -n 5 "${rep}.log"
  echo "time: replay $(elapsed "${start}") s (exit ${status})"
  [ "${status}" -eq 0 ] || failed=1
  if [ -d "${rep}" ]; then echo "${status}" > "${rep}/exit_code"; cp "${rep}.log" "${rep}/replay.log"; fi  # for frame_signals.py
  [ -f "${rep}/frames.csv" ] || { echo "replay ${k} wrote no frames.csv" >&2; failed=1; continue; }
  awk -F, 'NR == 1 { for (i = 1; i <= NF; i++) c[$i] = i; next }
    { n[$c["result"] "/" $c["state"]]++ } END { for (key in n) print "frames " key ": " n[key] }' "${rep}/frames.csv" | sort
  extra=()
  # An incomplete run still gives numbers, but fails this script
  if [ ! -f "${rep}/summary.json" ]; then extra=(--allow-incomplete); failed=1; fi
  py "${repo_root}/scripts/evaluate.py" --est "${rep}/traj_localization.txt" --gt "${run}/align/traj_gt_map.txt" \
    --frames "${rep}/frames.csv" --out "${rep}" --settle "${settle}" ${extra[@]+"${extra[@]}"} || { echo "evaluate.py failed" >&2; failed=1; }
  py "${repo_root}/scripts/odyssey_align.py" compare --est "${rep}/traj_localization.txt" \
    --gt "${run}/align/traj_gt_map.txt" --settle "${settle}" --out "${rep}/eval_se3_aligned.json" || failed=1
done
exit "${failed}"
