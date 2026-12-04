#!/bin/bash
# Injected IMU offset runs of issue #99: replay a base run again on derived datasets and configs, from a fixed table,
# and summarize. Run inside the container, never in CI (real data):
#   scripts/bias_offset_eval.sh <suite R|O> <base replay dir> <ground truth TUM> <out dir>
# The base replay dir is a finished glim_localization_replay output (for example replay_1 of odyssey_eval.sh, or
# replay_heldout of smoke_os1_128.sh); every run repeats its replay_args.json argv with another --data, --config and
# --out. The ground truth is the one the base was evaluated with (align/traj_gt_map.txt, map_full/traj_glim.txt).
# Table (bias_offset_eval.py table): R1-R9 offset {none, acc, gyro} x bias noise {x1, x100, x1000}; R10 = R1 again;
# R11/R12 acc/gyro offset with imu_bias set to the offset; R13-R18 {none, acc} x noise with LiDAR gaps. O1-O3: no
# offset, x1/x100/x1000. Offsets: acc_x +0.2 m/s^2, gyro_z +0.02 rad/s (replay_imu_offset.py). Noise: both
# imu_bias_noise_acc and imu_bias_noise_gyro of the base config times the factor, in a copy of the config.
# Gaps: replay_drop.py --drop-frames at GAP_TIMES (default "60 100 140" s) of GAP_FRAMES (default "5 10 5") frames;
# a time where the truth moves at 2 m/s or less over the next 1 s moves on by 10 s steps; two gaps that land within
# 1 s of each other are an error, not moved again.
# A first pass builds every dataset, config and replay argv (and the gaps line); any failure there stops the script
# before the first replay. The base replay_args.json must hold absolute --data, --config and --map, and the map must
# exist. The sensors file is the one config.json names (global.config_sensors).
# Writes <out>/inputs.txt (commit, sha256 of the inputs, gaps), data/, config_x*/, runs/<id>.argv, runs/<id>/ (replay
# outputs, eval.json), runs/<id>.log, runs/<id>.status (replay and evaluate exit codes), summary.tsv and summary.json.
# Both suites print the void checks of the rule (R: R1, R10-R12 and imu.csv; O: 302 of 302 frames estimated); a void
# is reported, never fixed by a rerun. Every run is made once; <out> must not exist.
# Environment: BIAS_EVAL_BUILD_DIR (default /ws/build/core), BIAS_EVAL_SETTLE (evaluate.py --settle; default 3 for R
# as odyssey_eval.sh, 0 for O as the smoke_os1_128.sh gate), DRY_RUN=1 (print the commands of the data and the runs,
# make only the configs and argv files; no summary).
set -euo pipefail

usage="usage: bias_offset_eval.sh <suite R|O> <base replay dir> <ground truth TUM> <out dir>"
[ "$#" -eq 4 ] || { echo "${usage}" >&2; exit 2; }
for arg in "$@"; do
  case "${arg}" in '' | -*) echo "${usage}" >&2; exit 2 ;; esac
done
suite="$1"
case "${suite}" in R | O) ;; *) echo "${usage}" >&2; exit 2 ;; esac
base="$(realpath -- "$2")"
gt="$(realpath -- "$3")"
out="$(realpath -m -- "$4")"
repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
build_dir="${BIAS_EVAL_BUILD_DIR:-/ws/build/core}"
replay="${build_dir}/tools/glim_localization_replay"
: "${GLIM_LOC_PYTHON:?GLIM_LOC_PYTHON is not set (run inside the dev container)}"
export PYTHONDONTWRITEBYTECODE=1
py() { env -u PYTHONPATH "${GLIM_LOC_PYTHON}" "$@"; }
helper="${repo_root}/scripts/bias_offset_eval.py"
dry="${DRY_RUN:-0}"
run() { if [ "${dry}" = 1 ]; then echo "+ $*"; else "$@"; fi; }

test -f "${base}/replay_args.json" || { echo "FAIL: ${base} has no replay_args.json" >&2; exit 1; }
test -f "${gt}" || { echo "FAIL: ${gt} not found" >&2; exit 1; }
[ "${dry}" = 1 ] || test -x "${replay}" || { echo "FAIL: ${replay} not built (run build_core.sh first)" >&2; exit 1; }
settle="${BIAS_EVAL_SETTLE:-$([ "${suite}" = R ] && echo 3 || echo 0)}"
[[ "${settle}" =~ ^[0-9]+([.][0-9]+)?$ ]] || { echo "FAIL: BIAS_EVAL_SETTLE must be a number >= 0, not '${settle}'" >&2; exit 2; }
# Helper output is read from a command substitution assignment, so a helper failure stops the script (set -e)
text="$(py "${helper}" base --base "${base}")"
{ read -r base_data; read -r base_config; read -r base_map; read -r sensors; } <<<"${text}"
text="$(py "${helper}" table --suite "${suite}")"
mapfile -t rows <<<"${text}"
mkdir "${out}" || { echo "FAIL: ${out} exists or has no parent; use another output directory" >&2; exit 1; }
mkdir "${out}/data" "${out}/runs"

{
  echo "suite ${suite}"
  commit="$(git -C "${repo_root}" rev-parse HEAD 2>/dev/null || echo unknown)"
  [ -z "$(git -C "${repo_root}" status --porcelain --untracked-files=no 2>/dev/null)" ] || commit="${commit} (modified)"
  echo "commit ${commit}"
  echo "base ${base}"
  echo "settle ${settle}"
  if [ "${dry}" != 1 ]; then
    py - "${repo_root}/scripts" "${base_data}" "${base_config}" "${gt}" "${replay}" "${base_map}" <<'PY'
import os, sys
sys.path.insert(0, sys.argv[1])
from replay_drop import dataset_hash, sha256_file
for label, path in zip(("data", "config", "gt", "replay", "map"), sys.argv[2:]):
    print(label, path, sha256_file(path) if os.path.isfile(path) else dataset_hash(path))
PY
  fi
} > "${out}/inputs.txt"
cat "${out}/inputs.txt"

# First pass: every dataset, config and argv, before any replay
declare -A data=([none]="${base_data}")
for row in "${rows[@]}"; do
  read -r id offset noise bias gaps channel <<<"${row}"
  key="${offset}"; [ "${gaps}" = gaps ] && key="gap_${offset}"
  if [ -z "${data[${key}]:-}" ]; then
    data[${key}]="${out}/data/${key}"
    if [ "${key}" = gap_none ]; then
      gap_args="$(py "${helper}" gaps --gt "${gt}" --data "${base_data}" --times "${GAP_TIMES:-60 100 140}" --frames "${GAP_FRAMES:-5 10 5}")"
      echo "gaps: ${gap_args}" | tee -a "${out}/inputs.txt"
      # shellcheck disable=SC2086  # a list of arguments
      run py "${repo_root}/scripts/replay_drop.py" "${base_data}" --out "${data[${key}]}" ${gap_args}
    else
      source_key="none"; [ "${gaps}" = gaps ] && source_key="gap_none"
      run py "${repo_root}/scripts/replay_imu_offset.py" "${data[${source_key}]}" --out "${data[${key}]}" --offset "${channel}"
    fi
  fi
  config="${out}/config_x${noise}"; [ "${bias}" = bias ] && config="${config}_bias_${offset}"
  if [ ! -d "${config}" ]; then
    cp -r "${base_config}" "${config}"
    py "${helper}" config --sensors "${config}/${sensors}" --noise "${noise}" --bias "$([ "${bias}" = bias ] && echo "${offset}" || echo none)"
  fi
  py "${helper}" argv --base "${base}" --data "${data[${key}]}" --config "${config}" --out "${out}/runs/${id}" > "${out}/runs/${id}.argv"
done

# Second pass: the replays, each once
for row in "${rows[@]}"; do
  read -r id offset noise bias gaps channel <<<"${row}"
  dest="${out}/runs/${id}"
  mapfile -t argv < "${dest}.argv"
  echo "== ${id}: offset ${offset}, noise x${noise}, imu_bias ${bias}, gaps ${gaps}"
  if [ "${dry}" = 1 ]; then echo "+ ${replay} ${argv[*]}"; continue; fi
  status=0
  "${replay}" "${argv[@]}" > "${dest}.log" 2>&1 || status=$?
  tail -n 3 "${dest}.log"
  echo "${id} replay exit ${status}"
  eval_status=-
  if [ -f "${dest}/frames.csv" ]; then
    extra=()
    [ -f "${dest}/summary.json" ] || extra=(--allow-incomplete)
    eval_status=0
    py "${repo_root}/scripts/evaluate.py" --est "${dest}/traj_localization.txt" --gt "${gt}" --frames "${dest}/frames.csv" \
      --out "${dest}" --settle "${settle}" ${extra[@]+"${extra[@]}"} > "${dest}.eval.log" 2>&1 || eval_status=$?
    [ "${eval_status}" = 0 ] || echo "${id} evaluate.py exit ${eval_status} (see ${dest}.eval.log)" >&2
  else
    echo "${id} wrote no frames.csv" >&2
  fi
  printf 'replay_exit %s\nevaluate_exit %s\n' "${status}" "${eval_status}" > "${dest}.status"
done
[ "${dry}" = 1 ] && exit 0
py "${helper}" summary --suite "${suite}" --out "${out}" --gt "${gt}" --base-data "${base_data}"
