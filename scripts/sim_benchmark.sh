#!/bin/bash
# Benchmark against lidar_localization_ros2 (NDT) on the Gazebo bag, step 1 of issue 80 (docs/benchmark.md).
# Runs on the host, never in CI, after scripts/sim_eval.sh:
#   scripts/sim_benchmark.sh [out name] [runs] [maps]
# Uses out/<out name> (default out/sim_eval) of sim_eval.sh and writes out/<out name>/bench, which is
# replaced:
#   1. images   build glim_localization:baseline-lidarloc (docker/baseline/Dockerfile) and refresh the sim image
#   2. restamp  (sim image) restamp_bag.py: the bag with log time = header stamp -> bench/bag, once
#   3. build    (dev image) scripts/build_core.sh and scripts/build_colcon.sh, incremental; with maps, then
#               sim/scripts/bench_maps.py prepare (the maps of bench/maps, below)
#   4. runs     sim/scripts/bench_run.sh for glim (dev image), lidarloc and lidarloc_noimu (baseline image),
#               <runs> times each (default 3), one at a time: run 1 of every method, then run 2, ...
#   5. compare  (dev image) scripts/compare_methods.py -> bench/benchmark.json, benchmark.md, benchmark.svg;
#               with maps (--maps) only bench/benchmark_maps.json and benchmark_maps.md
# maps = a comma list of the variants of sim/scripts/world_variant.py (`same`, the control, is added), on
# the recording's own scenarios/mapchange_maps (scripts/sim_scenarios.sh <name> mapchange). Each is compiled
# once (bench/maps/<v>/map for glim, map_export.pcd for the baselines, map.json with the hashes) and every
# method runs on it: for run k, for variant, for method; the output is bench/maps/<v>/<method>/run<k>. The
# load averages before and after each run go to host.json. Without maps nothing of this happens. With maps a
# failing run is reported and the session goes on (a failed run has no resources.json, which the compare
# shows as missing); the compare runs at the end and the script exits non-zero (the compare's
# code when it is not 0, 3 = session invalid or not judged; else 1 for failed or not started runs). Ctrl-C (130), SIGTERM (143, after the current run when only
# the script gets it) and a run that exits 125 stop the script with that code and no compare; failures of the
# images, the build and prepare stop it too. An unreachable docker daemon shows as failed runs (compose exits 1).
# A map of sdf, dump, dump_pcd comes from out/<name>/prepared_maps/<map> (sim/scripts/bench_maps.py source) instead of a
# compile; `sdf` is then the control. With one of them in the list every run gets --gt bench/maps/<v>/traj_gt.txt (the
# reference in the frame of its map), and NDT is not run on dump (its cloud would be that of dump_pcd).
# Session checks before EVERY run (scripts/bench_session.sh, docs/benchmark.md): the running containers must be
# exactly SIM_BENCH_EXPECTED_CONTAINERS (a comma list of names, default none), else the script stops with exit 6 and
# the names go to host.json (foreign_containers); it only lists, it never stops a container. Then it waits until
# the 1 minute load of the host is below SIM_BENCH_LOAD_LIMIT (default 1.0), at most SIM_BENCH_LOAD_WAIT seconds
# (default and maximum 300); on timeout the run is not started and is recorded as "not run: load" (host.json,
# "loads"); the session goes on and tries it once more at the end, in the original order. One that is again not
# started is missing: the compare shows the n of its cell and the script ends with exit 1. The load before and
# after every run is in host.json.
# Every run, with or without maps, is kept only when the recorder got every cloud of the bag (bench_run.sh).
# Every run plays the bag at 1x with its node, the recorder and the player in one container
# (ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST). bench/host.json records the CPU, nproc, the image IDs,
# their ROS and Fast DDS package versions and the commit.
# SIM_BENCH_GPU=1 adds the method glim_gpu (the GPU odometry), last in every round, on an amd64 host with an NVIDIA
# GPU. It needs the CUDA image, which this script does not build (docker compose -f docker/sim/compose.yaml build
# loc-cuda), builds in its own volume in step 3 (bench/build_cuda.log) and runs in the service loc-cuda. A compute
# process of anybody on the GPU stops the script at the start and fails a glim_gpu run before it begins, except the
# process names in SIM_BENCH_GPU_ALLOW (a comma list of basenames, e.g. a desktop daemon; recorded in host.json).
# SIM_BENCH_INIT_OFFSETS=<case,case|all> runs every method from wrong initial poses (cases of sim/scripts/bench_init.py;
# `exact`, the control, is added), for run k, for each case, for each method: bench/offsets/<case>/<method>/run<k>,
# benchmark_offsets.json and .md. Not with maps. Unset or empty, nothing changes.
# SIM_BENCH_METHODS=<method,method> replaces the methods glim,lidarloc,lidarloc_noimu (in this order) by a comma list of
# glim, glim_m2, glim_r, glim_k (the scan loss arms of bench_run.sh), lidarloc and lidarloc_noimu, in the order of every
# round; glim must be in it, each name once. glim_gpu is not in the list (SIM_BENCH_GPU). Unset or empty, nothing changes.
# SIM_BENCH_STAGE_TRACE=<1|alternate> makes the glim methods (glim_gpu too) write their stage trace (bench_run.sh,
# stages.csv, scripts/stage_breakdown.py): 1 in every run, alternate in the even runs only (run 1 without, run 2 with,
# ...), so one session gives the traced and untraced runs of the rule of issue 272 in turn (6 runs: 3 and 3);
# alternate needs an even number of runs. A run retried at the end for the load keeps its parity, so the order
# then no longer alternates. Recorded in host.json ("stage_trace"); the session's benchmark.md mixes traced and
# untraced glim runs. Not with maps or offsets. Unset, empty or 0, nothing changes.
# COMPOSE_PROJECT_NAME selects the compose project (its volumes); the default is glim_localization_sim.
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
name="${1:-sim_eval}"
runs="${2:-3}"
maps="${3:-}"
[[ "${name}" =~ ^[A-Za-z0-9_.-]+$ && "${name}" != . && "${name}" != .. ]] \
  || { echo "usage: sim_benchmark.sh [out name] [runs] [maps] (name: letters, digits, _ . -)" >&2; exit 2; }
[[ "${runs}" =~ ^[1-9][0-9]*$ ]] || { echo "sim_benchmark: runs must be a positive integer" >&2; exit 2; }
[[ -z "${maps}" || "${maps}" =~ ^[a-z][a-z0-9_]*(,[a-z][a-z0-9_]*)*$ ]] \
  || { echo "sim_benchmark: maps must be a comma list of variant names (lowercase, digits, _)" >&2; exit 2; }
gpu="${SIM_BENCH_GPU:-0}"
[[ "${gpu}" == 0 || "${gpu}" == 1 ]] || { echo "sim_benchmark: SIM_BENCH_GPU must be 0 or 1" >&2; exit 2; }
gpu_allow="${SIM_BENCH_GPU_ALLOW:-}"
[[ "${gpu}" == 0 || -z "${gpu_allow}" || "${gpu_allow}" =~ ^[A-Za-z0-9_.+-]+(,[A-Za-z0-9_.+-]+)*$ ]] \
  || { echo "sim_benchmark: SIM_BENCH_GPU_ALLOW must be a comma list of process names (letters, digits, _ . + -)" >&2; exit 2; }
load_limit="${SIM_BENCH_LOAD_LIMIT:-1.0}"
[[ "${load_limit}" =~ ^[0-9]+(\.[0-9]+)?$ ]] && awk -v l="${load_limit}" 'BEGIN { exit !(l > 0) }' \
  || { echo "sim_benchmark: SIM_BENCH_LOAD_LIMIT must be a positive number" >&2; exit 2; }
load_wait="${SIM_BENCH_LOAD_WAIT:-300}"
[[ "${load_wait}" =~ ^[0-9]+$ && "${load_wait}" -le 300 ]] \
  || { echo "sim_benchmark: SIM_BENCH_LOAD_WAIT must be 0 to 300 seconds" >&2; exit 2; }
expected_containers="${SIM_BENCH_EXPECTED_CONTAINERS:-}"
[[ -z "${expected_containers}" || "${expected_containers}" =~ ^[A-Za-z0-9][A-Za-z0-9_.-]*(,[A-Za-z0-9][A-Za-z0-9_.-]*)*$ ]] \
  || { echo "sim_benchmark: SIM_BENCH_EXPECTED_CONTAINERS must be a comma list of container names" >&2; exit 2; }
offsets="${SIM_BENCH_INIT_OFFSETS:-}"
if [[ -n "${offsets}" ]]; then
  [[ -z "${maps}" ]] || { echo "sim_benchmark: SIM_BENCH_INIT_OFFSETS is not for changed or prepared maps" >&2; exit 2; }
  offsets="$(python3 "${repo_root}/sim/scripts/bench_init.py" check "${offsets}")" || exit "$?"
fi
stage_trace="${SIM_BENCH_STAGE_TRACE:-0}"
[[ "${stage_trace}" =~ ^(0|1|alternate)$ ]] \
  || { echo "sim_benchmark: SIM_BENCH_STAGE_TRACE must be 0, 1 or alternate" >&2; exit 2; }
[[ "${stage_trace}" != alternate || $((runs % 2)) -eq 0 ]] \
  || { echo "sim_benchmark: SIM_BENCH_STAGE_TRACE=alternate needs an even number of runs (6 for the rule of issue 272)" >&2; exit 2; }
[[ "${stage_trace}" == 0 || -z "${maps}${offsets}" ]] \
  || { echo "sim_benchmark: SIM_BENCH_STAGE_TRACE is not for maps or offsets" >&2; exit 2; }
methods=(glim lidarloc lidarloc_noimu)
if [[ -n "${SIM_BENCH_METHODS:-}" ]]; then
  [[ "${SIM_BENCH_METHODS}" =~ ^[a-z0-9_]+(,[a-z0-9_]+)*$ ]] \
    || { echo "sim_benchmark: SIM_BENCH_METHODS must be a comma list of methods" >&2; exit 2; }
  IFS=, read -r -a methods <<< "${SIM_BENCH_METHODS}"
  seen=,
  for method in "${methods[@]}"; do
    [[ ",glim,glim_m2,glim_r,glim_k,lidarloc,lidarloc_noimu," == *",${method},"* && "${seen}" != *",${method},"* ]] \
      || { echo "sim_benchmark: SIM_BENCH_METHODS: ${method} is not a method of the list or is there twice" >&2; exit 2; }
    seen+="${method},"
  done
  [[ "${seen}" == *,glim,* ]] || { echo "sim_benchmark: SIM_BENCH_METHODS must have glim (the shipped config)" >&2; exit 2; }
fi
# shellcheck source=scripts/bench_session.sh
source "${repo_root}/scripts/bench_session.sh"
host_out="${repo_root}/out/${name}"
out="/ws/out/${name}"
for f in .sim_eval_out config map map_export.pcd traj_gt.txt bag; do
  test -e "${host_out}/${f}" \
    || { echo "FAIL: ${host_out}/${f} is missing (run scripts/sim_eval.sh ${name})" >&2; exit 1; }
done
prepared=0
[[ ! ",${maps}," =~ ,(sdf|dump|dump_pcd), ]] || prepared=1
no_ndt=
if [[ -n "${maps}" ]]; then
  [[ "${prepared}" -eq 1 ]] || test -f "${host_out}/scenarios/mapchange_maps/variants.json" \
    || { echo "FAIL: ${host_out}/scenarios/mapchange_maps/variants.json is missing (run scripts/sim_scenarios.sh ${name} mapchange)" >&2; exit 1; }
  # Names and PCDs are checked before anything is built or replaced (exit 2); `same` is added.
  maps="$(python3 "${repo_root}/sim/scripts/bench_maps.py" check "${host_out}" "${maps}")" || exit "$?"
  no_ndt="$(sed -n 's/^no_ndt=//p' <<< "${maps}")"
  maps="$(sed -n 's/^variants=//p' <<< "${maps}")"
  [[ -n "${maps}" ]] || { echo "FAIL: bench_maps.py check printed no variants" >&2; exit 1; }
fi
compose=(docker compose -f "${repo_root}/docker/sim/compose.yaml")
local_ros=(-e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}" -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST)
run() {  # <service> <command...>
  "${compose[@]}" run --rm -T "$@"
}

cuda_image="${GLIM_LOC_CUDA_IMAGE:-glim_localization:dev-cuda}"
gpu_seen=  # the allowed processes of the last gpu_idle: name=MiB,...
gpu_idle() {  # no compute process on the GPU, of this user or another, but the allowed ones
  local apps line process base
  # A name with a space, a comma or a bracket ("[N/A]") never passes: its basename could be a part of an argument.
  local valid='^([A-Za-z0-9_.+/-]*/)?([A-Za-z0-9_.+-]+), *([0-9]+|\[[^],]*\])$'
  apps="$(nvidia-smi --query-compute-apps=process_name,used_memory --format=csv,noheader,nounits)" \
    || { echo "FAIL: nvidia-smi does not work on this host" >&2; return 1; }
  gpu_seen=
  [[ -n "${apps}" ]] || return 0
  while IFS= read -r line; do
    if [[ "${line}" =~ ${valid} && ",${gpu_allow}," == *",${BASH_REMATCH[2]},"* ]]; then
      gpu_seen+="${gpu_seen:+,}${BASH_REMATCH[2]}=${BASH_REMATCH[3]}"
    else
      process="${line%,*}"
      base="${process##*/}"
      [[ "${process}" != \[* ]] || base="${process}"
      echo "FAIL: the GPU is in use by ${base:-a process without a name}" >&2
      return 1
    fi
  done <<< "${apps}"
}
if [[ "${gpu}" == 1 ]]; then
  gpu_idle || exit 1
  docker image inspect "${cuda_image}" > /dev/null 2>&1 \
    || { echo "FAIL: no image ${cuda_image}; build it first: docker compose -f docker/sim/compose.yaml build loc-cuda" >&2; exit 1; }
fi

start=${SECONDS}
echo "sim_benchmark: 1/5 images"
"${compose[@]}" build sim baseline
echo "sim_benchmark: 2/5 restamp the bag"
run sim bash -c 'rm -rf "$1/bench" && mkdir -p "$1/bench" && python3 sim/scripts/restamp_bag.py "$1/bag" "$1/bench/bag"' \
  _ "${out}"
echo "sim_benchmark: 3/5 build the core and the ROS packages (bench/build.log)"
run loc bash -c '{ scripts/build_core.sh && scripts/build_colcon.sh; } > "$1/bench/build.log" 2>&1' _ "${out}" \
  || { echo "FAIL: build (out/${name}/bench/build.log)" >&2; exit 1; }
if [[ "${gpu}" == 1 ]]; then
  echo "sim_benchmark: 3/5 build them with CUDA (bench/build_cuda.log)"
  run -e GLIM_LOC_REQUIRE_GPU=1 loc-cuda bash -c '{ scripts/check_cuda_image_inputs.sh && scripts/build_core.sh \
    && scripts/build_colcon.sh; } > "$1/bench/build_cuda.log" 2>&1' _ "${out}" \
    || { echo "FAIL: CUDA build (out/${name}/bench/build_cuda.log)" >&2; exit 1; }
fi
if [[ -n "${maps}" ]]; then
  echo "sim_benchmark: 3/5 compile the maps once each: ${maps} (bench/maps)"
  run loc bash -c 'env -u PYTHONPATH "${GLIM_LOC_PYTHON}" sim/scripts/bench_maps.py prepare "$1" "$2" > /dev/null' \
    _ "${out}" "${maps}" || { echo "FAIL: bench_maps.py prepare (the tail of the map_compiler log is above)" >&2; exit 1; }
fi

# The machine, the images, their ROS and DDS packages and the commit (with "dirty": uncommitted changes),
# written inside a container: out/ belongs to the container user.
image_id() { docker image inspect --format '{{.Id}}' "$1"; }
packages() {  # <image>: "package version" lines
  docker run --rm --entrypoint dpkg-query "$1" -W -f '${Package} ${Version}\n' ros-jazzy-rclcpp \
    ros-jazzy-fastrtps ros-jazzy-rmw-fastrtps-cpp ros-jazzy-rosbag2 2> /dev/null || true
}
dev_image="${GLIM_LOC_IMAGE:-glim_localization:dev}"
baseline_image="${GLIM_LOC_BASELINE_IMAGE:-glim_localization:baseline-lidarloc}"
[[ "${gpu}" != 1 ]] || methods+=(glim_gpu)  # last: the CPU methods keep their predecessors in every round
dirty=false
[[ -n "$(git -C "${repo_root}" status --porcelain --untracked-files=no)" ]] && dirty=true
python3 - "$(nproc)" "$(LC_ALL=C lscpu | sed -n 's/^Model name: *//p' | head -n 1)" \
  "${dev_image}" "$(image_id "${dev_image}")" "$(packages "${dev_image}")" \
  "${baseline_image}" "$(image_id "${baseline_image}")" "$(packages "${baseline_image}")" \
  "$(git -C "${repo_root}" rev-parse HEAD)" "${dirty}" "${runs}" "${methods[*]}" "${maps}" "${load_limit}" "${load_wait}" "${expected_containers}" "${offsets}" "${stage_trace}" <<'PY' \
  | run sim bash -c 'cat > "$1/bench/host.json"' _ "${out}"
import json
import sys
(nproc, cpu, dev, dev_id, dev_pkgs, base, base_id, base_pkgs, commit, dirty, runs, methods, variants,
 load_limit, load_wait, expected, offsets, stage_trace) = sys.argv[1:]
def packages(lines):
    return dict(line.split(" ", 1) for line in lines.splitlines() if " " in line)
host = {"cpu": cpu, "nproc": int(nproc), "images": {dev: dev_id, base: base_id},
        "packages": {dev: packages(dev_pkgs), base: packages(base_pkgs)},
        "commit": commit, "dirty": dirty == "true", "runs": int(runs), "methods": methods.split(),
        "load_limit": float(load_limit), "load_wait_s": int(load_wait),
        "expected_containers": expected.split(",") if expected else []}
if variants:
    host["variants"] = variants.split(",")
if offsets:
    host["init_offsets"] = offsets.split(",")
if stage_trace != "0":
    host["stage_trace"] = stage_trace
print(json.dumps(host, indent=2))
PY
if [[ "${gpu}" == 1 ]]; then
  run loc-cuda python3 sim/scripts/bench_gpu.py host "${out}" "${cuda_image}" "$(image_id "${cuda_image}")" \
    "${gpu_allow}" "${gpu_seen}" || { echo "FAIL: the GPU record of host.json" >&2; exit 1; }
fi

echo "sim_benchmark: 4/5 runs (${runs} per method, one at a time)"
loadavg() { bench_loadavg; }  # 1, 5 and 15 minute load of the host
record() {  # <bench_maps.py arguments...>, in a container: out/ belongs to the container user
  run loc bash -c 'env -u PYTHONPATH "${GLIM_LOC_PYTHON}" sim/scripts/bench_maps.py "$@"' _ "$@"
}
check_containers() {  # <method> <run> <when...>: 0, 6 (foreign, names recorded) or 125 (docker ps failed)
  local method="$1" k="$2" foreign rc=0
  shift 2
  foreign="$(bench_foreign "${expected_containers}")" && rc=0 || rc=$?
  if [[ "${rc}" -eq 2 ]]; then
    failure="docker ps failed"
    return 125
  elif [[ "${rc}" -ne 0 ]]; then
    echo "sim_benchmark: unexpected containers $* ${method} run ${k}: ${foreign//$'\n'/, }" >&2
    # shellcheck disable=SC2046
    record foreign "${out}" $(sed 's/^[a-z]* //' <<< "${foreign}") || true
    failure="unexpected containers"
    return 6
  fi
}
# Exit codes of run_method besides the run's own: 6 = foreign containers (stops the session), 7 = not run: load,
# 8 = the load cannot be read (stops the session)
run_method() {  # <method> <run> [variant, or the initial offset]
  local method="$1" k="$2" variant="${3:-}" before="" after="" rc=0
  # 1. only the expected containers (lists only)
  check_containers "${method}" "${k}" before || return $?
  # 2. a quiet host
  bench_wait_load "${load_limit}" "${load_wait}" && rc=0 || rc=$?
  if [[ "${rc}" -eq 2 ]]; then
    echo "sim_benchmark: the load of the host cannot be read (${BENCH_LOADAVG:-/proc/loadavg} missing, empty or not numeric); stopping, nothing is assumed" >&2
    failure="load unreadable"
    return 8
  elif [[ "${rc}" -ne 0 ]]; then
    echo "sim_benchmark: not run: load (1 minute load ${BENCH_LOAD_READ%% *} is not below ${load_limit} after ${load_wait} s): ${method} run ${k}${variant:+ on ${variant}}" >&2
    record load "${out}" "${method}" "${k}" "${variant}" "${BENCH_LOAD_READ}" "" --status "not run: load" \
      || failed+=("the load record of ${method} run ${k}${variant:+ on ${variant}}")  # the session rule counts it
    failure="not run: load"
    return 7
  fi
  # 3. the wait took up to 5 min: look at the containers again
  check_containers "${method}" "${k}" after the wait || return $?
  before="${BENCH_LOAD_READ}"  # the reading that started the run, not a new one
  shift 2
  [[ -z "${offsets}" ]] || set -- --init-offset "${variant}"
  [[ "${prepared}" -eq 0 ]] || set -- "$@" --gt "${out}/bench/maps/${variant}/traj_gt.txt"
  local trace=()  # bench_run.sh reads it for the glim methods only
  [[ "${stage_trace}" != 1 && ! ( "${stage_trace}" == alternate && $((k % 2)) -eq 0 ) ]] \
    || trace=(-e SIM_BENCH_STAGE_TRACE=1)
  if [[ "${method}" == glim_gpu ]]; then
    failure="nothing was run"
    gpu_idle || return 1
    run "${local_ros[@]}" "${trace[@]}" loc-cuda sim/scripts/bench_run.sh "${out}" glim_gpu "${k}" "$@" || rc=$?
  elif [[ "${method}" == glim* ]]; then  # glim and the arms of SIM_BENCH_METHODS
    run "${local_ros[@]}" "${trace[@]}" loc sim/scripts/bench_run.sh "${out}" "${method}" "${k}" "$@" || rc=$?
  else
    run baseline sim/scripts/bench_run.sh "${out}" "${method}" "${k}" "$@" || rc=$?
  fi
  failure="the run has no resources.json"
  if [[ "${rc}" -eq 0 ]]; then
    after="$(loadavg)" || { failure="the run is kept, but the load cannot be read"; return 8; }
    record load "${out}" "${method}" "${k}" "${variant}" "${before}" "${after}" || rc=$?
    failure="the run is kept, but its load record failed"
  fi
  return "${rc}"
}
trap 'exit 130' INT
trap 'exit 143' TERM
failed=()
not_run=()
failure=
one_run() {  # <method> <run> [variant]: the exit code decides
  local rc=0 label="$1${3:+/$3}/run$2" what="$1${3:+ on $3}, run $2"
  # In a condition, so a failure does not stop the script (set -e is off inside): the rest still runs
  run_method "$@" || rc=$?
  if [[ "${rc}" -eq 130 || "${rc}" -eq 143 || "${rc}" -eq 125 || "${rc}" -eq 6 || "${rc}" -eq 8 ]]; then
    echo "sim_benchmark: STOPPED by exit ${rc} in ${what} (${failure}; interrupted, docker failed or foreign containers); no compare. out/${name}/bench is kept" >&2
    exit "${rc}"
  elif [[ "${rc}" -eq 7 ]]; then
    not_run+=("$*")
  elif [[ "${rc}" -ne 0 && -z "${maps}${offsets}" ]]; then
    exit "${rc}"  # without maps or offsets a failed run stops the script, as before
  elif [[ "${rc}" -ne 0 ]]; then
    echo "sim_benchmark: FAILED: ${what} (${failure}; going on)" >&2
    failed+=("${label}")
  fi
}
for k in $(seq "${runs}"); do
  if [[ -n "${offsets}" ]]; then
    for variant in ${offsets//,/ }; do
      for method in "${methods[@]}"; do one_run "${method}" "${k}" "${variant}"; done
    done
  elif [[ -z "${maps}" ]]; then
    for method in "${methods[@]}"; do one_run "${method}" "${k}"; done
  else
    for variant in ${maps//,/ }; do
      for method in "${methods[@]}"; do
        [[ "${method}" != lidarloc* || ",${no_ndt}," != *",${variant},"* ]] || continue
        one_run "${method}" "${k}" "${variant}"
      done
    done
  fi
done
if [[ ${#not_run[@]} -gt 0 ]]; then
  retry=("${not_run[@]}")
  not_run=()
  echo "sim_benchmark: ${#retry[@]} run(s) not started for load: once more, in the original order" >&2
  for entry in "${retry[@]}"; do
    read -r -a run_args <<< "${entry}"
    one_run "${run_args[@]}"
  done
fi

echo "sim_benchmark: 5/5 compare"
compare_args=()
[[ -z "${maps}" ]] || compare_args=(--maps)
[[ -z "${offsets}" ]] || compare_args=(--offsets)
table=benchmark.md
[[ -z "${maps}" ]] || table=benchmark_maps.md
[[ -z "${offsets}" ]] || table=benchmark_offsets.md
status=0
run loc bash -c 'env -u PYTHONPATH "${GLIM_LOC_PYTHON}" scripts/compare_methods.py --bench "$1/bench" \
  --gt "$1/traj_gt.txt" --settle 2 --svg "$1/bench/benchmark.svg" "${@:2}"' _ "${out}" ${compare_args[@]+"${compare_args[@]}"} || status=$?
if [[ "${status}" -eq 3 ]]; then
  echo "sim_benchmark: INVALID SESSION (compare_methods.py exit 3): the session breaks a rule of docs/benchmark.md (\"Session validity\") or the result files do not show that it keeps them. Nothing is concluded; the reasons are in out/${name}/bench/${table}" >&2
fi
if [[ ${#not_run[@]} -gt 0 ]]; then
  not_run_list="$(IFS=,; echo "${not_run[*]}")"
  echo "sim_benchmark: ${#not_run[@]} run(s) NOT RUN, also not at the second attempt (load not below ${load_limit} for ${load_wait} s): ${not_run_list}. They are missing; the compare judges the session." >&2
  [[ "${status}" -ne 0 ]] || status=1
fi
if [[ ${#failed[@]} -gt 0 ]]; then
  echo "sim_benchmark: ${#failed[@]} run(s) failed: ${failed[*]}. out/${name}/bench is kept; the table shows runs without resources.json as missing. Not a complete session." >&2
  [[ "${status}" -ne 0 ]] || status=1
fi
[[ "${status}" -eq 0 ]] || exit "${status}"
echo "sim_benchmark: done in $((SECONDS - start)) s; out/${name}/bench/${table}"
