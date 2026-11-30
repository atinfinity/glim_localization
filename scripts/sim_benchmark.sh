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
# shows as missing); the compare runs at the end and the script exits non-zero (1 for failed runs, the
# compare's code otherwise, 3 = invalid session). Ctrl-C (130), SIGTERM (143, after the current run when only
# the script gets it) and a run that exits 125 stop the script with that code and no compare; failures of the
# images, the build and prepare stop it too. An unreachable docker daemon shows as failed runs (compose exits 1).
# Every run, with or without maps, is kept only when the recorder got every cloud of the bag (bench_run.sh).
# Every run plays the bag at 1x with its node, the recorder and the player in one container
# (ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST). bench/host.json records the CPU, nproc, the image IDs,
# their ROS and Fast DDS package versions and the commit.
# SIM_BENCH_GPU=1 adds the method glim_gpu (the GPU odometry), last in every round, on an amd64 host with an NVIDIA
# GPU. It needs the CUDA image, which this script does not build (docker compose -f docker/sim/compose.yaml build
# loc-cuda), builds in its own volume in step 3 (bench/build_cuda.log) and runs in the service loc-cuda. A compute
# process of anybody on the GPU stops the script at the start and fails a glim_gpu run before it begins, except the
# process names in SIM_BENCH_GPU_ALLOW (a comma list of basenames, e.g. a desktop daemon; recorded in host.json).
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
host_out="${repo_root}/out/${name}"
out="/ws/out/${name}"
for f in .sim_eval_out config map map_export.pcd traj_gt.txt bag; do
  test -e "${host_out}/${f}" \
    || { echo "FAIL: ${host_out}/${f} is missing (run scripts/sim_eval.sh ${name})" >&2; exit 1; }
done
if [[ -n "${maps}" ]]; then
  test -f "${host_out}/scenarios/mapchange_maps/variants.json" \
    || { echo "FAIL: ${host_out}/scenarios/mapchange_maps/variants.json is missing (run scripts/sim_scenarios.sh ${name} mapchange)" >&2; exit 1; }
  # Names and PCDs are checked before anything is built or replaced (exit 2); `same` is added.
  maps="$(python3 "${repo_root}/sim/scripts/bench_maps.py" check "${host_out}" "${maps}" | sed -n 's/^variants=//p')" \
    || exit "$?"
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
methods=(glim lidarloc lidarloc_noimu)
[[ "${gpu}" != 1 ]] || methods+=(glim_gpu)  # last: the CPU methods keep their predecessors in every round
dirty=false
[[ -n "$(git -C "${repo_root}" status --porcelain --untracked-files=no)" ]] && dirty=true
python3 - "$(nproc)" "$(LC_ALL=C lscpu | sed -n 's/^Model name: *//p' | head -n 1)" \
  "${dev_image}" "$(image_id "${dev_image}")" "$(packages "${dev_image}")" \
  "${baseline_image}" "$(image_id "${baseline_image}")" "$(packages "${baseline_image}")" \
  "$(git -C "${repo_root}" rev-parse HEAD)" "${dirty}" "${runs}" "${methods[*]}" "${maps}" <<'PY' \
  | run sim bash -c 'cat > "$1/bench/host.json"' _ "${out}"
import json
import sys
nproc, cpu, dev, dev_id, dev_pkgs, base, base_id, base_pkgs, commit, dirty, runs, methods, variants = sys.argv[1:]
def packages(lines):
    return dict(line.split(" ", 1) for line in lines.splitlines() if " " in line)
host = {"cpu": cpu, "nproc": int(nproc), "images": {dev: dev_id, base: base_id},
        "packages": {dev: packages(dev_pkgs), base: packages(base_pkgs)},
        "commit": commit, "dirty": dirty == "true", "runs": int(runs), "methods": methods.split()}
if variants:
    host["variants"] = variants.split(",")
print(json.dumps(host, indent=2))
PY
if [[ "${gpu}" == 1 ]]; then
  run loc-cuda python3 sim/scripts/bench_gpu.py host "${out}" "${cuda_image}" "$(image_id "${cuda_image}")" \
    "${gpu_allow}" "${gpu_seen}" || { echo "FAIL: the GPU record of host.json" >&2; exit 1; }
fi

echo "sim_benchmark: 4/5 runs (${runs} per method, one at a time)"
loadavg() { cut -d' ' -f1-3 /proc/loadavg; }  # 1, 5 and 15 minute load of the host (maps only)
run_method() {  # <method> <run> [variant]
  local method="$1" k="$2" before="" rc=0
  shift 2
  [[ $# -eq 0 ]] || before="$(loadavg)"
  if [[ "${method}" == glim_gpu ]]; then
    failure="nothing was run"
    gpu_idle || return 1
    run "${local_ros[@]}" loc-cuda sim/scripts/bench_run.sh "${out}" glim_gpu "${k}" "$@" || rc=$?
  elif [[ "${method}" == glim ]]; then
    run "${local_ros[@]}" loc sim/scripts/bench_run.sh "${out}" glim "${k}" "$@" || rc=$?
  else
    run baseline sim/scripts/bench_run.sh "${out}" "${method}" "${k}" "$@" || rc=$?
  fi
  failure="the run has no resources.json"
  if [[ $# -gt 0 && "${rc}" -eq 0 ]]; then
    run loc bash -c 'env -u PYTHONPATH "${GLIM_LOC_PYTHON}" sim/scripts/bench_maps.py load "$@"' \
      _ "${out}" "${method}" "${k}" "$1" "${before}" "$(loadavg)" || rc=$?
    failure="the run is kept, but its load record failed"
  fi
  return "${rc}"
}
trap 'exit 130' INT
trap 'exit 143' TERM
failed=()
failure=
for k in $(seq "${runs}"); do
  if [[ -z "${maps}" ]]; then
    for method in "${methods[@]}"; do run_method "${method}" "${k}"; done
  else
    for variant in ${maps//,/ }; do
      for method in "${methods[@]}"; do
        # In a condition, so a failure does not stop the script (set -e is off inside): the rest still runs
        rc=0
        run_method "${method}" "${k}" "${variant}" || rc=$?
        if [[ "${rc}" -eq 130 || "${rc}" -eq 143 || "${rc}" -eq 125 ]]; then
          echo "sim_benchmark: STOPPED by exit ${rc} in ${method} on ${variant}, run ${k} (interrupted or docker failed); no compare. out/${name}/bench is kept" >&2
          exit "${rc}"
        elif [[ "${rc}" -ne 0 ]]; then
          echo "sim_benchmark: FAILED: ${method} on ${variant}, run ${k} (${failure}; going on)" >&2
          failed+=("${method}/${variant}/run${k}")
        fi
      done
    done
  fi
done

echo "sim_benchmark: 5/5 compare"
compare_args=()
[[ -z "${maps}" ]] || compare_args=(--maps)
status=0
run loc bash -c 'env -u PYTHONPATH "${GLIM_LOC_PYTHON}" scripts/compare_methods.py --bench "$1/bench" \
  --gt "$1/traj_gt.txt" --settle 2 --svg "$1/bench/benchmark.svg" "${@:2}"' _ "${out}" ${compare_args[@]+"${compare_args[@]}"} || status=$?
if [[ "${status}" -eq 3 ]]; then
  echo "sim_benchmark: INVALID SESSION (compare_methods.py exit 3): a method on 'same' failed or answered too few scans, so the machine was too loaded or the harness failed. Nothing is concluded; see out/${name}/bench/benchmark_maps.md" >&2
fi
if [[ ${#failed[@]} -gt 0 ]]; then
  echo "sim_benchmark: ${#failed[@]} run(s) failed: ${failed[*]}. out/${name}/bench is kept; the table shows runs without resources.json as missing. Not a complete session." >&2
  [[ "${status}" -ne 0 ]] || status=1
fi
[[ "${status}" -eq 0 ]] || exit "${status}"
table=benchmark.md
[[ -z "${maps}" ]] || table=benchmark_maps.md
echo "sim_benchmark: done in $((SECONDS - start)) s; out/${name}/bench/${table}"
