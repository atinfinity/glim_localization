#!/bin/bash
# Memory of the ROS 2 node on a long run (issue 146, docs/sim_eval.md "Node memory"). Runs on the host, never in CI:
#   scripts/sim_node_memory.sh [--print] pilot <name> --source <dir> 
#   scripts/sim_node_memory.sh [--print] hour <name>
# pilot: the first 300 s of the bag of a stored run <dir> (out/<name> of a sim_eval.sh style run with bench/bag or bag, config,
#   map, map_export.pcd and traj_gt.txt); <dir> is mounted read only and copied, never changed. One block of 300 s.
# hour: record sim_eval_yard_loop_1h (3600 s) with record.sh, the map with sdf2map, the data of localize.sh (prepare
#   only), restamp the raw bag into bench/bag and delete the raw bag (36 GB, only the one this script recorded under
#   the .sim_eval_out marker). Six blocks of 600 s.
# Both then run sim/scripts/bench_run.sh glim (unchanged, plays at 1.0) with the diagnostics logger of
# sim/scripts/diag_log.py beside it, evaluate.py for the ATE, and `rss_sampler.py judge-node` (the rule). Output in
# out/<name>: bench/glim/run1, bench/node_diag.jsonl, node_eval/eval.json, node_memory.json; exit 0 = bounded or
# pilot_pass, 1 = grows, 3 = invalid (with the reasons), 2 = bad arguments, else the failing step.
# Before the run: only the containers in SIM_NODE_EXPECTED_CONTAINERS (default none) may run, and the 1 minute load
# must fall below SIM_BENCH_LOAD_LIMIT (default 1.0) within SIM_BENCH_LOAD_WAIT s (default 300), as for the benchmark
# (scripts/bench_session.sh); nothing is stopped. --print writes the plan and runs nothing.
# The rate is 1.0: bench_run.sh plays at 1.0 (the judge, rss_sampler.py judge-node, takes any --rate).
# Like sim_eval.sh it runs `docker compose build sim` first, which refreshes the shared image glim_localization:sim (cheap when cached).
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
usage="usage: sim_node_memory.sh [--print] pilot <name> --source <dir> | hour <name> (name: letters, digits, _ . -)"
die() { echo "sim_node_memory: $1" >&2; echo "${usage}" >&2; exit 2; }
print=0
if [[ "${1:-}" == --print ]]; then print=1; shift; fi
mode="${1:-}"
name="${2:-}"
[[ "${mode}" == pilot || "${mode}" == hour ]] || die "the mode is pilot or hour"
[[ "${name}" =~ ^[A-Za-z0-9_.-]+$ && "${name}" != . && "${name}" != .. ]] || die "bad name"
shift 2
source_dir=""
while [[ $# -gt 0 ]]; do
  case "$1" in
    --source) [[ $# -ge 2 ]] || die "--source needs a directory"; source_dir="$2"; shift 2 ;;
    *) die "unknown argument $1" ;;
  esac
done
[[ "${mode}" == hour || -n "${source_dir}" ]] || die "pilot needs --source"
[[ "${mode}" == pilot || -z "${source_dir}" ]] || die "hour takes no --source"
rate=1.0
limit_s=300
[[ "${mode}" == pilot ]] || limit_s=3600
host_out="${repo_root}/out/${name}"
out="/ws/out/${name}"
marker_name=.sim_eval_out
load_limit="${SIM_BENCH_LOAD_LIMIT:-1.0}"
load_wait="${SIM_BENCH_LOAD_WAIT:-300}"
expected="${SIM_NODE_EXPECTED_CONTAINERS:-}"

if [[ "${print}" -eq 1 ]]; then
  echo "plan: mode=${mode} rate=${rate} name=${name} out=out/${name} data seconds=${limit_s}"
  echo "1. check: containers other than [${expected}] and the load below ${load_limit} (waits up to ${load_wait} s); only looks"
  if [[ "${mode}" == pilot ]]; then
    echo "2. copy config, map, map_export.pcd, traj_gt.txt from ${source_dir} (mounted read only) into out/${name}"
    echo "3. cut: restamp_bag.py <source>/bench/bag (else <source>/bag) bench/bag --max-seconds 300 --window-s 5 (the source stays as it is)"
  else
    echo "2. record: SIM_WORLD=sim_eval_yard_loop_1h SIM_DURATION=3600 record.sh, sdf2map, localize.sh prepare only; out/${name} is created with the ${marker_name} marker"
    echo "3. restamp: restamp_bag.py bag bench/bag --window-s 5, then delete the raw bag (only under the marker)"
  fi
  echo "4. run: diag_log.py beside sim/scripts/bench_run.sh out glim 1 (plays at 1.0, the whole bench/bag)"
  echo "5. judge: evaluate.py (ATE) and rss_sampler.py judge-node --mode ${mode} --rate ${rate} -> out/${name}/node_memory.json"
  exit 0
fi

# shellcheck source=scripts/bench_session.sh
source "${repo_root}/scripts/bench_session.sh"
compose=(docker compose -f "${repo_root}/docker/sim/compose.yaml")
tty_args=()
[[ -t 0 ]] || tty_args=(-T)
run() {  # <compose run arguments...>
  "${compose[@]}" run --rm ${tty_args[@]+"${tty_args[@]}"} "$@"
}
marker="${host_out}/${marker_name}"
if [[ -L "${host_out}" || -L "${marker}" ]]; then echo "FAIL: ${host_out} or its marker is a symlink" >&2; exit 1; fi
if [[ -e "${host_out}" && ! -f "${marker}" ]]; then
  echo "FAIL: ${host_out} exists and was not created by this script or sim_eval.sh (no ${marker_name}); choose another name" >&2
  exit 1
fi
if [[ "${mode}" == pilot ]]; then
  for f in config map map_export.pcd traj_gt.txt; do
    test -e "${source_dir}/${f}" || { echo "FAIL: ${source_dir}/${f} is missing" >&2; exit 1; }
  done
  source_bag=bench/bag  # the restamped bag of a benchmark run, else the raw bag of sim_eval.sh (restamped by the cut)
  test -e "${source_dir}/${source_bag}" || source_bag=bag
  test -e "${source_dir}/${source_bag}" || { echo "FAIL: ${source_dir} has neither bench/bag nor bag" >&2; exit 1; }
  source_dir="$(cd "${source_dir}" && pwd)"
  [[ "${source_dir}" != "${host_out}" ]] || { echo "FAIL: the source is the output" >&2; exit 1; }
fi
mkdir -p "${repo_root}/out"

check_session() {  # the same two checks as before a benchmark run; they only look
  local rc=0
  bench_foreign "${expected}" > /dev/null || rc=$?
  [[ "${rc}" -eq 0 ]] || { echo "FAIL: foreign containers (or docker does not answer): $(bench_foreign "${expected}" | tr '\n' ' ')" >&2; exit 6; }
  bench_wait_load "${load_limit}" "${load_wait}" || { echo "FAIL: the host load is not below ${load_limit} (or unreadable)" >&2; exit 7; }
}
check_session
"${compose[@]}" build sim
start=${SECONDS}
run sim bash -c 'set -e; rm -rf "$1"; mkdir -p "$1/bench"
  echo "created by scripts/sim_node_memory.sh; emptied at the start of every run" > "$1/$2"' _ "${out}" "${marker_name}"

if [[ "${mode}" == pilot ]]; then
  echo "sim_node_memory: 1/3 copy the stored run, cut 300 s of its bag"
  run -v "${source_dir}:/src:ro" sim bash -c 'set -e
    for f in config map map_export.pcd traj_gt.txt; do cp -r "/src/$f" "$1/$f"; done
    python3 sim/scripts/restamp_bag.py "/src/$2" "$1/bench/bag" --max-seconds 300 --window-s 5' _ "${out}" "${source_bag}"
else
  export SIM_WORLD=sim_eval_yard_loop_1h SIM_DURATION=3600
  source "${repo_root}/sim/scripts/sim_world.sh"
  sim_world_select || exit 2
  echo "sim_node_memory: 1/3 record 3600 s, the map, the data"
  run -e SIM_WORLD -e SIM_DURATION sim sim/scripts/record.sh "${out}"
  run -e SIM_WORLD sim ros2 run sdf2map sdf2map --input "$(sim_world_sdf)" --output "${out}/map.pcd" \
    --model-path sim/models --exclude '^rig$' --no-download --density 400 --voxel 0.05 --seed 42
  run -e SIM_WORLD -e LOCALIZE_PREPARE_ONLY=1 loc sim/scripts/localize.sh "${out}"
  run sim bash -c 'set -e; mkdir -p "$1/bench"; python3 sim/scripts/restamp_bag.py "$1/bag" "$1/bench/bag" --window-s 5
    test -f "$1/.sim_eval_out" && rm -rf "$1/bag" "$1/dataset"' _ "${out}"  # the raw bag: only under the marker
fi

echo "sim_node_memory: 2/3 build and run (bench_run.sh glim, the diagnostics logger beside it)"
check_session
run loc bash -c 'set -e
  scripts/build_core.sh > "$1/bench/build.log" 2>&1 && scripts/build_colcon.sh >> "$1/bench/build.log" 2>&1
  source /ws/build/colcon/install/setup.bash
  rm -f "$1/bench/diag.ready"
  python3 sim/scripts/diag_log.py --out "$1/bench/node_diag.jsonl" --ready-file "$1/bench/diag.ready" &
  logger=$!
  for _ in $(seq 60); do test -e "$1/bench/diag.ready" && break; sleep 0.5; done
  test -e "$1/bench/diag.ready" || { kill "$logger" 2> /dev/null; echo "FAIL: the diagnostics logger did not start" >&2; exit 1; }
  status=0
  sim/scripts/bench_run.sh "$1" glim 1 || status=$?
  kill -TERM "$logger" 2> /dev/null || true; wait "$logger" 2> /dev/null || true
  exit "$status"' _ "${out}" || { echo "FAIL: bench_run.sh (out/${name}/bench/glim/run1/node.log)" >&2; exit 1; }

echo "sim_node_memory: 3/3 evaluate and judge"
status=0
run loc bash -c 'set -e
  py() { env -u PYTHONPATH "${GLIM_LOC_PYTHON}" "$@"; }
  run="$1/bench/glim/run1"
  py scripts/evaluate.py --est "${run}/traj.txt" --gt "$1/traj_gt.txt" --out "$1/node_eval" > "$1/node_eval.log" 2>&1 || true
  status=0
  py sim/scripts/rss_sampler.py judge-node --run "${run}" --diag "$1/bench/node_diag.jsonl" --eval "$1/node_eval/eval.json" \
    --mode "$2" --rate "$3" --out "$1/node_memory.json" || status=$?
  exit "${status}"' _ "${out}" "${mode}" "${rate}" || status=$?
echo "sim_node_memory: ${mode} done in $((SECONDS - start)) s, exit ${status}; out/${name}/node_memory.json"
exit "${status}"
