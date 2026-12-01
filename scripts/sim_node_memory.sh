#!/bin/bash
# Memory of the ROS 2 node on a long run (issue 146, docs/sim_eval.md "Node memory"). Runs on the host, never in CI:
#   scripts/sim_node_memory.sh [--print] pilot <name> --source <dir>
#   scripts/sim_node_memory.sh [--print] hour <name>
# pilot: the first 300 s of the bag of a stored run <dir> (out/<name> of a sim_eval.sh style run with bench/bag or bag, config,
#   map, map_export.pcd and traj_gt.txt); <dir> is mounted read only and copied, never changed. One block of 300 s.
# hour: record sim_eval_yard_loop_1h (3600 s) with record.sh, the map with sdf2map, the data of localize.sh (prepare
#   only; its dataset is deleted at once, nothing later reads it), restamp the raw bag into bench/bag and delete the raw
#   bag (36 GB, only the one this script recorded under the .sim_eval_out marker). Six blocks of 600 s. The disk peak is
#   about 75 GB (raw bag and restamped bag together, with the map and the 17 GiB dataset gone); it refuses to start
#   below SIM_NODE_MIN_FREE_GIB (default 100) free under out/.
# Both then run sim/scripts/bench_run.sh glim (unchanged, plays at 1.0) with the diagnostics logger of
# sim/scripts/diag_log.py beside it, evaluate.py for the ATE, and `rss_sampler.py judge-node` (the rule). Output in
# out/<name>: bench/glim/run1, bench/node_diag.jsonl, node_eval/eval.json, node_memory.json, session.json (the load and
# the containers before and after the run, MALLOC_ARENA_MAX when set).
# Exit codes: 0 = bounded or pilot_pass; 1 = ONLY when node_memory.json says grows; 3 = invalid (reasons in the json);
# 4 = any failure (docker, a build, bench_run.sh, the logger, a crash of Python, foreign containers, load), the step is
# named on stderr; 2 = bad arguments. out/<name> that holds a result (node_memory.json or bench/glim) is refused: take
# another <name> for a second run; an earlier directory without a result (a failed recording) is emptied.
# Order, as scripts/sim_benchmark.sh: images and build first, then the data, then the session checks (containers, load;
# scripts/bench_session.sh, nothing is stopped) right before the run. The run is in the service loc with
# ROS_DOMAIN_ID and ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST as in the benchmark. MALLOC_ARENA_MAX goes into the container
# only when set. SIM_NODE_EXPECTED_CONTAINERS (a comma list, default none), SIM_BENCH_LOAD_LIMIT (1.0), SIM_BENCH_LOAD_WAIT
# (300). --print writes the plan and runs nothing. --selftest exit-code <judge status> <outcome> prints the exit code
# (for the tests). Not sampled: the player, the recorder and the launch process; only the node's RSS is judged.
# The rate is 1.0: bench_run.sh plays at 1.0 (the judge, rss_sampler.py judge-node, takes any --rate).
# Like sim_eval.sh it runs `docker compose build sim` first, which refreshes the shared image glim_localization:sim (cheap when cached).
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
usage="usage: sim_node_memory.sh [--print] pilot <name> --source <dir> | hour <name> (name: letters, digits, _ . -)"
die() { echo "sim_node_memory: $1" >&2; echo "${usage}" >&2; exit 2; }
exit_code_for() {  # <judge status> <outcome in node_memory.json or empty>: 0 | 1 (grows) | 3 (invalid) | 4 (anything else)
  case "$1:$2" in
    0:bounded | 0:pilot_pass) echo 0 ;;
    1:grows) echo 1 ;;
    3:invalid) echo 3 ;;
    *) echo 4 ;;
  esac
}
if [[ "${1:-}" == --selftest && "${2:-}" == exit-code ]]; then exit_code_for "${3:-}" "${4:-}"; exit 0; fi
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
host_out="${repo_root}/out/${name}"
if [[ -n "${source_dir}" ]]; then  # a source inside the output would be emptied by this very script
  real_src="$(python3 -c 'import os, sys; print(os.path.realpath(sys.argv[1]))' "${source_dir}")"
  real_out="$(python3 -c 'import os, sys; print(os.path.realpath(sys.argv[1]))' "${host_out}")"
  [[ "${real_src}/" != "${real_out}/"* && "${real_out}/" != "${real_src}/"* ]] \
    || die "the source ${source_dir} and the output out/${name} overlap (after realpath)"
fi
rate=1.0
limit_s=300
[[ "${mode}" == pilot ]] || limit_s=3600
out="/ws/out/${name}"
marker_name=.sim_eval_out
load_limit="${SIM_BENCH_LOAD_LIMIT:-1.0}"
load_wait="${SIM_BENCH_LOAD_WAIT:-300}"
expected="${SIM_NODE_EXPECTED_CONTAINERS:-}"
min_free_gib="${SIM_NODE_MIN_FREE_GIB:-100}"
malloc_args=()
if [[ -n "${MALLOC_ARENA_MAX:-}" ]]; then
  [[ "${MALLOC_ARENA_MAX}" =~ ^[1-9][0-9]*$ ]] || die "MALLOC_ARENA_MAX must be a positive integer"
  malloc_args=(-e "MALLOC_ARENA_MAX=${MALLOC_ARENA_MAX}")
fi
local_ros=(-e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}" -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST)  # as scripts/sim_benchmark.sh

if [[ "${print}" -eq 1 ]]; then
  echo "plan: mode=${mode} rate=${rate} name=${name} out=out/${name} data seconds=${limit_s}"
  echo "1. images and build first: docker compose build sim; loc: build_core.sh and build_colcon.sh (bench/build.log)"
  if [[ "${mode}" == pilot ]]; then
    echo "2. copy config, map, map_export.pcd, traj_gt.txt from ${source_dir} (mounted read only) into out/${name}"
    echo "3. cut: restamp_bag.py <source>/bench/bag (else <source>/bag) bench/bag --max-seconds 300 --window-s 5 (the source stays as it is)"
  else
    echo "2. refuses to start below ${min_free_gib} GiB free under out/; record: SIM_WORLD=sim_eval_yard_loop_1h SIM_DURATION=3600 record.sh, sdf2map, localize.sh prepare only (its dataset is deleted at once); out/${name} is created with the ${marker_name} marker"
    echo "3. restamp: restamp_bag.py bag bench/bag --window-s 5, then delete the raw bag (only under the marker)"
  fi
  echo "4. session check right before the run: containers other than [${expected}] and the load below ${load_limit} (waits up to ${load_wait} s); only looks; the load and the containers before and after go to session.json"
  echo "   run in loc with ${local_ros[*]} ${malloc_args[*]:-}: diag_log.py beside sim/scripts/bench_run.sh out glim 1 (plays at 1.0, the whole bench/bag)"
  echo "5. judge: evaluate.py (ATE) and rss_sampler.py judge-node --mode ${mode} --rate ${rate} -> out/${name}/node_memory.json; exit 0 bounded or pilot_pass, 1 grows, 3 invalid, 4 any failure"
  exit 0
fi

# shellcheck source=scripts/bench_session.sh
source "${repo_root}/scripts/bench_session.sh"
fail() { echo "FAIL: $1" >&2; exit 4; }
trap 'echo "FAIL: line ${LINENO}" >&2; exit 4' ERR  # a command that set -e stops on is a failure, never 1 (grows)
compose=(docker compose -f "${repo_root}/docker/sim/compose.yaml")
run() {  # <compose run arguments...>
  "${compose[@]}" run --rm -T "$@"
}
marker="${host_out}/${marker_name}"
if [[ -L "${host_out}" || -L "${marker}" ]]; then fail "${host_out} or its marker is a symlink"; fi
if [[ -e "${host_out}" && ! -f "${marker}" ]]; then
  fail "${host_out} exists and was not created by this script or sim_eval.sh (no ${marker_name}); choose another name"
fi
if [[ -e "${host_out}/node_memory.json" || -e "${host_out}/bench/glim" ]]; then
  fail "${host_out} holds the result of a run; this script never deletes one: choose another name"
fi
if [[ "${mode}" == pilot ]]; then
  for f in config map map_export.pcd traj_gt.txt; do
    test -e "${source_dir}/${f}" || fail "${source_dir}/${f} is missing"
  done
  source_bag=bench/bag  # the restamped bag of a benchmark run, else the raw bag of sim_eval.sh (restamped by the cut)
  test -e "${source_dir}/${source_bag}" || source_bag=bag
  test -e "${source_dir}/${source_bag}" || fail "${source_dir} has neither bench/bag nor bag"
  source_dir="$(cd "${source_dir}" && pwd)"
fi
mkdir -p "${repo_root}/out"
if [[ "${mode}" == hour ]]; then
  free_kb="$(df -Pk "${repo_root}/out" | awk 'NR == 2 { print $4 }')"
  [[ "${free_kb}" =~ ^[0-9]+$ ]] || fail "cannot read the free space under out/"
  [[ "${free_kb}" -ge $((min_free_gib * 1024 * 1024)) ]] || fail "less than ${min_free_gib} GiB free under out/ (the hour needs about 75 GB)"
fi

containers_now() { docker ps --format '{{.Names}}' | paste -sd, -; }
session_record=""  # the lines of session.json
record_session() {  # <when>
  session_record+="$(printf '%s\t%s\t%s' "$1" "$(bench_loadavg || echo unreadable)" "$(containers_now || echo unreadable)")"$'\n'
}
no_foreign() {
  local rc=0 foreign
  foreign="$(bench_foreign "${expected}")" || rc=$?
  [[ "${rc}" -eq 0 ]] || fail "foreign containers (or docker does not answer): ${foreign//$'\n'/ }"
}
check_session() {  # the checks before a benchmark run (the containers again after the wait); they only look
  no_foreign
  bench_wait_load "${load_limit}" "${load_wait}" || fail "the host load is not below ${load_limit} after ${load_wait} s (or unreadable)"
  no_foreign
  record_session before
}

start=${SECONDS}
echo "sim_node_memory: 1/4 images and build"
"${compose[@]}" build sim || fail "docker compose build sim"
run sim bash -c 'set -e; rm -rf "$1"; mkdir -p "$1/bench"
  echo "created by scripts/sim_node_memory.sh; emptied at the start of every run" > "$1/$2"' _ "${out}" "${marker_name}" \
  || fail "the output directory"
run loc bash -c '{ scripts/build_core.sh && scripts/build_colcon.sh; } > "$1/bench/build.log" 2>&1' _ "${out}" \
  || fail "build (out/${name}/bench/build.log)"

echo "sim_node_memory: 2/4 the data"
if [[ "${mode}" == pilot ]]; then
  run -v "${source_dir}:/src:ro" sim bash -c 'set -e
    for f in config map map_export.pcd traj_gt.txt; do cp -r "/src/$f" "$1/$f"; done
    python3 sim/scripts/restamp_bag.py "/src/$2" "$1/bench/bag" --max-seconds 300 --window-s 5' _ "${out}" "${source_bag}" \
    || fail "copy and cut of the stored run"
else
  export SIM_WORLD=sim_eval_yard_loop_1h SIM_DURATION=3600
  source "${repo_root}/sim/scripts/sim_world.sh"
  sim_world_select || exit 2
  run -e SIM_WORLD -e SIM_DURATION sim sim/scripts/record.sh "${out}" || fail "record.sh"
  run -e SIM_WORLD sim ros2 run sdf2map sdf2map --input "$(sim_world_sdf)" --output "${out}/map.pcd" \
    --model-path sim/models --exclude '^rig$' --no-download --density 400 --voxel 0.05 --seed 42 || fail "sdf2map"
  run -e SIM_WORLD -e LOCALIZE_PREPARE_ONLY=1 loc sim/scripts/localize.sh "${out}" || fail "localize.sh (prepare only)"
  # nothing reads the dataset (17 GiB) any more; the raw bag goes after its restamp, both only under the marker
  run sim bash -c 'set -e; test -f "$1/.sim_eval_out"; rm -rf "$1/dataset"; mkdir -p "$1/bench"
    python3 sim/scripts/restamp_bag.py "$1/bag" "$1/bench/bag" --window-s 5; rm -rf "$1/bag"' _ "${out}" || fail "restamp of the raw bag"
fi

echo "sim_node_memory: 3/4 session check, then the run (bench_run.sh glim, the diagnostics logger beside it)"
check_session
run "${local_ros[@]}" ${malloc_args[@]+"${malloc_args[@]}"} loc bash -c 'set -e
  source /ws/build/colcon/install/setup.bash
  rm -f "$1/bench/diag.ready"
  python3 sim/scripts/diag_log.py --out "$1/bench/node_diag.jsonl" --ready-file "$1/bench/diag.ready" &
  logger=$!
  for _ in $(seq 60); do test -e "$1/bench/diag.ready" && break; sleep 0.5; done
  test -e "$1/bench/diag.ready" || { kill "$logger" 2> /dev/null; echo "FAIL: the diagnostics logger did not start" >&2; exit 1; }
  status=0
  sim/scripts/bench_run.sh "$1" glim 1 || status=$?
  logger_status=0
  if kill -0 "$logger" 2> /dev/null; then kill -TERM "$logger"; else logger_status=99; fi  # 99: it died during the run
  wait "$logger" 2> /dev/null || { [[ "$logger_status" -ne 0 ]] || logger_status=$?; }
  [[ "$status" -eq 0 ]] || exit "$status"
  [[ "$logger_status" -eq 0 ]] || { echo "FAIL: the diagnostics logger ended with $logger_status" >&2; exit 98; }' _ "${out}" \
  && run_status=0 || run_status=$?
record_session after
printf '%s' "${session_record}"  # in the log too
printf '%s' "${session_record}" | python3 -c '
import json, sys, os
rows = [line.rstrip("\n").split("\t") for line in sys.stdin if line.strip()]
out = {r[0]: {"load": r[1], "containers": r[2]} for r in rows}
out["malloc_arena_max"] = os.environ.get("MALLOC_ARENA_MAX")
print(json.dumps(out, indent=2))' | run sim bash -c 'cat > "$1/session.json"' _ "${out}" || fail "session.json was not written"
[[ "${run_status}" -eq 0 ]] || fail "bench_run.sh or the logger exit ${run_status} (out/${name}/bench/glim/run1/node.log)"

echo "sim_node_memory: 4/4 evaluate and judge"
judge_status=0
run loc bash -c 'set -e
  py() { env -u PYTHONPATH "${GLIM_LOC_PYTHON}" "$@"; }
  run="$1/bench/glim/run1"
  rm -f "$1/node_memory.json"
  py scripts/evaluate.py --est "${run}/traj.txt" --gt "$1/traj_gt.txt" --out "$1/node_eval" > "$1/node_eval.log" 2>&1 \
    || { echo "FAIL: evaluate.py (node_eval.log)" >&2; exit 97; }
  status=0
  py sim/scripts/rss_sampler.py judge-node --run "${run}" --diag "$1/bench/node_diag.jsonl" --eval "$1/node_eval/eval.json" \
    --mode "$2" --rate "$3" --out "$1/node_memory.json" || status=$?
  exit "${status}"' _ "${out}" "${mode}" "${rate}" || judge_status=$?
outcome=""
if [[ -f "${host_out}/node_memory.json" ]]; then
  outcome="$(python3 -c 'import json, sys; print(json.load(open(sys.argv[1])).get("outcome", ""))' "${host_out}/node_memory.json" 2> /dev/null || true)"
fi
code="$(exit_code_for "${judge_status}" "${outcome}")"
echo "sim_node_memory: ${mode} done in $((SECONDS - start)) s, judge exit ${judge_status}, outcome ${outcome:-none}, exit ${code}; out/${name}/node_memory.json"
[[ "${code}" -ne 4 ]] || echo "FAIL: step 4/4 (evaluate.py or judge-node crashed: judge exit ${judge_status})" >&2
exit "${code}"
