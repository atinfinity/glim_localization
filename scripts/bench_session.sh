#!/bin/bash
# Session checks of scripts/sim_benchmark.sh (docs/benchmark.md, "Session checks"). Sourced, not run.
# Both only READ: they list containers and read the load, they never stop, remove or touch anything.
#   bench_loadavg                      the 1, 5 and 15 minute load (BENCH_LOADAVG replaces /proc/loadavg in tests)
#   bench_wait_load <limit> <max s>    0 as soon as the 1 minute load is below <limit>; 1 after <max s> of waiting
#   bench_foreign <expected list>      prints "extra <name>" / "missing <name>" lines for the difference between
#                                      the running containers and the comma list; 0 when equal, 1 when not,
#                                      2 when docker does not answer (a session that cannot look does not go on)
bench_loadavg() { cut -d' ' -f1-3 "${BENCH_LOADAVG:-/proc/loadavg}"; }

bench_wait_load() {
  local limit="$1" max="$2" poll="${BENCH_LOAD_POLL:-10}" waited=0 load
  while :; do
    load="$(bench_loadavg | cut -d' ' -f1)"
    awk -v l="${load}" -v m="${limit}" 'BEGIN { exit !(l + 0 < m + 0) }' && return 0
    [[ "${waited}" -lt "${max}" ]] || return 1
    sleep "${poll}"
    waited=$((waited + poll))
  done
}

bench_foreign() {
  local expected="$1" running name found=0
  running="$(docker ps --format '{{.Names}}')" || return 2
  while IFS= read -r name; do
    [[ -z "${name}" || ",${expected}," == *",${name},"* ]] || { echo "extra ${name}"; found=1; }
  done <<< "${running}"
  for name in ${expected//,/ }; do
    grep -qxF -- "${name}" <<< "${running}" || { echo "missing ${name}"; found=1; }
  done
  return "${found}"
}
