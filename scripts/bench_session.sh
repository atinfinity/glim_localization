#!/bin/bash
# Session checks of scripts/sim_benchmark.sh (docs/benchmark.md, "Session checks"). Sourced, not run.
# Both only READ: they list containers and read the load, they never stop, remove or touch anything.
#   bench_loadavg                      the 1, 5 and 15 minute load (BENCH_LOADAVG replaces /proc/loadavg in tests)
#   bench_wait_load <limit> <max s>    0 as soon as the 1 minute load is below <limit>; 1 after <max s> of waiting;
#                                      2 when the load cannot be read (bench_loadavg fails: file missing, empty or
#                                      not three decimal numbers); that is never read as a quiet host.
#                                      With 0 and 1, BENCH_LOAD_READ is the reading that decided: record that one
#   bench_foreign <expected list>      prints "extra <name>" / "missing <name>" lines for the difference between
#                                      the running containers and the comma list; 0 when equal, 1 when not,
#                                      2 when docker does not answer (a session that cannot look does not go on)
bench_loadavg() {
  local file="${BENCH_LOADAVG:-/proc/loadavg}" one five fifteen
  [[ -r "${file}" ]] || return 1
  read -r one five fifteen _ < "${file}" || return 1
  local v
  for v in "${one}" "${five}" "${fifteen}"; do  # a decimal number only: anything else is not a reading
    [[ "${v}" =~ ^[0-9]+(\.[0-9]+)?$ ]] || return 1
  done
  echo "${one} ${five} ${fifteen}"
}

bench_wait_load() {
  local limit="$1" max="$2" poll="${BENCH_LOAD_POLL:-10}" waited=0 load
  while :; do
    BENCH_LOAD_READ="$(bench_loadavg)" || return 2  # no reading is not a quiet host
    load="${BENCH_LOAD_READ%% *}"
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
