#!/bin/bash
# Scenario suites on one finished sim_eval.sh recording (docs/sim_eval.md, "Scenarios"; issue 9, Step 2).
# Runs on the host, never in CI, after scripts/sim_eval.sh:
#   scripts/sim_scenarios.sh <out name> <suite>
#   suites: offsets        initial pose offset sweep (translation, yaw, z, roll; yaw search off and on)
#           boundary_full  the 12 boundary cases of `offsets` over the whole recording (run `offsets` first)
# Uses out/<out name> of sim_eval.sh (needs its .sim_eval_out marker, dataset, map and config) and writes
# out/<out name>/scenarios/<suite>/ (results.json, results.md, runs/), which is replaced. Nothing is
# re-recorded and the recording itself is not changed. The replays run in the development image (the
# core is built in its build volume first when it is not built; COMPOSE_PROJECT_NAME selects the compose
# project and so that volume). SIM_SCENARIOS_JOBS (default 2) replays run in parallel.
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
name="${1:-}"
suite="${2:-}"
usage="usage: sim_scenarios.sh <out name> <suite: offsets|boundary_full> (name: letters, digits, _ . -)"
[[ "${name}" =~ ^[A-Za-z0-9_.-]+$ && "${name}" != . && "${name}" != .. ]] || { echo "${usage}" >&2; exit 2; }
[[ "${suite}" == offsets || "${suite}" == boundary_full ]] || { echo "${usage}" >&2; exit 2; }
jobs="${SIM_SCENARIOS_JOBS:-2}"
[[ "${jobs}" =~ ^[1-9][0-9]*$ ]] || { echo "sim_scenarios: SIM_SCENARIOS_JOBS must be a positive integer" >&2; exit 2; }
host_out="${repo_root}/out/${name}"
if [[ -L "${host_out}" || -L "${host_out}/.sim_eval_out" ]]; then
  echo "FAIL: ${host_out} or its marker is a symlink" >&2
  exit 1
fi
for f in .sim_eval_out dataset/meta.json dataset/traj_gt.txt map config; do
  test -e "${host_out}/${f}" \
    || { echo "FAIL: ${host_out}/${f} is missing (a finished scripts/sim_eval.sh ${name} is needed)" >&2; exit 1; }
done

echo "sim_scenarios: ${suite} on out/${name}"
exec "${repo_root}/scripts/docker_run.sh" bash -c '
  set -euo pipefail
  if [[ ! -x /ws/build/core/tools/glim_localization_replay ]]; then
    echo "sim_scenarios: building the core (scripts/build_core.sh, tests skipped)"
    GLIM_LOC_CORE_TESTS=skip scripts/build_core.sh > "/ws/out/$1/build_core_scenarios.log" 2>&1 \
      || { echo "FAIL: build_core.sh (out/$1/build_core_scenarios.log)" >&2; exit 1; }
  fi
  env -u PYTHONPATH "${GLIM_LOC_PYTHON}" sim/scripts/scenarios.py "/ws/out/$1" "$2" --jobs "$3"
' _ "${name}" "${suite}" "${jobs}"
