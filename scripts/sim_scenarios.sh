#!/bin/bash
# Scenario suites on one finished sim_eval.sh recording (docs/sim_eval.md, "Scenarios"; issue 9, Step 2).
# Runs on the host, never in CI, after scripts/sim_eval.sh:
#   scripts/sim_scenarios.sh <out name> <suite>
#   suites: offsets        initial pose offset sweep (translation, yaw, z, roll; yaw search off and on)
#           boundary_full  the 12 boundary cases of `offsets` over the whole recording (run `offsets` first)
#           mapchange      the whole recording against 7 changed maps (worlds with models removed or boxes added)
#           drops          IMU dropouts and frame drops on derived datasets (scripts/replay_drop.py), one-thread config
#           basin          initial poses around the start over the whole recording, one-thread config (#162)
# Uses out/<out name> of sim_eval.sh (needs its .sim_eval_out marker, dataset, map and config) and writes
# out/<out name>/scenarios/<suite>/ (results.json, results.md, runs/), which is replaced. Nothing is
# re-recorded and the recording itself is not changed. The replays run in the development image (the
# core is built in its build volume first when it is not built; COMPOSE_PROJECT_NAME selects the compose
# project and so that volume). SIM_SCENARIOS_JOBS (default 2) replays run in parallel.
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
name="${1:-}"
suite="${2:-}"
usage="usage: sim_scenarios.sh <out name> <suite: offsets|boundary_full|mapchange|drops|basin> (name: letters, digits, _ . -)"
[[ "${name}" =~ ^[A-Za-z0-9_.-]+$ && "${name}" != . && "${name}" != .. ]] || { echo "${usage}" >&2; exit 2; }
[[ "${suite}" == offsets || "${suite}" == boundary_full || "${suite}" == mapchange || "${suite}" == drops || "${suite}" == basin ]] || { echo "${usage}" >&2; exit 2; }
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

# What the results record about the code: the commit (with a dirty flag), the base on origin/main ("unknown" when it is missing, never a local branch), the hash of the core
# tree and the development image. The container has no usable git (the worktree's .git points outside the mount),
# so they are passed in as arguments and exported there for mapchange.py.
commit_env=(
  "SIM_SCENARIOS_COMMIT=$(git -C "${repo_root}" rev-parse HEAD 2>/dev/null || true)"
  "SIM_SCENARIOS_DIRTY=$(if state=$(git -C "${repo_root}" status --porcelain 2>/dev/null); then [[ -n "${state}" ]] && echo yes || echo no; else echo unknown; fi)"
  "SIM_SCENARIOS_BASE=$(git -C "${repo_root}" merge-base HEAD origin/main 2>/dev/null || echo unknown)"
  "SIM_SCENARIOS_CORE_TREE=$(git -C "${repo_root}" rev-parse HEAD:glim_localization 2>/dev/null || true)"
  "SIM_SCENARIOS_IMAGE=$(docker image inspect --format '{{.Id}}' "${GLIM_LOC_IMAGE:-glim_localization:dev}" 2>/dev/null || true)"
)

if [[ "${suite}" == mapchange ]]; then
  # The variant maps are sampled in the simulation image (sdf2map), which must exist: it is not built here.
  sim_image="${GLIM_LOC_SIM_IMAGE:-glim_localization:sim}"
  docker image inspect "${sim_image}" >/dev/null 2>&1 \
    || { echo "FAIL: image ${sim_image} does not exist (scripts/sim_eval.sh builds it)" >&2; exit 1; }
  echo "sim_scenarios: sampling the variant maps (sdf2map, ${sim_image})"
  tty_args=()
  if [[ ! -t 0 ]]; then
    tty_args=(-T)
  fi
  docker compose -f "${repo_root}/docker/sim/compose.yaml" run --rm ${tty_args[@]+"${tty_args[@]}"} \
    -e "SIM_SCENARIOS_COMMIT=${commit_env[0]#*=}" \
    -e "SIM_SCENARIOS_SIM_IMAGE=$(docker image inspect --format '{{.Id}}' "${sim_image}")" sim \
    bash -c 'set -euo pipefail
      rm -rf "$1" && mkdir -p "$1"
      python3 sim/scripts/world_variant.py build --base sim/worlds/sim_eval_room.sdf --out "$1" --model-path sim/models' \
    _ "/ws/out/${name}/scenarios/mapchange_maps"
fi

echo "sim_scenarios: ${suite} on out/${name}"
exec "${repo_root}/scripts/docker_run.sh" bash -c '
  set -euo pipefail
  export SIM_SCENARIOS_COMMIT="$4" SIM_SCENARIOS_DIRTY="$5" SIM_SCENARIOS_BASE="$6" SIM_SCENARIOS_CORE_TREE="$7" SIM_SCENARIOS_IMAGE="$8"
  if [[ ! -x /ws/build/core/tools/glim_localization_replay ]]; then
    echo "sim_scenarios: building the core (scripts/build_core.sh, tests skipped)"
    GLIM_LOC_CORE_TESTS=skip scripts/build_core.sh > "/ws/out/$1/build_core_scenarios.log" 2>&1 \
      || { echo "FAIL: build_core.sh (out/$1/build_core_scenarios.log)" >&2; exit 1; }
  fi
  env -u PYTHONPATH "${GLIM_LOC_PYTHON}" sim/scripts/scenarios.py "/ws/out/$1" "$2" --jobs "$3"
' _ "${name}" "${suite}" "${jobs}" "${commit_env[@]#*=}"
