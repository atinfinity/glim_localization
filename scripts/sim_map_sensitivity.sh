#!/bin/bash
# Map sensitivity on one finished yard recording (docs/sim_eval.md, "Map sensitivity (yard)"; issues 9 and 12).
# Runs on the host, never in CI, after scripts/sim_eval.sh with SIM_WORLD=sim_eval_yard:
#   scripts/sim_map_sensitivity.sh <out name> [case ...]       cases: see sim/scripts/map_sensitivity.py (default all, base first)
# 1. sdf2map in the simulation image samples the maps of the density and voxel cases into out/<name>/map_sensitivity/pcd/.
# 2. The development image compiles, replays and evaluates each case (sim/scripts/map_sensitivity.py) and writes
#    out/<name>/map_sensitivity/results.json and results.md. A case with a result is not run again (MAP_SENSITIVITY_FORCE=1).
# Nothing is re-recorded and the recording is not changed. A recording that is not the yard's is refused.
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
name="${1:-}"
usage="usage: sim_map_sensitivity.sh <out name> [case ...] (name: letters, digits, _ . -)"
[[ "${name}" =~ ^[A-Za-z0-9_.-]+$ && "${name}" != . && "${name}" != .. ]] || { echo "${usage}" >&2; exit 2; }
shift
host_out="${repo_root}/out/${name}"
if [[ -L "${host_out}" ]]; then
  echo "FAIL: ${host_out} is a symlink" >&2
  exit 1
fi
for f in dataset/meta.json dataset/traj_gt.txt config record.json; do
  test -e "${host_out}/${f}" \
    || { echo "FAIL: ${host_out}/${f} is missing (a finished scripts/sim_eval.sh ${name} with SIM_WORLD=sim_eval_yard is needed)" >&2; exit 1; }
done
# The cases are checked (and the recording refused when it is not the yard's) before any container starts.
cases=("$@")
python3 "${repo_root}/sim/scripts/map_sensitivity.py" jobs > /dev/null
for c in ${cases[@]+"${cases[@]}"}; do
  [[ "${c}" =~ ^[a-z0-9_]+$ ]] || { echo "${usage}" >&2; exit 2; }
done
first_gt="$(awk '!/^#/ && NF { print $2, $3, $4; exit }' "${host_out}/dataset/traj_gt.txt")"
[[ "${first_gt}" == "4.000000000 4.000000000 1.000000000" ]] \
  || { echo "FAIL: ${host_out} is not the yard recording (the rig starts at ${first_gt}; the yard's is 4 4 1)" >&2; exit 1; }

sim_image="${GLIM_LOC_SIM_IMAGE:-glim_localization:sim}"
docker image inspect "${sim_image}" >/dev/null 2>&1 \
  || { echo "FAIL: image ${sim_image} does not exist (scripts/sim_eval.sh builds it)" >&2; exit 1; }
tty_args=()
if [[ ! -t 0 ]]; then
  tty_args=(-T)
fi
echo "sim_map_sensitivity: sampling the maps (sdf2map, ${sim_image})"
jobs_list="$(python3 "${repo_root}/sim/scripts/map_sensitivity.py" jobs)"
docker compose -f "${repo_root}/docker/sim/compose.yaml" run --rm ${tty_args[@]+"${tty_args[@]}"} sim \
  bash -c 'set -euo pipefail
    mkdir -p "$1/pcd"
    while read -r pcd density voxel; do
      [[ -s "$1/pcd/${pcd}" ]] && continue
      ros2 run sdf2map sdf2map --input sim/worlds/sim_eval_yard.sdf --output "$1/pcd/${pcd}" --model-path sim/models \
        --exclude "^rig\$" --no-download --density "${density}" --voxel "${voxel}" --seed 42 > "$1/pcd/${pcd}.log"
    done <<< "$2"' _ "/ws/out/${name}/map_sensitivity" "${jobs_list}"

# What the results record about the code (the container has no usable git): the hash of the core tree and the image.
# A later call with another core or image is refused unless MAP_SENSITIVITY_FORCE=1.
core_tree="$(git -C "${repo_root}" rev-parse HEAD:glim_localization 2>/dev/null || true)"
image_id="$(docker image inspect --format '{{.Id}}' "${GLIM_LOC_IMAGE:-glim_localization:dev}" 2>/dev/null || true)"
force=()
if [[ "${MAP_SENSITIVITY_FORCE:-}" == 1 ]]; then force=(--force); fi
echo "sim_map_sensitivity: replaying on out/${name}"
exec "${repo_root}/scripts/docker_run.sh" bash -c '
  set -euo pipefail
  if [[ ! -x /ws/build/core/tools/glim_localization_replay || ! -x /ws/build/core/tools/map_compiler ]]; then
    echo "sim_map_sensitivity: building the core (scripts/build_core.sh, tests skipped)"
    GLIM_LOC_CORE_TESTS=skip scripts/build_core.sh > "/ws/out/$1/build_core_map_sensitivity.log" 2>&1 \
      || { echo "FAIL: build_core.sh (out/$1/build_core_map_sensitivity.log)" >&2; exit 1; }
  fi
  name="$1"; export MAP_SENSITIVITY_CORE_TREE="$2" MAP_SENSITIVITY_IMAGE="$3"; shift 3
  env -u PYTHONPATH "${GLIM_LOC_PYTHON}" sim/scripts/map_sensitivity.py run "/ws/out/${name}" "$@"
' _ "${name}" "${core_tree}" "${image_id}" ${force[@]+"${force[@]}"} ${cases[@]+"${cases[@]}"}
