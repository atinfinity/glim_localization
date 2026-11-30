#!/bin/bash
# Check that two Docker containers on one network do not see each other's ROS 2 nodes with
# ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST, the setting of scripts/test_colcon.sh (docs/build.md, "Parallel
# containers"). Runs on the host, needs the Docker socket, so it is not a step of ci.sh.
#   scripts/check_ros_isolation.sh [--rounds N] [--colcon-volume VOLUME] [--log-dir DIR]
# Environment: GLIM_LOC_IMAGE (default glim_localization:dev), GLIM_ISO_NETWORK (default glim_iso, created
# and removed here), GLIM_ISO_DOMAIN (0 to 232, default 77, the same on both sides).
# Per round, on the network:
#   1. control: talker in A and listener in B, both SUBNET. B must get a message with the token within 15 s.
#      If not, the probe cannot see across containers here: exit 2 (inconclusive), not a pass.
#   2. claim: both LOCALHOST, B listens 30 s. B gets 0 messages and `ros2 node list --no-daemon` in B does not
#      show the talker. A listener inside A listens for the same 30 s and must get at least 250 of the 300
#      messages (10 per second; 5 s of margin for the start), and the talker must exit 0 (it was alive).
#   3. recorded, not pinned: B in the network namespace of A (--network container:A) with LOCALHOST, which is
#      not isolated (Fast DDS shared memory can still work); then the same with a shared IPC namespace.
# With --colcon-volume (the build volume of a tree on which build_core.sh and build_colcon.sh have run;
# side a of step 4 runs on that volume itself and replaces its test results, side b on a copy):
#   4. the literal case: scripts/test_colcon.sh in two containers on the network, started back to back (the
#      script deletes its test results, so a shared volume would fail for another reason), each with its own
#      /ws/out, which is also the working directory (colcon writes `log` there, and the tree is mounted
#      read-only). Both must exit 0 and print the run_test_isolated.py line. Step 4 has no failing control of
#      its own: the range is fixed in the test properties at build time, and step 1 shows that the probe
#      sees across the network.
# Exit: 0 all held, 1 a check failed, 2 inconclusive or not runnable (step 1 did not meet; a usage, Docker,
# image, network or volume failure; a container of step 2 killed or not started; `ros2 node list` failed).
# A docker call that fails in other places ends with its own code; a killed container of step 4 counts as 1.
# Self-test hooks (the checks must then fail or the run exit 2): GLIM_ISO_MUTATE=listener-topic |
# claim-subnet | no-talker | talker-dies (the talker stops after 3 s). Any other value is an error.
set -euo pipefail

usage() { echo "usage: check_ros_isolation.sh [--rounds N] [--colcon-volume VOLUME] [--log-dir DIR]" >&2; exit 2; }
die() { echo "check_ros_isolation: $*" >&2; exit 2; }

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
image="${GLIM_LOC_IMAGE:-glim_localization:dev}"
net="${GLIM_ISO_NETWORK:-glim_iso}"
domain="${GLIM_ISO_DOMAIN:-77}"
mutate="${GLIM_ISO_MUTATE:-}"
rounds=3
volume=""
log_dir=""
while (($#)); do
  case "$1" in
    --rounds|--colcon-volume|--log-dir)
      (($# >= 2)) || usage
      case "$1" in
        --rounds) rounds="$2" ;;
        --colcon-volume) volume="$2" ;;
        --log-dir) log_dir="$2" ;;
      esac
      shift 2 ;;
    *) usage ;;
  esac
done
case "${mutate}" in
  ""|listener-topic|claim-subnet|no-talker|talker-dies) ;;
  *) die "unknown GLIM_ISO_MUTATE value '${mutate}'" ;;
esac
[[ "${rounds}" =~ ^[1-9][0-9]*$ ]] || die "--rounds must be a positive integer"
if ! [[ "${domain}" =~ ^[0-9]+$ ]] || ((10#${domain} > 232)); then die "GLIM_ISO_DOMAIN must be an integer from 0 to 232"; fi
docker image inspect "${image}" >/dev/null 2>&1 || die "image ${image} does not exist"
if [[ -n "${volume}" ]]; then
  docker volume inspect "${volume}" >/dev/null 2>&1 || die "volume ${volume} does not exist"
fi
if docker network inspect "${net}" >/dev/null 2>&1; then
  die "network ${net} exists already (another run?); set GLIM_ISO_NETWORK"
fi
[[ -n "${log_dir}" ]] || log_dir="$(mktemp -d)"
mkdir -p "${log_dir}"

# Every container of this run carries the label, so the cleanup finds the ones started in $(...) subshells too.
run_id="iso$$"
label="glim_iso_run=${run_id}"
volumes=()
net_created=0
cleanup() {
  local id
  while IFS= read -r id; do
    [[ -z "${id}" ]] || docker rm -f "${id}" >/dev/null 2>&1 || true
  done < <(docker ps -aq --filter "label=${label}" 2>/dev/null || true)
  if ((${#volumes[@]})); then docker volume rm -f "${volumes[@]}" >/dev/null 2>&1 || true; fi
  if ((net_created)); then docker network rm "${net}" >/dev/null 2>&1 || true; fi
  return 0
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
docker network create "${net}" >/dev/null || die "cannot create the network ${net} (address pools exhausted?)"
net_created=1

netmode="${net}"  # the --network of the probe containers; step 3 sets it to container:<name>
probe_env() { echo "export ROS_DOMAIN_ID=${domain} ROS_AUTOMATIC_DISCOVERY_RANGE=$1 PYTHONDONTWRITEBYTECODE=1"; }
probe() { echo "python3 /probe/ros_isolation_probe.py $*"; }
# start <name> <range> <command> [docker options...]: a detached probe container.
start() {
  local name="$1" range="$2" cmd="$3"
  shift 3
  docker run -d --name "${name}" --label "${label}" --network "${netmode}" -v "${repo_root}/scripts:/probe:ro" "$@" "${image}" \
    bash -c "$(probe_env "${range}"); ${cmd}" >/dev/null || die "cannot start the container ${name}"
}
# run <name> <range> <command> [docker options...]: a foreground probe container; prints its output.
run() {
  local name="$1" range="$2" cmd="$3"
  shift 3
  docker run --name "${name}" --label "${label}" --network "${netmode}" -v "${repo_root}/scripts:/probe:ro" "$@" "${image}" \
    bash -c "$(probe_env "${range}"); ${cmd}"
}

window=30                          # seconds B listens in step 2, and A listens
min_a=$((window * 10 * 5 / 6))     # the talker publishes 10 per second: 300 expected, 250 required

fail=0
for round in $(seq 1 "${rounds}"); do
  token="iso-${run_id}-${round}-${RANDOM}${RANDOM}"
  a="${run_id}_a${round}"
  echo "== round ${round}/${rounds}: token ${token}"
  topic_b=/iso_probe
  [[ "${mutate}" == listener-topic ]] && topic_b=/iso_other

  # 1. control
  start "${a}_c" SUBNET "$(probe talk --token "${token}" --seconds 40)"
  if out="$(run "${a}_cb" SUBNET "$(probe listen --token "${token}" --topic "${topic_b}" --expect some --seconds 15)" 2>&1)"; then
    echo "  1 control (SUBNET, B hears A): ${out}"
  else
    echo "  1 control (SUBNET, B hears A): ${out}"
    die "inconclusive: the probe cannot see across containers here"
  fi
  docker rm -f "${a}_c" "${a}_cb" >/dev/null

  # 2. the claim
  claim_range=LOCALHOST
  [[ "${mutate}" == claim-subnet ]] && claim_range=SUBNET
  talker="$(probe talk --token "${token}" --seconds 45)"
  [[ "${mutate}" == no-talker ]] && talker="sleep 45"
  [[ "${mutate}" == talker-dies ]] && talker="$(probe talk --token "${token}" --seconds 3)"
  a_listen="$(probe listen --token "${token}" --expect some --min "${min_a}" --full --seconds "${window}")"
  start "${a}" "${claim_range}" "${talker} & tpid=\$!; ${a_listen}; rc=\$?; wait \$tpid; trc=\$?; echo talker-rc=\$trc; ((rc == 0)) || exit \$rc; exit \$trc"
  # B: the probe, then the node list with its own status (a failing `ros2 node list` must not read as "not seen").
  b_cmd="$(probe listen --token "${token}" --topic "${topic_b}" --expect none --seconds "${window}"); rc=\$?; ros2 node list --no-daemon > /tmp/nl.txt 2>&1; nrc=\$?; echo nodes-in-B:; cat /tmp/nl.txt; echo node-list-rc=\$nrc; exit \$rc"
  b_rc=0
  b_out="$(run "${a}_b" "${claim_range}" "${b_cmd}" 2>&1)" || b_rc=$?
  a_rc="$(docker wait "${a}")"
  a_out="$(docker logs "${a}" 2>&1)"
  b_nodes="$(sed -n '/^nodes-in-B:$/,/^node-list-rc=/p' <<<"${b_out}" | sed '1d;$d')"
  b_count="$(grep -m1 '^count=' <<<"${b_out}" || true)"
  echo "  2 claim (${claim_range}): B rc=${b_rc}: ${b_count}; ros2 node list in B: $(tr '\n' ' ' <<<"${b_nodes}"); A rc=${a_rc}: $(tr '\n' ' ' <<<"${a_out}")"
  if ((b_rc >= 125)) || ((a_rc >= 125)); then
    die "inconclusive: a container of step 2 was not started or was killed (B rc=${b_rc}, A rc=${a_rc})"
  fi
  if ! grep -q '^node-list-rc=0$' <<<"${b_out}"; then
    echo "${b_out}" > "${log_dir}/round${round}_b.log"
    die "inconclusive: \`ros2 node list\` in B did not run or failed (output in ${log_dir}/round${round}_b.log)"
  fi
  if ((b_rc != 0)) || ((a_rc != 0)) || grep -q 'iso_talker' <<<"${b_nodes}"; then
    echo "  FAIL: round ${round}, step 2" >&2
    echo "${b_out}" > "${log_dir}/round${round}_b.log"
    fail=1
  fi

  # 3. shared namespace: recorded
  start "${a}_s" LOCALHOST "$(probe talk --token "${token}" --seconds 40)" --ipc shareable
  netmode="container:${a}_s"
  s_out="$(run "${a}_sb" LOCALHOST "$(probe listen --token "${token}" --expect some --seconds 15)" 2>&1)" || true
  echo "  3 shared network namespace (LOCALHOST, recorded): ${s_out}"
  # The same with a shared IPC namespace too: Fast DDS then has a /dev/shm in common for its shared memory.
  s_out="$(run "${a}_si" LOCALHOST "$(probe listen --token "${token}" --expect some --seconds 15)" --ipc "container:${a}_s" 2>&1)" || true
  netmode="${net}"
  echo "  3 shared network and IPC namespaces (LOCALHOST, recorded): ${s_out}"
  docker rm -f "${a}" "${a}_b" "${a}_s" "${a}_sb" "${a}_si" >/dev/null
done

# 4. the literal run
if [[ -n "${volume}" ]]; then
  copy="${volume}_${run_id}"
  volumes+=("${copy}")
  docker volume create "${copy}" >/dev/null || die "cannot create the volume ${copy}"
  docker run --rm --label "${label}" -v "${volume}:/from:ro" -v "${copy}:/to" "${image}" bash -c 'cp -a /from/. /to/' \
    || die "cannot copy the volume ${volume}"
  for round in $(seq 1 "${rounds}"); do
    echo "== colcon round ${round}/${rounds}"
    names=()
    for side in a b; do
      vol="${volume}"
      [[ "${side}" == b ]] && vol="${copy}"
      out_vol="${run_id}_out_${side}"
      volumes+=("${out_vol}")
      name="${run_id}_t${side}${round}"
      names+=("${name}")
      docker run -d --name "${name}" --label "${label}" --network "${net}" -w /ws/out \
        -v "${repo_root}:/ws/src/glim_localization:ro" -v "${vol}:/ws/build" -v "${out_vol}:/ws/out" \
        -e CTEST_JOBS="${CTEST_JOBS:-4}" "${image}" /ws/src/glim_localization/scripts/test_colcon.sh >/dev/null \
        || die "cannot start the container ${name}"
    done
    for name in "${names[@]}"; do
      rc="$(docker wait "${name}")"
      docker logs "${name}" > "${log_dir}/${name}.log" 2>&1
      ok_line="no"
      grep -q '^ok: every ROS test of glim_localization_ros2 runs through run_test_isolated.py' "${log_dir}/${name}.log" && ok_line="yes"
      echo "  ${name}: exit ${rc}, run_test_isolated.py line ${ok_line}, log ${log_dir}/${name}.log"
      if [[ "${rc}" != 0 || "${ok_line}" != yes ]]; then fail=1; fi
    done
    docker rm -f "${names[@]}" >/dev/null
  done
fi

if ((fail)); then
  echo "FAIL: ROS isolation check (logs in ${log_dir})" >&2
  exit 1
fi
echo "PASS: ROS isolation check"
