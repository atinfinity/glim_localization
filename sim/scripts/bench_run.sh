#!/bin/bash
# One benchmark run of one method on the Gazebo bag (scripts/sim_benchmark.sh, docs/benchmark.md):
#   sim/scripts/bench_run.sh <out dir> <glim|glim_gpu|glim_m2|glim_r|glim_k|lidarloc|lidarloc_noimu> <run> [variant] [--gt <tum>]
#   sim/scripts/bench_run.sh <out dir> <method> <run> --init-offset <case>
# glim runs in the development image (glim_localization:dev, after scripts/build_core.sh and
# scripts/build_colcon.sh), lidarloc and lidarloc_noimu in the baseline image
# (glim_localization:baseline-lidarloc). glim_gpu (scripts/sim_benchmark.sh with SIM_BENCH_GPU=1) is glim with the GPU
# odometry, in the CUDA image: it must prove that the GPU module ran (sim/scripts/bench_gpu.py), or there is no run.
# glim_m2, glim_r and glim_k (SIM_BENCH_METHODS) are glim with the settings of a scan loss arm (ros_config.py --arm M2, R, K:
# map_max_submaps 2, points_qos reliable, keep_last 20); the config has arm_ref.json.
# Needs the sim_eval.sh output in <out> (config, map, map_export.pcd, traj_gt.txt) and the restamped bag in
# <out>/bench/bag. Writes <out>/bench/<method>/run<run>: the config or the parameters, the logs, and the files of sim/scripts/bench_recorder.py.
# With a variant (scripts/sim_benchmark.sh <name> <runs> <maps>) the map and its PCD are those of
# <out>/bench/maps/<variant> (sim/scripts/bench_maps.py prepare), the run goes to
# <out>/bench/maps/<variant>/<method>/run<run>, and map_ref.json records the hashes of the files it used.
# --gt: the reference in the frame of the map (default <out>/traj_gt.txt). The node starts from its first pose, map_ref.json
# records its sha256, and the glim runs also record the tiles used per frame and whether the tile count warning was logged.
# --init-offset: a wrong initial pose (a case of sim/scripts/bench_init.py, the same for every method). The run goes to
# <out>/bench/offsets/<case>/<method>/run<run>, and init_ref.json records the pose the node was given. Not with a variant or
# --gt, and refused (exit 2) beside runs without an offset, and the other way round.
# SIM_BENCH_STAGE_TRACE=1 (glim methods): the node writes its stage trace to <run dir>/stages.csv
# (GLIM_LOCALIZATION_STAGE_TRACE, scripts/stage_breakdown.py, docs/benchmark.md "Stage trace"). Unset: the commands are the same as without it.
# Steps: start the node from the ground truth at the first frame, wait until it is active, start the
# recorder, play the bag at 1x with --clock (the two sensor topics only), stop.
set -eo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
usage="usage: bench_run.sh <out dir> <glim|glim_gpu|glim_m2|glim_r|glim_k|lidarloc|lidarloc_noimu> <run> [variant] [--gt <tum>] | --init-offset <case>"
out="${1:?${usage}}"
method="${2:?${usage}}"
run="${3:?${usage}}"
shift 3
variant=""
gt=""
init_offset=""
while [[ $# -gt 0 ]]; do
  if [[ "$1" == --gt ]]; then
    gt="${2:?${usage}}"
    shift 2
  elif [[ "$1" == --init-offset ]]; then
    init_offset="${2:?${usage}}"
    shift 2
  else
    variant="$1"
    shift
  fi
done
gt_args=()
[[ -z "${gt}" ]] || gt_args=(--gt "${gt}")
init_args=()
if [[ -n "${init_offset}" ]]; then
  [[ -z "${variant}${gt}" ]] || { echo "${usage}" >&2; exit 2; }
  init_args=(--init-offset "${init_offset}")
fi
bag="${out}/bench/bag"
# The recording's own map or that of the variant, one function (bench_maps.py paths): map, PCD, run directory.
paths_out="$(python3 "${repo_root}/sim/scripts/bench_maps.py" paths "${out}" "${method}" "${run}" ${variant:+"${variant}"})"
{ IFS= read -r map_dir; IFS= read -r map_pcd; IFS= read -r dir; } <<< "${paths_out}"
# One bench directory holds the runs of one session: with offsets or without (exit 2, nothing is touched).
python3 "${repo_root}/sim/scripts/bench_init.py" guard "${out}" "${method}" "${run}" ${init_offset:+"${init_offset}"}
[[ -z "${init_offset}" ]] || dir="${out}/bench/offsets/${init_offset}/${method}/run${run}"
cloud_topic=/sim_eval/lidar/points
imu_topic=/sim_eval/imu
for f in "${out}/config" "${map_dir}" "${map_pcd}" "${gt:-${out}/traj_gt.txt}" "${out}/bench/bag"; do
  test -e "${f}" || { echo "FAIL: ${f} is missing (run scripts/sim_benchmark.sh)" >&2; exit 1; }
done
rm -rf "${dir}"
mkdir -p "${dir}"

case "${method}" in
  glim | glim_gpu | glim_m2 | glim_r | glim_k)
    : "${GLIM_LOC_PYTHON:?GLIM_LOC_PYTHON is not set (glim runs in the dev container)}"
    colcon_setup="${BENCH_COLCON_SETUP:-/ws/build/colcon/install/setup.bash}"  # the variable is for tests
    test -f "${colcon_setup}" || { echo "FAIL: the ROS packages are not built" >&2; exit 1; }
    # shellcheck disable=SC1090
    source "${colcon_setup}"
    config="${dir}/config"
    gpu_args=()
    if [[ "${method}" == glim_gpu ]]; then
      [[ "${GLIM_LOC_BUILD_WITH_CUDA:-}" == ON ]] || { echo "FAIL: glim_gpu needs the CUDA image (service loc-cuda, or dev-jetson on a Jetson)" >&2; exit 1; }
      [[ "$(nvidia-smi -L 2> /dev/null || true)" == "GPU "* ]] || { echo "FAIL: nvidia-smi shows no GPU" >&2; exit 1; }
      config="${dir}/config/gpu"
      gpu_args=(--gpu)
    elif [[ "${method}" != glim ]]; then  # the arms (ARM_METHODS of ros_config.py)
      case "${method}" in glim_m2) gpu_args=(--arm M2) ;; glim_r) gpu_args=(--arm R) ;; glim_k) gpu_args=(--arm K) ;; esac
    fi
    env -u PYTHONPATH "${GLIM_LOC_PYTHON}" "${repo_root}/sim/scripts/ros_config.py" "${out}" "${dir}/config" \
      ${gpu_args[@]+"${gpu_args[@]}"} ${gt_args[@]+"${gt_args[@]}"} ${init_args[@]+"${init_args[@]}"}
    launch=(ros2 launch glim_localization_ros2 localization.launch.py use_sim_time:=true
            config_path:="${config}" map_path:="${map_dir}")
    exe=lib/glim_localization_ros2/glim_localization_node
    pose_topic=/glim_localization/pose
    recorder_args=(--node-input ${gt:+--node-tiles})  # the node's own count of received clouds (/diagnostics, bench_recorder.py)
    ready() { grep -q "active: waiting for" "${dir}/node.log"; }
    ;;
  lidarloc | lidarloc_noimu)
    baseline_setup="${BENCH_BASELINE_SETUP:-/opt/baseline_ws/install/setup.bash}"  # the variable is for tests
    test -f "${baseline_setup}" || { echo "FAIL: not in the baseline image" >&2; exit 1; }
    # shellcheck disable=SC1090
    source "${baseline_setup}"
    share="$(ros2 pkg prefix --share lidar_localization_ros2)"
    no_imu=()
    [[ "${method}" == lidarloc_noimu ]] && no_imu=(--no-imu)
    frame="$(python3 "${repo_root}/sim/scripts/bench_params.py" "${share}/param/localization.yaml" "${out}" \
      "${bag}" "${dir}/params" --map "${map_pcd}" ${no_imu[@]+"${no_imu[@]}"} ${gt_args[@]+"${gt_args[@]}"} \
      ${init_args[@]+"${init_args[@]}"})"
    # The LiDAR in the IMU frame (the base frame), same axes: T_IMU_LIDAR of sim/scripts/localize.sh.
    launch=(ros2 launch lidar_localization_ros2 lidar_localization.launch.py
            localization_param_dir:="${dir}/params/localization.yaml"
            cloud_topic:="${cloud_topic}" imu_topic:="${imu_topic}"
            lidar_frame_id:="${frame}" lidar_tf_x:=0.10 lidar_tf_y:=0.0 lidar_tf_z:=0.20)
    exe=lib/lidar_localization_ros2/lidar_localization_node
    pose_topic=/pcl_pose
    recorder_args=()  # the baseline publishes no count: unknown in the result
    ready() { ros2 lifecycle get /lidar_localization 2> /dev/null | grep -q '^active'; }
    ;;
  *)
    echo "${usage}" >&2
    exit 2
    ;;
esac
printf '%q ' "${launch[@]}" > "${dir}/launch.txt"
echo >> "${dir}/launch.txt"
# The map the node is launched with, read back from launch.txt or overrides.json (not from the variables above):
# scripts/compare_methods.py checks it against bench/maps/<variant>/map.json.
[[ -z "${variant}" ]] || python3 "${repo_root}/sim/scripts/bench_maps.py" ref "${variant}" "${dir}"
# The initial pose, read back from the file the node is launched with (not from the variables above).
[[ -z "${init_offset}" ]] || python3 "${repo_root}/sim/scripts/bench_init.py" ref "${init_offset}" "${method}" "${dir}"

# Background jobs of a script ignore SIGINT, so they are stopped with SIGTERM.
sampler=
if [[ "${method}" == glim_gpu ]]; then
  trap 'exit 130' INT TERM
  python3 "${repo_root}/sim/scripts/bench_gpu.py" sample "${dir}/gpu_samples.jsonl" > "${dir}/gpu_samples.log" 2>&1 &
  sampler=$!
  for _ in $(seq 60); do  # the `before` sample must not see the node
    test -s "${dir}/gpu_samples.jsonl" && break
    kill -0 "${sampler}" 2> /dev/null || break
    sleep 0.5
  done
  test -s "${dir}/gpu_samples.jsonl" \
    || { kill -TERM "${sampler}" 2> /dev/null || true; cat "${dir}/gpu_samples.log" >&2; echo "FAIL: the GPU sampler did not start" >&2; exit 1; }
fi
if [[ "${SIM_BENCH_STAGE_TRACE:-}" == 1 && "${method}" == glim* ]]; then
  export GLIM_LOCALIZATION_STAGE_TRACE="${dir}/stages.csv"
fi
"${launch[@]}" > "${dir}/node.log" 2>&1 &
launch_pid=$!
recorder=
finished=0
stop_run() {  # the recorder and the node
  if [[ -n "${recorder}" ]]; then
    kill -TERM "${recorder}" 2> /dev/null || true
    wait "${recorder}" 2> /dev/null || true  # it writes its files when stopped, also half-way
  fi
  kill -TERM "${launch_pid}" 2> /dev/null || true
  wait "${launch_pid}" 2> /dev/null || true
}
cleanup() {
  stop_run
  if [[ -n "${sampler}" ]]; then
    kill -TERM "${sampler}" 2> /dev/null || true
    wait "${sampler}" 2> /dev/null || true
  fi
  # A run exists (resources.json) only when it finished and every cloud of the bag arrived.
  [[ "${finished}" -eq 1 ]] || rm -f "${dir}/resources.json"
}
trap cleanup EXIT
# bash is PID 1 in the container, which ignores signals without a handler: exit so that the trap runs.
trap 'exit 130' INT TERM
for _ in $(seq 240); do
  ready && break
  kill -0 "${launch_pid}" 2> /dev/null || { tail -n 30 "${dir}/node.log" >&2; echo "FAIL: the launch exited" >&2; exit 1; }
  sleep 0.5
done
ready || { tail -n 30 "${dir}/node.log" >&2; echo "FAIL: the node did not become active" >&2; exit 1; }
node_pid="$(pgrep -f "/${exe}( |$)" | head -n 1)"
[[ -n "${node_pid}" ]] || { echo "FAIL: no ${exe} process" >&2; exit 1; }
is_node() {  # the process is the executable of the node (not the launch or a shell) and no zombie
  local cmd
  read -r cmd _ <<< "$(ps -ww -o args= -p "${node_pid}" 2> /dev/null || true)"
  [[ "${cmd}" == */"${exe}" ]]
}
if [[ "${method}" == glim* ]]; then
  is_node || { echo "FAIL: pid ${node_pid} is not ${exe}" >&2; exit 1; }
fi
echo "bench_run: ${method} run ${run}: node pid ${node_pid} active"

"${repo_root}/sim/scripts/bench_recorder.py" --pid "${node_pid}" --cloud-topic "${cloud_topic}" \
  --pose-topic "${pose_topic}" --out "${dir}" --ready-file "${dir}/.recorder_ready" \
  ${recorder_args[@]+"${recorder_args[@]}"} > "${dir}/recorder.log" 2>&1 &
recorder=$!
for _ in $(seq 60); do
  test -e "${dir}/.recorder_ready" && break
  sleep 0.5
done
test -e "${dir}/.recorder_ready" || { cat "${dir}/recorder.log" >&2; echo "FAIL: the recorder did not start" >&2; exit 1; }
sleep 2  # discovery between the recorder, the node and the player
ros2 bag play "${bag}" --clock 100 --rate 1.0 --delay 2 \
  --qos-profile-overrides-path "${repo_root}/sim/config/bench_play_qos.yaml" \
  --topics "${cloud_topic}" "${imu_topic}" > "${dir}/play.log" 2>&1
sleep 3  # the last scans
node_exited=0
kill -0 "${node_pid}" 2> /dev/null || { node_exited=1; echo "bench_run: WARNING: the node exited during the run" >&2; }
kill -TERM "${recorder}"
wait "${recorder}" || { cat "${dir}/recorder.log" >&2; echo "FAIL: the recorder" >&2; exit 1; }
recorder=
tail -n 1 "${dir}/recorder.log"
# No resources.json (no run) unless the recorder got every cloud of the bag; a node that died is recorded in it.
expected="$(python3 "${repo_root}/sim/scripts/bench_maps.py" count "${bag}" "${cloud_topic}")" \
  || { echo "FAIL: counting the clouds of the bag" >&2; exit 1; }
python3 "${repo_root}/sim/scripts/bench_maps.py" finish "${dir}" "${expected}" "${node_exited}" \
  || { echo "FAIL: the run is not complete (clouds of the bag: ${expected})" >&2; exit 1; }
if [[ "${method}" == glim* ]]; then
  # TERM to `ros2 launch` ends the launch at once and orphans the node, which is then killed with the container:
  # it would keep its GPU memory, and it would not run stop(), which writes the stage trace. Stop the node itself first.
  kill -TERM "${node_pid}" 2> /dev/null || true
  for _ in $(seq 40); do  # 20 s
    is_node || break
    sleep 0.5
  done
  if is_node; then
    kill -KILL "${node_pid}" 2> /dev/null || true
    echo "FAIL: the node did not stop within 20 s of SIGTERM" >&2
    exit 1
  fi
  stop_run
  # A node that died during the run wrote nothing; its run is kept as such (node_exited).
  if [[ -n "${GLIM_LOCALIZATION_STAGE_TRACE:-}" && "${node_exited}" -eq 0 && ! -s "${GLIM_LOCALIZATION_STAGE_TRACE}" ]]; then
    echo "FAIL: the node did not write the stage trace ${GLIM_LOCALIZATION_STAGE_TRACE}" >&2
    exit 1
  fi
fi
if [[ "${method}" == glim_gpu ]]; then
  sleep 2  # the driver frees the memory
  kill -TERM "${sampler}" 2> /dev/null || true  # it takes the `after` sample, with the node gone
  wait "${sampler}" || { cat "${dir}/gpu_samples.log" >&2; echo "FAIL: the GPU sampler" >&2; exit 1; }
  sampler=
  python3 "${repo_root}/sim/scripts/bench_gpu.py" finish "${dir}" || { echo "FAIL: no proof of a GPU run" >&2; exit 1; }
fi
finished=1
