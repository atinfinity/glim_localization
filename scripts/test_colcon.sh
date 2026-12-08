#!/bin/bash
# Run the tests of the ROS packages with colcon (inside the container, after build_colcon.sh).
# The core tests run once, in build_core.sh; the core is not tested here.
# Headless: no display. The gtests run in process; the launch tests run glim_rosbag (R1) and glim_localization_node
# with ros2 bag play (R2) over synthetic bags.
set -euo pipefail

base=/ws/build/colcon
core_build=/ws/build/core
fixture=/ws/out/r1_fixture
: "${GLIM_LOC_PYTHON:?GLIM_LOC_PYTHON is not set (run inside the dev container)}"
export PYTHONDONTWRITEBYTECODE=1

[[ -f "${base}/install/setup.bash" ]] || { echo "FAIL: ${base}/install/setup.bash not found (run build_colcon.sh)" >&2; exit 1; }
# ROS setup scripts reference unset variables.
set +u
# shellcheck disable=SC1091
source "${base}/install/setup.bash"
set -u

# Same base paths as build_colcon.sh, so colcon finds the build directories.
repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
paths=(--base-paths "${repo_root}" --build-base "${base}/build" --install-base "${base}/install")

# Fixture for the R1 launch test: the synthetic map and replay dataset (12 s), and the same data as a bag.
# Two /initialpose messages are in the bag: the first frame (offset 0.3 m, -0.2 m, 0.1 m and 3 deg) and exact ground truth at 5 s.
# /wheel_odom carries the ground-truth twist of the IMU frame at each frame stamp (test_r1_extension feeds it to the odometry).
generator="${core_build}/test/synthetic_replay_dataset"
[[ -x "${generator}" ]] || { echo "FAIL: ${generator} not built (run build_core.sh first)" >&2; exit 1; }
rm -rf "${fixture}"
mkdir -p "${fixture}"
"${generator}" "${fixture}/input" 12
env -u PYTHONPATH "${GLIM_LOC_PYTHON}" "${repo_root}/scripts/replay_to_bag.py" "${fixture}/input/data" --out "${fixture}/bag" \
  --initial-pose "0:0.3,-0.2,0.1,3" --initial-pose "5" --wheel-odom
export GLIM_R1_BAG="${fixture}/bag" GLIM_R1_DATA="${fixture}/input/data" GLIM_R1_MAP="${fixture}/input/map"
# Fixture for the R2 IMU gap launch test: the same data with no IMU sample for 0.3 s from 6.0 s (GAP_START_S and
# GAP_S in test_r2_imu_gap.py) and no /initialpose (the test sets the pose through ~/initialize).
env -u PYTHONPATH "${GLIM_LOC_PYTHON}" "${repo_root}/scripts/replay_to_bag.py" "${fixture}/input/data" --out "${fixture}/gap_bag" \
  --drop-imu "6.0:0.3"
export GLIM_R2_GAP_BAG="${fixture}/gap_bag"
# Fixture for the R2 pose age launch test: the same data with the log times 1e9 s after the header stamps (the clock of
# a bag played with --clock is the log time) and no /initialpose. Its stamps start at 0, so the other direction (the
# clock 1e9 s behind the stamps) is made by the test with a time offset of the node.
env -u PYTHONPATH "${GLIM_LOC_PYTHON}" "${repo_root}/scripts/replay_to_bag.py" "${fixture}/input/data" --out "${fixture}/age_bag" \
  --log-time-offset 1000000000
export GLIM_R2_AGE_BAG="${fixture}/age_bag"

pkg_build="${base}/build/glim_localization_ros2"
# Every gtest that must run. Add the name of a new test here.
expected=(test_message_constants test_localization_publisher test_imu_rate_odometry test_estimate_bridge test_map_publisher test_local_map_publisher test_local_map_measure test_gyro_buffer test_imu_scale test_init_pose_delay test_init_pose_lead test_wheel_odom_input test_relocalize_report test_receive_times test_input_report test_points_qos_watch test_missing_cloud_watch test_stage_trace test_preprocess_probe)
# Every launch test that must run (the file name without .py). Add the name of a new test here.
expected_launch=(test_r1_extension test_r1_initialpose_lead test_r2_node test_r2_imu_gap test_r2_wheel_odom test_r2_time_offset test_r2_pose_age_offset test_r2_input_queue test_r2_relocalize_ignored test_r2_input_report test_r2_single_instance test_r2_points_qos_warning test_r2_tf_consumer test_r2_ekf test_r2_costmap test_r2_odometry_imu test_r1_odometry_imu_live test_launch_r1 test_launch_r1_live test_launch_r2 test_launch_r2_local_map test_launch_r2_component test_launch_r2_component_mt)
# Every pytest test that must run (ament_add_pytest_test). Add the name of a new test here.
expected_pytest=(test_param_files)
# Every ament linter test that must run (ament_lint_auto, see CONTRIBUTING.md), per package. cpplint_derived
# is the cpplint run on the file derived from glim_ros2 (glim_localization_ros2/CMakeLists.txt). The
# messages package has no C++ or Python sources, so only the linters of its CMake and XML files are
# expected there (its copyright test also runs, but checks no file: ament_copyright skips .msg files).
lint_packages=(glim_localization_ros2 glim_localization_msgs)
expected_lint_glim_localization_ros2=(copyright cppcheck cpplint cpplint_derived flake8 lint_cmake pep257 uncrustify xmllint)
expected_lint_glim_localization_msgs=(lint_cmake xmllint)

# A build with BUILD_TESTING off registers no tests, and old results must not count.
for pkg in "${lint_packages[@]}"; do
  cache="${base}/build/${pkg}/CMakeCache.txt"
  grep -q '^BUILD_TESTING:BOOL=ON$' "${cache}" || { echo "FAIL: BUILD_TESTING is not ON in ${cache} (run build_colcon.sh)" >&2; exit 1; }
  rm -rf "${base}/build/${pkg}/test_results" "${base}/build/${pkg}/Testing"
done

# Keep DDS discovery on this host, so that tests in other containers on one network do not meet.
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
# The tests run in parallel (CTEST_JOBS, default: the CPU count). Each test that uses ROS reserves its own
# ROS_DOMAIN_ID through run_test_isolated.py (see glim_localization_ros2/CMakeLists.txt), which keeps a
# ROS_DOMAIN_ID that is already set, so it must not be set here.
unset ROS_DOMAIN_ID
jobs="${CTEST_JOBS:-$(nproc)}"
# Every test of glim_localization_ros2 that is not a linter must run through run_test_isolated.py, except the gtests
# that use no ROS graph (listed here). A new ROS test registered without the runner would share domain 0 with the
# others under ctest -j.
no_ros_tests=(test_gyro_buffer test_imu_scale test_init_pose_delay test_init_pose_lead test_wheel_odom_input test_relocalize_report test_receive_times test_points_qos_watch test_missing_cloud_watch)
ctest --test-dir "${pkg_build}" --show-only=json-v1 | python3 -c '
import json, sys
no_ros = set(sys.argv[1:])
bad = []
serial = {  # bounds that depend on frames being processed in time, which ctest -j breaks (see the CMakeLists)
    "test_test_r1_odometry_imu_live.py", "test_test_r2_odometry_imu.py", "test_test_r2_tf_consumer.py"}
for test in json.load(sys.stdin)["tests"]:
    props = {p["name"]: p["value"] for p in test.get("properties", [])}
    if test["name"] in serial and props.get("RUN_SERIAL") is True:
        serial.discard(test["name"])
    if "linter" in props.get("LABELS", []) or test["name"] in no_ros:
        continue
    if not any(arg.endswith("/run_test_isolated.py") for arg in test.get("command", [])):
        bad.append(test["name"])
if bad:
    sys.exit("FAIL: not run through run_test_isolated.py (no ROS_DOMAIN_ID of their own): " + " ".join(bad))
if serial:
    sys.exit("FAIL: not registered with RUN_SERIAL: " + " ".join(sorted(serial)))
' "${no_ros_tests[@]}"
echo "ok: every ROS test of glim_localization_ros2 runs through run_test_isolated.py, the timing-bound tests alone"
# ament_cppcheck skips cppcheck 2.x (Jazzy: 2.13) for its run time unless this is set; it takes seconds here.
export AMENT_CPPCHECK_ALLOW_SLOW_VERSIONS=1

# The linters fail the run on any finding, as the other tests do (--return-code-on-test-failure).
colcon --log-base "${base}/log" test "${paths[@]}" --packages-select "${lint_packages[@]}" --return-code-on-test-failure \
  --event-handlers console_direct+ --ctest-args -j"${jobs}"
colcon test-result --test-result-base "${base}/build" --verbose

# Each expected gtest must have written a result file in this run, with at least one test case.
for name in "${expected[@]}"; do
  xml="${pkg_build}/test_results/glim_localization_ros2/${name}.gtest.xml"
  [[ -f "${xml}" ]] || { echo "FAIL: no result file for ${name} (${xml})" >&2; exit 1; }
  count="$(sed -n 's/.*<testsuites[^>]* tests="\([0-9]*\)".*/\1/p' "${xml}" | head -n 1)"
  [[ -n "${count}" && "${count}" -ge 1 ]] || { echo "FAIL: ${name} ran no test cases" >&2; exit 1; }
  echo "ok: ${name} ran ${count} test cases"
done

# Each launch test writes an xunit file; it must have run in this run, with at least one test case.
for name in "${expected_launch[@]}"; do
  xml="${pkg_build}/test_results/glim_localization_ros2/test_${name}.py.xunit.xml"
  [[ -f "${xml}" ]] || { echo "FAIL: no result file for the launch test ${name} (${xml})" >&2; exit 1; }
  count="$(sed -n 's/.*<testsuite [^>]*tests="\([0-9]*\)".*/\1/p' "${xml}" | head -n 1)"
  [[ -n "${count}" && "${count}" -ge 1 ]] || { echo "FAIL: the launch test ${name} ran no test cases" >&2; exit 1; }
  echo "ok: ${name} ran ${count} test cases"
done

# Each pytest test writes an xunit file; it must have run in this run, with at least one test case.
for name in "${expected_pytest[@]}"; do
  xml="${pkg_build}/test_results/glim_localization_ros2/${name}.xunit.xml"
  [[ -f "${xml}" ]] || { echo "FAIL: no result file for the pytest test ${name} (${xml})" >&2; exit 1; }
  count="$(sed -n 's/.*<testsuite [^>]*tests="\([0-9]*\)".*/\1/p' "${xml}" | head -n 1)"
  [[ -n "${count}" && "${count}" -ge 1 ]] || { echo "FAIL: the pytest test ${name} ran no test cases" >&2; exit 1; }
  echo "ok: ${name} ran ${count} test cases"
done

# Each expected linter must have written a result file in this run, with at least one test case and no
# failure (colcon already fails on one; this also catches a linter that silently stopped running).
for pkg in "${lint_packages[@]}"; do
  names_var="expected_lint_${pkg}[@]"
  for name in "${!names_var}"; do
    xml="${base}/build/${pkg}/test_results/${pkg}/${name}.xunit.xml"
    [[ -f "${xml}" ]] || { echo "FAIL: no result file for the linter ${name} of ${pkg} (${xml})" >&2; exit 1; }
    # The ament linters write the attributes of <testsuite> on separate lines.
    suite="$(tr '\n' ' ' < "${xml}" | sed -n 's/.*\(<testsuite[[:space:]][^>]*>\).*/\1/p')"
    count="$(sed -n 's/.*[[:space:]]tests="\([0-9]*\)".*/\1/p' <<<"${suite}")"
    failures="$(sed -n 's/.*[[:space:]]failures="\([0-9]*\)".*/\1/p' <<<"${suite}")"
    [[ -n "${count}" && "${count}" -ge 1 ]] || { echo "FAIL: the linter ${name} of ${pkg} checked nothing" >&2; exit 1; }
    [[ "${failures}" == 0 ]] || { echo "FAIL: the linter ${name} of ${pkg} has ${failures:-unknown} failures" >&2; exit 1; }
    echo "ok: ${pkg} ${name} passed ${count} test cases"
  done
done

echo "PASS: colcon test"
