#!/bin/bash
# Fails when a file of the glim_localization packages names a GLIM callback slot that R2 must not fire.
#
# OdometryEstimationLocalization derives from glim::OdometryEstimationIMU, whose constructor adds a
# callback that captures `this` to the static request_to_compute_covariances slot and never removes it
# (docs/DESIGN.md section 6, "R2 node: differences from the plan", "GLIM's covariance slot after an
# unload"). That is harmless only while nothing fires the slot: a source here that did would call into
# a destroyed odometry after an unload and reload of the R2 node. No build and no ROS: grep only.
# Usage: check_forbidden_slots.sh [repo_root]   (the argument is for the tests of this script)
set -euo pipefail

repo_root="${1:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}"
slot=request_to_compute_covariances
packages=(glim_localization glim_localization_ros2 glim_localization_msgs)

fail() { echo "FAIL: $*" >&2; exit 1; }

dirs=()
for package in "${packages[@]}"; do
  [[ -d "${repo_root}/${package}" ]] || fail "${repo_root}/${package} is missing: the check would scan nothing there"
  dirs+=("${repo_root}/${package}")
done

# grep exits 0 when it found a file, 1 when none, 2 or more on an error (an unreadable file, for example).
# No directory is excluded: a build/ inside a package is scanned too.
status=0
users="$(grep -rIl -e "${slot}" "${dirs[@]}")" || status=$?
case "${status}" in
  0) fail "${slot} is named in: ${users//$'\n'/ } (see docs/DESIGN.md section 6, \"R2 node: differences from the plan\", \"GLIM's covariance slot after an unload\": a GLIM extension that fires it must not be loaded with the R2 node)" ;;
  1) ;;
  *) fail "grep failed with status ${status} while scanning ${packages[*]}" ;;
esac
echo "PASS: no file of ${packages[*]} names ${slot}"
