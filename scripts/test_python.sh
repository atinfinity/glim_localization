#!/bin/bash
# Run the Python tests of the tooling scripts (inside the container).
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
: "${GLIM_LOC_PYTHON:?GLIM_LOC_PYTHON is not set (run inside the dev container)}"

export PYTHONDONTWRITEBYTECODE=1
# The ROS environment puts incompatible packages on PYTHONPATH. CI sets CCACHE_DIR, and a test that ran
# ci.sh with it would reset the statistics of the real cache
# (docs/progress/2026-11-30-ci-rebalance.md).
cd "${repo_root}"
env -u PYTHONPATH -u CCACHE_DIR "${GLIM_LOC_PYTHON}" -m pytest -q -p no:cacheprovider scripts/tests
echo "PASS: python tests"
