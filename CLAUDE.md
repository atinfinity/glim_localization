# CLAUDE.md — glim_localization

A LiDAR-IMU localization package for prebuilt 3D maps that uses GLIM as a library.
Design is in `docs/DESIGN.md`, the implementation plan in `docs/IMPLEMENTATION_PLAN.md`, history in `docs/PROGRESS.md` (frozen) and `docs/progress/` (one file per entry). **Read only the sections relevant to the current task.**

## Rules

- Do not modify GLIM itself (glim / gtsam_points / glim_ros2). If a fix is needed, put it in `third_party/patches/` and write the reason in a progress entry (`docs/progress/`).
- Put this line at the top of every file derived from GLIM (if the base commit changes, update it here and in DESIGN too):
  `// Derived from koide3/glim <path> at commit 1a197c999e4865f5cab7c9cd25474128413ebbca (MIT License, Copyright (c) 2024 koide3)`
  A file derived from gtsam_points uses this line instead (the source file's copyright and the repository's; if the pinned commit changes, see "Derived code" in `docs/DEPENDENCIES.md`):
  `// Derived from koide3/gtsam_points <path> at commit 9d32e7dbecf6015560d84b4901d6b0a6f483ec46 (MIT License, Copyright (c) 2021 Kenji Koide; repository LICENSE: Copyright (c) 2024 koide3)`
- The core (`glim_localization/`) is ROS-independent. Keep ROS dependencies inside `glim_localization_ros2/`.
- The GPU build is off by default (`BUILD_WITH_CUDA=OFF`).
- Do not commit bags or maps. Tests use synthetic data.
- Keep commits small and in English, using Conventional Commits with the area as scope (for example `feat(odometry): ...`, `fix(map): ...`, `docs: ...`, `ci: ...`). Do not force push.
- Never end a commit message with an issue footer such as `Refs #5`: release-please 17.10.3 and older turns it into "closes #5" and the release PR then closes the issue; the workflow now runs 17.12.0, which writes "refs", and the rule stays as a guard. Write `Part of #N` instead, or mention the issue in a sentence or the PR body; `Closes #N` only when the commit finishes the issue.
- In a PR body or commit message, never put a closing keyword (close/closes/closed, fix/fixes/fixed, resolve/resolves/resolved) right before an issue number in a sentence, even to describe the past ("this closed #3"): GitHub closes that issue on merge. Start a line with `Closes #N` only when the PR finishes it, and write `Part of #N` otherwise. The `Issue references` check fails on it.
- Record verification results and design decisions as a new file `docs/progress/YYYY-MM-DD-<slug>.md` (see `docs/progress/README.md`). Do not append to `docs/PROGRESS.md`; it is frozen, and parallel appends conflict.

## Build

Build in Docker with Ubuntu 24.04 + ROS 2 Jazzy (headless, no GUI).

```bash
docker compose -f docker/compose.yaml build
scripts/docker_run.sh scripts/ci.sh  # build, tests, dependency checks
scripts/ci_local.sh [--force]        # optional, host side. Reuses a pass for the same tree and image; skips docs-only changes
```

CI is GitHub Actions: on every non-draft PR and on a push to main that changes code (docs-only pushes are ignored), the jobs `checks` (amd64) and `checks-arm64` run `scripts/ci.sh --part` as parallel parts (`core-1/2`, `core-2/2`, `rest`, `tools`), and the required checks `build-and-test` and `build-and-test-arm64` pass only when every part of their architecture passed. Running `scripts/ci_local.sh` before a PR is optional, not required.

Offline replay (inside the container; design in section 6.5 of `docs/DESIGN.md`):

```bash
scripts/docker_run.sh scripts/test_replay_e2e.sh   # replay and evaluation on synthetic data
# real bag: convert, replay, evaluate (call Python as env -u PYTHONPATH $GLIM_LOC_PYTHON)
env -u PYTHONPATH $GLIM_LOC_PYTHON scripts/bag_to_replay.py <bag_dir> --out <dataset>
/ws/build/core/tools/glim_localization_replay --data <dataset> --config <config> --map <map> --out <out> --init-pose x y z qx qy qz qw
env -u PYTHONPATH $GLIM_LOC_PYTHON scripts/evaluate.py --est <out>/traj_localization.txt --gt <dataset>/traj_gt.txt --frames <out>/frames.csv --out <out>
```
