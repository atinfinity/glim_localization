# Live parameter file with a bounded input queue ([#236](https://github.com/atinfinity/glim_localization/issues/236))

- **Change**: new `glim_localization_ros2/config/localization_live.param.yaml`, the same as `localization.param.yaml` except `max_queued_frames: 5`, for a live sensor (`params_file:=`). It is installed with the `config/` directory, so CMake needed no install line. `localization.param.yaml` gets one comment line that points at it. New `test/test_param_files.py` (pytest, `ament_add_pytest_test` through `run_test_isolated.py` like the other Python tests; `ament_cmake_pytest` added as a test dependency), and `scripts/test_colcon.sh` requires its result file like those of the gtests and launch tests. `docs/ros2.md` gets a "Bounded latency" section, the live file in the launch and parameter tables, and the `map_odom_transform_tolerance` advice now reads the delay from `pose_age` / `pose_age_max` instead of `processing_time`.
- **Decisions** (plan fixed before the implementation, [comment on #236](https://github.com/atinfinity/glim_localization/issues/236#issuecomment-7434202897)):
  - A second file, not a new default: the code default and `localization.param.yaml` stay 0, and so do the launch tests. Faster-than-real-time playback, offline evaluation and the tests let the odometry fall behind on purpose, and a bound would make their results depend on the speed of the host.
  - 5 is a starting point, not a tuned value: about 0.5 s of frames at 10 Hz, the value already given in DESIGN section 6 and the [input queue entry](2026-11-30-r2-input-queue.md) (1 drops a frame that arrives while one is in progress). Only existing numbers are cited: the node at 1x on the OS1-128 sample (77 to 81 ms of CPU per scan, latency median 42 to 44 ms, maximum 95 to 125 ms; [entry](2026-12-04-os1-128-real-signals.md)), where the queue stays far below 5, and the replay of the other OS1-128 recording (mean 93.4 ms, p99 1600 ms, maximum 2525 ms; [PROGRESS](../PROGRESS.md)), where one such frame queues about 25 frames without a bound. The bound does not shorten such a spike (the frames behind it are still about 2.5 s late); it shortens the backlog after it: at 93 ms against a 100 ms period the lag shrinks by about 7 ms per frame, so it clears in about 6 s from about 0.4 s with the bound, against about 35 s from about 2.5 s without it. No run with the bound at 5 on real data exists, and the docs say so.
  - R2 only: in R1, `glim_rosnode` owns the subscription and the queue, and GLIM is not modified. `localization_r1.param.yaml` is unchanged.
  - `map_odom_transform_tolerance` is not set in the live file: it is a JSON key (a second config directory is not worth it), and no value is measured.
  - The test compares each value with its YAML type, so an integer written where the node declares a double (10 against 10.0, which fails the start of the node) counts as a difference.
- **Out of scope**: a drop counter in `~/status`, a diagnostics level on the pose age, a run on real data with the bound at 5 (to follow with the corridor and Jetson sessions), changing the code default of `max_queued_frames`. Dropping itself stays covered by `test_r2_input_queue.py`.

## Verification

Docker (Ubuntu 24.04, ROS 2 Jazzy, arm64 image on the development Mac, shared with another session), `scripts/build_colcon.sh` on the build of the pose age branch.

- `test_param_files` through ctest: 3 of 3 cases passed (`test_same_keys`, `test_only_the_queue_bound_differs`, `test_queue_bounds`), run through `run_test_isolated.py`.
- Linters of `glim_localization_ros2` (copyright, cppcheck, cpplint, cpplint_derived, flake8, lint_cmake, pep257, uncrustify, xmllint): 9 of 9 passed.
- `test_launch_r2` (the launch file with the default `localization.param.yaml`): passed.
- The installed launch file with `params_file:=.../localization_live.param.yaml`: the node reached active and `ros2 param get` read `max_queued_frames` as the integer 5.

Mutants of `localization_live.param.yaml` (each applied, the test run, then reverted); all 7 killed:

| Mutant | Killed by |
| --- | --- |
| A second key differs (`max_init_pose_delay` 0.3) | `test_only_the_queue_bound_differs` |
| Bound 0 | `test_only_the_queue_bound_differs`, `test_queue_bounds` |
| A key removed (`max_init_pose_lead`) | `test_same_keys` |
| A key added | `test_same_keys` |
| An integer for a double (`max_init_pose_lead: 10`) | `test_only_the_queue_bound_differs` |
| Bound `true` | `test_queue_bounds` |
| Bound -5 | `test_queue_bounds` |

- **Open**: CI on amd64 and arm64 (run on the pull request). A run with the bound at 5 on real data.
