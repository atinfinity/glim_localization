# Benchmark option: wrong initial poses ([#145](https://github.com/atinfinity/glim_localization/issues/145))

- **Change**: `SIM_BENCH_INIT_OFFSETS` of `scripts/sim_benchmark.sh`, `--init-offset` of `bench_run.sh`, `ros_config.py` and `bench_params.py`, `compare_methods.py --offsets`, and `sim/scripts/bench_init.py` (the cases, the moved pose, the record and the refusals). Tooling only; no run was made.
- **Decisions**, all before any run:
  - **Cases**, with the names and values of the `offsets` suite: `exact` (control), `x_0p5`, `x_2`, `y_1`, `yaw_30`, `cross_x0p5_yaw10`. 0.5 m, and 0.5 m with 10 deg, are errors of a pose set by hand. `x_2` is the last x offset that glim_localization passes in the offline evaluation, `y_1` and `yaw_30` are the first y and yaw that it does not pass there: the set was chosen with the offline results of glim_localization known and none of the NDT known, so it holds cases on both sides of its boundary. z and roll are left out (the motion is planar).
  - **Same pose, nothing tuned**: one function for all methods, read back and checked. Initial search as shipped: glim_localization has a yaw search, off (`init_yaw_search`); the default parameter file of lidar_localization_ros2 has none (it can only request a reinitialization). There is no "ndt" method; the two lidarloc rows are the NDT.
  - **Outcome and limits** of a run are those of `docs/benchmark.md` ("Wrong initial poses"): 0.1 m, 1 deg and 25 s of the scenario evaluation, 1.0 s and 90 % of `compare_methods.py`. Judged from the first scan, to the end of the bag, so a late loss counts. A settle time after 25 s is `wrong` and is in the JSON.
  - **Rejected**: a majority vote over the 3 runs (the counts are shown), a wider limit for NDT, and a different pose per method.
- **Prediction** (written before any run; "weak" = low confidence):

| Case | glim_localization | glim_localization (GPU) | NDT, with and without IMU |
| --- | --- | --- | --- |
| `exact` | recovered, settled below 1 s | the same | recovered (first pose up to 1 s late) |
| `x_0p5` | recovered below 3 s | the same | recovered |
| `cross_x0p5_yaw10` | recovered below 3 s | the same | recovered (weak) |
| `x_2` | recovered below 3 s | recovered (weak) | not recovered |
| `y_1` | wrong, about 2.5 m off in y | wrong (weak) | not recovered (weak) |
| `yaw_30` | recovered between 3 s and 25 s | the same (weak) | not recovered |

- **Acceptance** (fixed before any run): the session is valid by "Session validity" with `exact` as the control and has all six cases; every run has the checked initial pose and an outcome, 3 runs per cell unless not started for load (then n is shown); the shifted control is ok; no limit is changed afterwards. Every result is published, also where a prediction fails. No method has to recover.
- **Verification**: macOS, Python 3.11, no simulator: `scripts/tests/test_bench_init.py` (38 tests), with the existing tests of the benchmark scripts. All Python tests in Docker (arm64): 1389 passed, 1 skipped; 3 errors in `test_map_compiler_occupancy.py`, which needs the built `map_compiler` (no core build in that container; no C++ changed). Without the option 32 files written by `ros_config.py` and `bench_params.py` are byte-identical to those of 9198da5, and the pinned calls of `sim_benchmark.sh` are unchanged. 12 mutants of the changed decisions, 11 killed at first, the last one (the case name in `init_ref.json`) after one more assertion. Review fixes (macOS host only, no Docker run): the last bad pose and the bad poses after 25 s of a run, report only, and a test that a shifted control that is not `wrong` fails with exit 1; 5 more mutants of these changes killed. A second review found that a `wrong` run without a bad pose (a first pose later than 25 s) stopped the table with a traceback; fixed, with a test. `test_bench_init.py` is now 46 tests, 339 passed with `test_bench_maps.py` and `test_compare_methods.py`.
- **Open**: the session itself, on the benchmark host after [#147](https://github.com/atinfinity/glim_localization/issues/147); results and "Not covered yet" follow there. Not tested: the option with the real nodes. Fast rotation and the corridor of [#145](https://github.com/atinfinity/glim_localization/issues/145) are not part of this.
