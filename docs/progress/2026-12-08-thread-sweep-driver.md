# A driver for the thread count sweep ([#273](https://github.com/atinfinity/glim_localization/issues/273), item 1)

- **Change**: `scripts/thread_sweep.py` (new) runs one cell of the item 1 rule inside the container. A cell is one dataset, one backend and one load. `report` prints the verdict.
  - **Arms**: one key per arm, the rest as shipped.
    - `S` and `S2`: the shipped config, twice. `S2` measures the noise.
    - `O4` and `O8`: `num_threads` of `config_odometry_localization_<backend>.json` set to 4 and 8.
    - `P4` and `P8`: `num_threads` of `config_preprocess.json` set to 4 and 8, CPU only.
    - Each arm gets its own copy of the whole config tree, so `gpu/config.json` still finds `../`. Exactly one key `"num_threads"` must be in each named file. `init_yaw_search_num_threads` is left alone.
  - **Order**: each round runs every arm once. The arm that starts moves by one per round. `--print` shows the plan.
  - **Quiet cells**: a run starts only below the 1 minute load limit (1.0), waiting up to 300 s. A run that cannot start is tried once more at the end of the cell, and is then recorded as not run.
  - **Loaded cells**: one busy loop per CPU (`sh -c 'while :; do :; done'`) starts 5 s before the replay and is killed after it. The loops alive at the end are recorded.
  - **Each run** (`<root>/<cell>/r<round>_<arm>`, never overwritten) records:
    - the replay output, and `eval.json` from `scripts/evaluate.py`;
    - `run.json`: the loads before and after, the exit codes, the effective backend and thread count from `replay_args.json`, and the median and p95 of `t_odometry_ms` and `t_preprocess_ms` over the `estimated` rows, without the first.
  - **Lines of `report`**:
    - noise: R(S2) must be between 0.97 and 1.03, or the cell is "not resolved";
    - gain: median R at most 0.95, and faster than S in at least 4 rounds;
    - regression: median R or p95 R above 1.05, or a failed replay or evaluation.
  - **Void**: a run is void when the loops did not survive, or when the backend or the odometry thread count of `replay_args.json` does not match the arm.
- **Decisions**:
  - A Python driver, not a shell host driver like `local_map_measure.sh`. One container runs a whole cell. The foreign container check (`bench_foreign`) is done on the host before and after each cell, not around each run. A cell is short (about 200 replays in all), and a foreign container during a cell still voids that cell under the rule.
  - `stress-ng` is not in the image, so the load comes from coreutils busy loops.
  - The rule names one key per arm, so a candidate can be named for each key.
- **Verification** (Docker, amd64): `scripts/tests/test_thread_sweep.py` uses a fake replay whose times scale with the configured threads. It tests:
  - the config copy: one key changed, the tree kept, refusals;
  - the shipped config holds each key once;
  - the rotation, the 30 runs of a quiet CPU cell and their records, and the gain verdict;
  - no overwrite;
  - the GPU arms;
  - the busy loops;
  - the load retry;
  - a failing replay counting as a regression;
  - the noise band;
  - a mismatched thread count and dead loops voiding a run;
  - a p95 regression.

  12 tests pass.
- **Open**: the runs of item 1 on this host, under the rule posted on #273 before them.
