# CI parts rebalanced: the tools part ([#98](https://github.com/atinfinity/glim_localization/issues/98))

- **Change**: option 1 of [#98](https://github.com/atinfinity/glim_localization/issues/98), and the fix of the missing ccache counts.
  - [`scripts/ci.sh`](https://github.com/atinfinity/glim_localization/blob/main/scripts/ci.sh): new part `tools`. It builds the core without its ctest (`GLIM_LOC_CORE_TESTS=skip`), then runs `test_python.sh` and `test_replay_e2e.sh`, without the dependency check. `rest` keeps the core build without its ctest, `check_forbidden_slots.sh`, `build_colcon.sh`, `test_colcon.sh` and `test_interfaces.sh`. `all` runs the same steps in the same order as before.
  - [`.github/workflows/ci.yml`](https://github.com/atinfinity/glim_localization/blob/main/.github/workflows/ci.yml): both matrices are `[core-1/2, core-2/2, rest, tools]`, so a run has 8 check jobs instead of 6. The triggers, the `changes` job, the required jobs, the save condition and the publish jobs are unchanged; only `rest` writes the layer cache and saves the ccache.
  - [`scripts/tests/test_ci_parts.py`](https://github.com/atinfinity/glim_localization/blob/main/scripts/tests/test_ci_parts.py): the exact steps of `rest` and `tools`, `tools` once in each matrix, every part's steps in the order of a full run, the exact `cache-to` and `Save ccache` conditions, that `rest` (the saver they name) runs both `build_core.sh` and `build_colcon.sh`, and that the matrix has only the key `part` with no job or step `continue-on-error` and no `if` on `Run checks`.
  - [`scripts/tests/test_ci_local.py`](https://github.com/atinfinity/glim_localization/blob/main/scripts/tests/test_ci_local.py): `run_ci` (the runs of `ci.sh`) no longer inherits `CCACHE_*`, with a guard test; the environment of the `ci_local.sh` runs drops it too, as a precaution (no guard: it did not contribute, its docker is a stub). `test_python.sh` also unsets `CCACHE_DIR` for pytest, so a future test that runs `ci.sh` cannot reach the real cache.
  - `docs/build.md` and `CLAUDE.md` describe the four parts and the saver.
- **The missing ccache counts** (found by reading): the tests of `ci.sh` in `test_ci_local.py` ran a copy of it with the caller's environment. In CI that includes `CCACHE_DIR=/ws/ccache`, so each run that got as far as the statistics reset executed `ccache --zero-stats` on the real cache. `ccache --show-stats` prints only non-zero counters, so `rest`, which ran the Python tests after its builds, ended with the cache size alone. `core-1/2` runs no Python tests and kept its counts. The counts were reset, not missing from the build. The log of `tools`, which runs the Python tests after its core build, must now end with hit and miss counts (confirmed, see below).
- **Decisions**:
  - `tools` runs the full `build_core.sh`, not a list of targets. A target list needs a new setting and would skip the install and `ldd` checks, and the estimate for `tools` (about 240 s) is already below that for `rest` (about 324 s).
  - `rest` stays the saver: `tools` compiles only the core, `rest` also the colcon packages.
  - A missing binary cannot become a silent skip in `tools`: in the container `test_map_compiler_occupancy.py` fails without `map_compiler`, and `test_replay_e2e.sh` and the robustness suite fail without the replay tool. None of the steps of `tools` reads the colcon build (read, not run).
  - No third core shard in this change. It is opened as its own change only if amd64 `core-1/2` is the longest job in the runs without a C++ change.
- **Verification** (host, macOS arm64, bash 3.2; CI and the container use bash 5, which the tests were not run with here):
  - `uv run --with pytest==9.2.0 --with PyYAML==6.0.4 pytest` on `test_ci_parts.py`, `test_ci_local.py` and `test_is_docs_only.py`: 146 passed (136 before the change).
  - actionlint 1.7.12 on `ci.yml` and shellcheck on `scripts/ci.sh` (Docker images): no findings.
  - `ci.sh` itself was not run in the container for this change, so the parts are verified against stub steps only until the pull request runs.
  - Mutations, each applied alone and restored, and the tests that failed (`[both]`: the amd64 and the arm64 case):

    | Mutation | Failing tests |
    |---|---|
    | (a) `tools` removed from one matrix (each architecture tried) | `test_matrix_runs_every_shard_and_the_rest`, `test_both_architectures_run_the_same_parts`, `test_the_matrix_parts_together_run_what_all_runs` (the changed architecture) |
    | (b) `tools` removed from both matrices | `test_matrix_runs_every_shard_and_the_rest[both]`, `test_the_matrix_parts_together_run_what_all_runs[both]` |
    | (c) `test_python.sh` also in `rest` | `test_rest_skips_the_core_tests_and_runs_the_colcon_checks`, `test_the_matrix_parts_together_run_what_all_runs[both]` |
    | (d) `test_replay_e2e.sh` in neither part | `test_tools_runs_the_python_and_replay_checks`, `test_the_matrix_parts_together_run_what_all_runs[both]` |
    | (e) `tools` runs the core ctest | `test_tools_runs_the_python_and_replay_checks`, `test_the_matrix_parts_together_run_what_all_runs[both]` |
    | (f) `tools` runs `check_deps.sh` | `test_tools_runs_the_python_and_replay_checks`, `test_the_matrix_parts_together_run_what_all_runs[both]` |
    | (g) the saver moved to `tools` (both conditions, and each alone) | `test_the_saving_conditions_are_exactly_these[both]` |
    | (h) `test_python.sh` and `test_replay_e2e.sh` swapped | `test_default_part_runs_every_check_in_order`, `test_skip_deps_still_works`, `test_tools_runs_the_python_and_replay_checks`, `test_the_matrix_parts_together_run_what_all_runs[both]` |
    | `run_ci` inherits the whole environment again | `test_run_ci_never_touches_the_callers_ccache` |
    | (i) `cache-to` inverted (`matrix.part == 'rest' && '' \|\| format(...)`) | `test_the_saving_conditions_are_exactly_these[both]` |
    | (j) `Save ccache` without the push and `main` conditions | `test_the_saving_conditions_are_exactly_these[both]` |
    | (k) matrix `exclude` for `tools` (in one matrix alone, only its own case fails); `if: matrix.part != 'tools'` on `Run checks` | `test_no_part_can_be_dropped_by_the_workflow[both]` |
    | (l) job-level `continue-on-error: true` | `test_no_part_can_be_dropped_by_the_workflow` (each architecture tried; only its own case fails) |
    | (m) the `SKIPPED` message of `rest` and `tools` changed | `test_rest_skips_the_core_tests_and_runs_the_colcon_checks`, `test_tools_runs_the_python_and_replay_checks` |

  - Timing on GitHub Actions, seconds. Job time is start to end, without the queue. Wall time is the first start to the last end of the check jobs (562 s in "before 2" is much longer than its longest job because the jobs did not start together). All runs succeeded. The two branches of a pair were dispatched together.
    - C++ change: a probe commit (a constant in `odometry_estimation_localization.hpp` and in `localization_node.cpp`) on both sides. Before = fa0106e, after = 645f34f, both on `main` 673f1d9 (the temporary branches are deleted); after is the first version of this branch. No pair was void: all runs succeeded and the `core-1/2` misses were 13 of 57 in each. So the probe counts. Before the pull request the branch was rebased (new core test and the #101 scripts from `main`) and got review fixes in the tests, `scripts/test_python.sh`, a comment in `scripts/build_core.sh` and this entry (`ci.sh` and `ci.yml` are unchanged); the Python tests of the after runs were 449, before 442.

    | Run | Actions run | amd64 `core-1/2` / `core-2/2` / `rest` / `tools` | arm64, same order | Longest job | Wall time |
    |---|---|---|---|---|---|
    | before 1 | [46415142297](https://github.com/atinfinity/glim_localization/actions/runs/46415142297) | 259 / 271 / 325 / - | 227 / 200 / 398 / - | 398 | 401 |
    | before 2 | [46416335775](https://github.com/atinfinity/glim_localization/actions/runs/46416335775) | 275 / 245 / 411 / - | 239 / 205 / 440 / - | 440 | 562 |
    | before 3 | [46418376020](https://github.com/atinfinity/glim_localization/actions/runs/46418376020) | 276 / 291 / 315 / - | 231 / 215 / 398 / - | 398 | 400 |
    | after 1 | [46415152782](https://github.com/atinfinity/glim_localization/actions/runs/46415152782) | 324 / 294 / 238 / 176 | 243 / 210 / 325 / 228 | 325 | 327 |
    | after 2 | [46416341038](https://github.com/atinfinity/glim_localization/actions/runs/46416341038) | 358 / 242 / 281 / 230 | 227 / 195 / 293 / 234 | 358 | 359 |
    | after 3 | [46418381049](https://github.com/atinfinity/glim_localization/actions/runs/46418381049) | 274 / 258 / 311 / 214 | 241 / 192 / 313 / 230 | 313 | 316 |

    - No C++ change: before = `main` (3960c65), after = this branch at 5180248, which differs from the final branch in docs, a test file, two lines of `scripts/test_python.sh` and the two host-side scripts of [#101](https://github.com/atinfinity/glim_localization/pull/101) that came with the rebase. The design planned the pull request run and a rerun for "after" and `main` for "before"; instead both were `workflow_dispatch` runs on temporary branches.

    | Run | Actions run | amd64 `core-1/2` / `core-2/2` / `rest` / `tools` | arm64, same order | Longest job | Wall time |
    |---|---|---|---|---|---|
    | before 1 | [46419512310](https://github.com/atinfinity/glim_localization/actions/runs/46419512310) | 193 / 223 / 189 / - | 149 / 126 / 223 / - | 223 | 225 |
    | before 2 | [46420174931](https://github.com/atinfinity/glim_localization/actions/runs/46420174931) | 208 / 223 / 224 / - | 149 / 132 / 233 / - | 233 | 235 |
    | after 1 | [46419517157](https://github.com/atinfinity/glim_localization/actions/runs/46419517157) | 226 / 227 / 130 / 161 | 148 / 129 / 123 / 155 | 227 | 227 |
    | after 2 | [46420179897](https://github.com/atinfinity/glim_localization/actions/runs/46420179897) | 204 / 199 / 123 / 122 | 154 / 135 / 114 / 151 | 204 | 204 |

    - The C++ phase times below are from the timestamps in the arm64 job logs of run 3 (the `PASS` lines; the core build starts at the `SKIPPED: dependency check` line; after: 141846984218 and 141846984065; before: 141846917845, one job).

    | arm64 phase (s), C++ change | before `rest` | after `rest` | after `tools` |
    |---|---|---|---|
    | Core build, no ctest | 87 | 85 | 89 |
    | colcon build | 111 | 118 | - |
    | colcon test | 58 | 60 | - |
    | Interfaces | 3 | 3 | - |
    | Python tests | 59 | - | 61 |
    | Replay robustness and e2e | 35 | - | 35 |

  - Criteria and result:
    - Original criterion, fixed before any measurement: in the C++ case the smaller "before" longest job minus the larger "after" longest job is at least 60 s. After two pairs: 398 - 358 = 40 s, **not met**.
    - If the ranges are closer than that but the means differ by 60 s, a third pair is run before deciding. The means did differ, so a third pair was run. **The rule for the third pair was set after two pairs were seen, before the third was dispatched**: (A) sum of the three "before" longest jobs minus sum of the three "after" ones at least 180 s; (B) the smallest "before" longest job is longer than the largest "after" longest job.
    - (A) 398 + 440 + 398 = 1236, 325 + 358 + 313 = 996, 1236 - 996 = 240 >= 180, met (mean gain 80 s). (B) 398 > 358, met.
    - So the split is **met by the third-pair rule, original two-run criterion not met (40 s)**, and is kept.
    - Per architecture, longest job in s (recorded, not a gate):

    | | before 1 | before 2 | before 3 | after 1 | after 2 | after 3 |
    |---|---|---|---|---|---|---|
    | amd64 | 325 | 411 | 315 | 324 | 358 | 311 |
    | arm64 | 398 | 440 | 398 | 325 | 293 | 313 |

    - The amd64 limit is the unchanged `core-1/2` in after runs 1 and 2 and `rest` in after run 3, the arm64 limit is still `rest` in all three after runs. So the measured gain is capped by a job this branch does not change. No conclusion is drawn from this.
    - No C++ change (no gate): longest 223, 233 before and 227, 204 after.
    - ccache counts: confirmed. The `tools` log of the after runs (arm64 run 3, job 141846984065) ends with 44 hits and 13 misses of 57, after its Python tests.
- **Open**:
  - The third core shard is not opened. The condition, fixed before measuring, was that amd64 `core-1/2` is the longest job in the runs without a C++ change. It is in after run 2 (204 s) and not in after run 1 (226 s; `core-2/2` 227 s), so the condition is not met in every run. The amd64 core jobs are the longest in both after runs, so it can be revisited with its own criterion.
  - Options 3 and 4 of [#98](https://github.com/atinfinity/glim_localization/issues/98) (the ccache between pushes to one pull request, parallel colcon tests) are not part of this change.
