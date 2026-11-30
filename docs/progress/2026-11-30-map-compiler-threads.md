# map_compiler: a thread option as a workaround for reproducible compiles (part of [#106](https://github.com/atinfinity/glim_localization/issues/106))

- **Change**: `map_compiler` takes `--num-threads <n>` (1 to 1000), which sets the thread count of the voxel grid and the covariance estimation (`PcdMapParams::num_threads`, also passed to `recompute_covariances`). The default is unchanged: `std::thread::hardware_concurrency()`. For a GLIM dump or a compiled map the option needs `--recompute-covariances`, like `--k-neighbors`. The compile logs the value it uses. `docs/maps.md` (options and a section on compiling the same input again), `docs/DESIGN.md` and the usage text name it.
  - Tests (`glim_localization/test/test_map_compiler.cpp`): the log names the given value and the default; bad values (0, -1, abc, 2.5, 1x, 1001, an overflowing number, an empty value, a missing value) are rejected for PCD input and with `--recompute-covariances`; the option without `--recompute-covariances` on a dump is rejected; the bounds 1 and 1000 are accepted (checked with a missing input file, so no thread is started); the same synthetic PCD, and the same dump with `--recompute-covariances`, compiled twice with one thread give equal file trees.
  - This change is part of [#106](https://github.com/atinfinity/glim_localization/issues/106) and does not close it. The option is a workaround for callers that need the same files from the same input. The default mode is unchanged, and the root fix (reproducible output with the default threads) remains in [#106](https://github.com/atinfinity/glim_localization/issues/106).
- **Measurement before the option was written** (a throwaway build with `map_compiler.cpp:89` set to 1 thread, not committed). Input: the `map.pcd` of a Gazebo recording (664083 points, 235121 after the voxel grid, 4 tiles), `--grid-size 50 --voxel-size 0.1`, no pinning, Docker arm64, 8 CPUs. Every output tree was hashed (the sha256 of the sorted per-file sha256 list).

  | Binary | Compiles | Distinct trees |
  | --- | --- | --- |
  | throwaway, 1 thread | 50 | 1 (50 of 50 identical) |
  | unchanged build (threads = hardware) | 20 | 20 (no two identical) |

  - `map_compiler` sha256: unchanged `7b0af448...9e9c`, throwaway `61cdb332...978a`.
  - Threads: the `Threads:` line of `/proc/<pid>/status`, sampled every 50 ms during one compile each: the throwaway 1 in 9 of 9 samples, the unchanged build 8 in 3 of 4 samples (1 in the other).
- **Verification** (Docker, arm64; the shipped build: `map_compiler` sha256 `85ec36b2...06b6`, `libglim_localization.so` `bf84a48b...ccc1`; `build_pcd_submaps` and `recompute_covariances` are in the library, so the library hash is part of the identity). Times are the wall clock of one compile of this build, on a host that was not quiet, so they are rough.

  | Compile (same `map.pcd`, `--grid-size 50`) | Compiles | Result | Mean time |
  | --- | --- | --- | --- |
  | `--voxel-size 0.1`, default threads | 20 | 20 different trees | 164 ms |
  | `--voxel-size 0.1`, `--num-threads 1` | 50 | 50 of 50 identical, equal to the throwaway build's tree | 321 ms |
  | no `--voxel-size`, default threads | 20 | 20 of 20 identical (tree `a596fab67462`) | 249 ms |
  | no `--voxel-size`, `--num-threads 1` | 20 | 20 of 20 identical, equal to the line above | 814 ms |
  | `--recompute-covariances` on the compiled map, default threads | 10 | 10 of 10 identical | 133 ms |
  | `--recompute-covariances` on the compiled map, `--num-threads 1` | 20 | 20 of 20 identical | 297 ms |

  - So on this scene the variation appeared only with `--voxel-size` above 0 and several threads; without the voxel grid the default threads gave 20 of 20 identical trees. The recompute lines show only that the estimation on these four tiles did not vary. A reviewer's check on this scene (not repeated here) fixed only the voxel grid to 8 threads: the compiles differed (8 of 8 distinct); fixing only `estimate_covariances` to 8 threads: 8 of 8 identical. Together with the lines without the voxel grid this points to the voxel grid, for this scene only.
  - `ctest -R MapCompiler`: 35 of 35 pass, also in a container with `--pids-limit 512`.
  - Mutations (each rebuilt; the `map_compiler` sha256 differed from `85ec36b2...` in every case, and the test binary was unchanged; the source was restored afterwards and the rebuilt binary has the shipped hash again). All mutants are in `map_compiler.cpp`:

    | Mutation | Failing tests |
    | --- | --- |
    | the value parsed into a local and not stored in `params.num_threads` | `NumThreadsIsUsedForPcdAndRecomputedCovariances`, `OneThreadCompilesTheSameInputToTheSameFiles` |
    | validation removed (`atoi`, always accepted) | `RejectsBadNumThreads` |
    | the check that a dump needs `--recompute-covariances` removed | `RejectsBadNumThreads` |
    | the upper bound raised from 1000 to 2000 | `RejectsBadNumThreads` |

    Under the first mutation, `OneThreadCompilesTheSameInputToTheSameFiles` fails because two compiles of the small synthetic cloud with the default threads differed. A reviewer saw this in 18 of 20 runs of that mutant; so the test is not guaranteed to show the difference, but did on this machine.
- **Decisions**:
  - The default stays at the hardware thread count: one scene says nothing about the compile time of large maps with one thread, and the workaround took 2.0 to 3.3 times as long on this scene (table).
  - The docs state what was measured (one scene, one machine, N of N) and say that the files "may differ" with the voxel grid and several threads. They do not call the one-thread output deterministic.
  - The regression test uses a small synthetic cloud, which is not guaranteed to show the difference (see the mutation note). The test that the number reaches the estimation calls reads the log line, which prints `params.num_threads` just before them; a change that passes another value to `recompute_covariances` or `estimate_covariances` than the logged one would not be caught (a reviewer's mutation did survive).
  - The option is rejected for a dump without `--recompute-covariances`, as `--k-neighbors` is, because nothing is computed there. The upper bound 1000 is `parse_int`'s, shared with `--k-neighbors`.
- **Open**:
  - The root fix: reproducible output with the default threads (remains in [#106](https://github.com/atinfinity/glim_localization/issues/106)). A defined point order is not tried; on its own it would leave the differences in the last bits. What inside the voxel grid makes them is not investigated.
  - Compile time with one thread on a large map.
  - The follow-up that compiles the `mapchange` maps with `--num-threads 1` is separate.
