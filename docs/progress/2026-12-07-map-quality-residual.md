# Map quality residual without the Jacobians ([#270](https://github.com/atinfinity/glim_localization/issues/270))

- **Change**: the CPU module computes the per-frame map residual with `calc_delta()`, `update_correspondences()` and `evaluate()` without Hessians, instead of `linearize()` followed by `error()`. The loop is `map_residual_sums` in `map_factor_builder.cpp`, and a unit test compares it with the old path. The inlier ratio, the states and the GPU module are not touched.
  - **Why the values are identical.** At the pinned gtsam_points 1.2.2:
    - `error()` is `evaluate(calc_delta(values))`, and makes no correspondence update of its own.
    - `linearize()` calls `update_correspondences()` and then `evaluate()` with the Hessian outputs.
    - The VGICP `evaluate` updates the correspondences itself only when the factor has none (`correspondences.size()` differs from the source size). A pose change alone does not trigger it.
    - The old code therefore read `error()` on the correspondences that `linearize()` had just left. The new code makes the same two calls with the same `delta`, and skips only the evaluation that fills the Jacobians and the `HessianFactor`. That evaluation writes only its outputs, so the later `evaluate()` reads the same state.
  - The calls go through the public `IntegratedMatchingCostFactor` interface. The VGICP overrides are private. If a library bump hides these methods, the build fails. If a bump makes `error()` update the correspondences, the code stays correct.
- **Decisions**:
  - **Rejected: reuse the smoother's linearization.** The map factors in the smoother are linearized elsewhere, at every level and behind `CachedFactor`. Reading their error would change what the residual means (finest level, estimate pose).
  - **Rejected: evaluate only every N-th frame.** The other frames would show a stale residual in `frames.csv`, the status message and the offline scripts.
  - **Rejected during the work: "drop `linearize()`, keep `error()`".** On the fresh factors built here every frame, this gives the same values, because the first `evaluate()` updates the correspondences itself. It was dropped because it relies on that internal check. The replacement calls `update_correspondences()` explicitly, as `linearize()` does. The unit test cannot tell the two apart on fresh factors.
  - The residual feeds status, `frames.csv`, the ROS message and the offline scripts. The states read only the inlier ratio, so no state can change.
- **Verification** (profile: [comment](https://github.com/atinfinity/glim_localization/issues/270#issuecomment-7473114408)): Docker, arm64, on a shared Mac, one container run at a time. Base `9315d80`, candidate `53534f9`. All numbers are from the issue comments.
  - **Profile** (base with a local timer patch, shipped CPU config, one run per data set; `t_odometry_ms` of the rows with `result=estimated`, first frame left out). The patch put `std::chrono` around the parts of `OdometryEstimationLocalizationCPU::evaluate_map_quality` and printed one line per frame to stderr, joined to `frames.csv` by stamp. It is not committed.

    | Part | Synthetic median ms | p95 ms | Share | OS1-128 median ms | p95 ms | Share |
    |---|---|---|---|---|---|---|
    | `t_odometry_ms` | 7.06 | 8.70 | 100 % | 33.89 | 37.60 | 100 % |
    | `map_inlier_ratio` | 0.152 | 0.169 | 2.1 % | 2.646 | 3.271 | 7.8 % |
    | `linearize()` in the loop | 1.392 | 1.564 | 19.7 % | 6.828 | 8.305 | 20.1 % |
    | `error()` and `num_inliers()` | 0.073 | 0.083 | 1.0 % | 0.289 | 0.313 | 0.9 % |
    | `evaluate_map_quality` in total | 1.621 | 1.829 | 23.0 % | 9.966 | 11.148 | 29.4 % |

    The synthetic replay is `run1` of `scripts/test_replay_e2e.sh` (120 frames); the OS1-128 replay is the held-out replay of `scripts/smoke_os1_128.sh` (301 frames). The factor build is under 0.01 ms; the conditioning and the covariance record are off in the shipped config. The stop line set beforehand was "`linearize()` under 10 % of the median frame on both data sets". It is about 20 % on both, so it was not hit.
  - **Rule**: written before any run of the changed code, in [this issue comment](https://github.com/atinfinity/glim_localization/issues/270#issuecomment-7473114747). It has three identity criteria (I1 synthetic at one thread, I2 synthetic at the shipped threads, I3 OS1-128 with the same map cache) and a gain criterion (G <= 0.95 on both data sets, a faster candidate in at least 4 of 5 synthetic and 3 of 3 OS1-128 pairs, p95 ratio <= 1.05). No line moved after a run.
  - **Set 1** ([comment](https://github.com/atinfinity/glim_localization/issues/270#issuecomment-7473500421)). No run was void; the 1-minute load never exceeded 3.39.
    - Synthetic, judged:

      | Criterion | Value | Result |
      |---|---|---|
      | I1 control, base against base | byte-identical | strict I1 applies |
      | I1, trajectory and all non-time columns | identical | PASS |
      | I2, 10 CPU runs of the script | passes; key columns equal | PASS |
      | G (<= 0.95) | 0.9476 | PASS, by 0.0024 |
      | Pairs with a faster candidate (>= 4 of 5) | 5 of 5 | PASS |
      | p95 ratio (<= 1.05) | 0.9843 | PASS |

    - OS1-128, reported and not judged: I3 control equal; `RESULT: PASS` and `state` equal in 3 pairs; G 0.9346; 3 of 3 faster; p95 ratio 0.9154.

    > [!WARNING]
    > **Deviation.** I3 requires the same map cache, and that did not hold. The cache key of `scripts/smoke_os1_128.sh` includes the binaries, so each binary rebuilt the prefix map for itself. The two caches differ: 1415 files against 1404, with different content hashes. The change does not touch map building, so the difference comes from the map build. All base runs read one map and all candidate runs the other. The set is not void (neither listed cause applies) and nothing was discarded; it is posted in full and not counted.
  - **Set 2** ([comment](https://github.com/atinfinity/glim_localization/issues/270#issuecomment-7473551467)), announced before it ran, and the only OS1-128 set that is judged. It could only turn a PASS into a FAIL. There would be no third set.
    - One map: the cache that base built. The candidate read a `cp -a` copy, with `map_full` and `map_prefix` re-sealed under the candidate key (`scripts/smoke_map_cache.py seal`), so the unedited script reuses it.
    - Every file except `cache_entry.json` has the same SHA-256 in both caches (832 files in `map_full`, 579 in `map_prefix`), and the `files` manifests are equal. They still matched after all six runs. `maps.tsv` says `reused` for both maps in all 6 runs.
    - 3 alternating pairs, base first, no void run. The 1-minute load was 1.97 to 2.61 before and 2.16 to 2.61 after. All 6 runs printed `RESULT: PASS`.

      | Pair | Base median ms | Candidate median ms | Ratio | `state` equal |
      |---|---|---|---|---|
      | 1 | 33.637 | 29.758 | 0.8847 | yes (302/302) |
      | 2 | 32.649 | 29.488 | 0.9032 | yes (302/302) |
      | 3 | 32.001 | 29.762 | 0.9300 | yes (302/302) |

      I3: PASS in 3 of 3 pairs. G 0.9115 (<= 0.95), 3 of 3 faster, p95 ratio 0.8996 (<= 1.05).
  - **Overall: PASS.** I1, I2 and the synthetic gain come from set 1; I3 and the OS1-128 gain come from set 2.

    > [!NOTE]
    > The synthetic gain passed by only 0.0024 (G 0.9476 against the line 0.95), from one session. The gain is about 5 % per frame on the synthetic replay and about 9 % on OS1-128. The issue guessed "up to 5 ms" from an x86 profile; that guess was not compared against.
  - **What this cannot show**:
    - arm64 only. The split between the correspondence pass and the Jacobian evaluation may differ on x86.
    - A shared Mac. The load was recorded and capped, but other work on the host was not controlled.
    - The GPU path is not changed and not measured.
    - `finest_residual` (`candidate_search.cpp`) is not changed and not measured.
- **Open**:
  - Whether `finest_residual` in `candidate_search.cpp` and the GPU pattern in the GPU module (linearize, then read the error) deserve the same change. The GPU measurement needs the GPU host.
  - Comparing two binaries on one map with `scripts/smoke_os1_128.sh` needed a hand-made copy and re-seal of the cache. A documented way to do this is worth an issue.
