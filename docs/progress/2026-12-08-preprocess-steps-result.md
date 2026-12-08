# The steps of the preprocessing, measured: the benchmark host, CPU and GPU ([#324](https://github.com/atinfinity/glim_localization/issues/324))

- **What**: the split of S3, the preprocessing, into its four steps on the benchmark host. The probe is [#346](https://github.com/atinfinity/glim_localization/pull/346) ([entry](2026-12-08-preprocess-steps-trace.md)). The rule was [posted before any run](https://github.com/atinfinity/glim_localization/issues/324#issuecomment-7515801020).
- **Sessions**:
  - **`host324`, void.** A foreign container (`gracious_hofstadter`) ran during the session: a short `docker run` of the `i324-cpu` image that read a GLIM source file, for this work. `sim_benchmark.sh` stopped before `glim_gpu` run 4 (exit 6, "unexpected containers"), and no compare was made. As the rule says, the session was rerun once, as a whole.
  - **`host324r`, the result.** The benchmark host (i7-9800X, RTX 2080 Ti, driver 595.99.02, CUDA 13.1), at `538c995`, the merge commit of #346, with a clean tree. The images are `glim_localization:i324-{cpu,cuda,sim}`.
  - **Command**: `SIM_BENCH_METHODS=glim SIM_BENCH_GPU=1 SIM_BENCH_STAGE_TRACE=alternate scripts/sim_benchmark.sh host324r 6`, with nothing else touching Docker.
  - **Data**: the recording of `host325`, copied: the same bag and map.
- **Void checks for `host324r`: none void.**
  - The 1-minute load before every run was below 1.0, from 0.26 to 0.99.
  - No other container was running.
  - All 12 runs are `pass`.
  - Every `glim_gpu` run has GPU evidence, a peak of 225 MiB above idle.
  - `stage_breakdown.py` accounts for both methods:
    - the coverage is 100.0 % in every traced run, with every step mark set and in order;
    - the closure holds;
    - the trace does not disturb: the median latency with and without the trace is 35.92 / 35.54 ms on `glim` (limit 1.07 ms) and 21.84 / 21.77 ms on `glim_gpu` (limit 1.00 ms);
    - it prints no void reason.

- **The steps** (the cell of the 3 traced runs; the median of the per-run means, with min..max). The share of S3 is the step's cell value over the S3 cell value.

  | Step | `glim` [ms] | Share of S3 | `glim_gpu` [ms] | Share of S3 |
  |---|---|---|---|---|
  | S3 preprocess (`host325`: 12.59, 12.73) | 12.66 (12.66..12.68) | | 12.67 (12.66..12.72) | |
  | S3a copy-in | 0.48 (0.47..0.60) | 3.8 % | 0.48 (0.46..0.48) | 3.8 % |
  | S3b downsampling | 2.52 (2.49..2.55) | 19.9 % | 2.47 (2.46..2.53) | 19.5 % |
  | S3c filter, sort and sample | 0.64 (0.64..0.65) | 5.1 % | 0.65 (0.65..0.66) | 5.1 % |
  | **S3d copy-out and kNN** | **8.99 (8.90..9.07)** | **71.0 %** | **9.06 (9.06..9.09)** | **71.5 %** |

  - The steps are the same on both backends within 0.07 ms, as expected: the preprocessing runs on the CPU in both.
  - S3 is 35.4 % of the `glim` latency and 57.3 % of the `glim_gpu` latency. S3d alone is 25.3 % and 41.0 %.

- **The predictions stated before the data**:

  | | Prediction | `glim` | Held | `glim_gpu` | Held |
  |---|---|---|---|---|---|
  | S3d share | over 50 % | 71.0 % | yes | 71.5 % | yes |
  | S3b share | 20 to 35 % | 19.9 % | no (just below) | 19.5 % | no (just below) |
  | S3a share | 5 to 15 % | 3.8 % | no | 3.8 % | no |
  | S3c share | under 10 % | 5.1 % | yes | 5.1 % | yes |
  | S3 against `host325` | within 1 ms | +0.07 ms | yes | -0.06 ms | yes |
  | Each step, `glim` against `glim_gpu` | within 1 ms | at most 0.07 ms apart | yes | | |

  The copy-in and the downsampling are cheaper than predicted, so S3d is larger than predicted.

- **Ranking of the candidates** (the rule: by the measured share of the step each one targets; a candidate whose steps are all under 10 % of S3 is not pursued). A candidate that targets several steps is ranked by their summed share of S3. A part outside S3, such as S5, is not measured here and does not count.

  | Rank | Candidate | Steps (share of S3) | Behavior |
  |---|---|---|---|
  | 1 | the OpenMP wait policy | S3b + S3d (91 %) | unchanged |
  | 1 | more preprocessing threads | S3b + S3d (91 %) | unchanged if the output stays identical (depends on [#349](https://github.com/atinfinity/glim_localization/issues/349)) |
  | 1 | a lower downsampling target | S3b + S3d (91 %), and S5 outside S3 | changes |
  | 4 | a derived preprocessor without the two copies | S3a + S3d (75 %) | unchanged |
  | 5 | a smaller `k_correspondences` | S3d (71 %) | changes |
  | 6 | the distance filter before the downsampling | S3b (20 %) | changes |

  Nothing targets only S3a (3.8 %) or S3c (5.1 %), so no candidate is dropped by the 10 % line. The copy candidate's S3a part is at most 0.48 ms; its gain, if any, is in the copy-out inside S3d.

- **What the split does not tell**: S3d holds the copy-out into the `PreprocessedFrame`, the kd-tree build and the kNN search of `find_neighbors` (k = 10, 2 threads). Reading GLIM ([#351](https://github.com/atinfinity/glim_localization/issues/351)) found that the kd-tree is built with one thread and that each point's search allocates two vectors; these are not measured yet. The next step is the profile of [#351](https://github.com/atinfinity/glim_localization/issues/351): split S3d into its parts, and find out whether each part is limited by compute or by memory, before choosing a change.
- **Deviations**: none from the rule. The first session was void and rerun once, as the rule says. As in `host325`, the recording was copied rather than recorded again.
