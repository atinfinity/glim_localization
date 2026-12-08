# The probe test compares single-threaded frames ([#324](https://github.com/atinfinity/glim_localization/issues/324))

- **What**: `PreprocessProbeTest.ThePreprocessedFrameIsUnchanged`, added in [#346](https://github.com/atinfinity/glim_localization/pull/346), failed in the CI of the merge commit `538c995` (`checks (rest)`, amd64). It had passed on the PR. Point 729 differed between the frame before `install()` and the frame after it.
- **Cause**: the test ran the preprocessor with the R2 config, which uses 2 threads. In gtsam_points, `randomgrid_sampling` and the kNN run on OpenMP with that many threads, and their output order depends on the scheduling. So two runs with the same seed can differ, with or without the probe. The probe itself only reads the clock.
- **Change**: the two frames that are compared now come from a preprocessor with `num_threads = 1`, whose output is the same every time. The other cases keep the R2 config with 2 threads.
- **Verification**: GitHub Actions on the PR. No local run: the `host324` session of #324 was running on the benchmark host, and a build would have raised the load that its rule voids.
