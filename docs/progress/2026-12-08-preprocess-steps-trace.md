# The steps of the preprocessing in the stage trace ([#324](https://github.com/atinfinity/glim_localization/issues/324))

- **Why**: on the benchmark host, preprocessing (stage S3, t2 to t3) takes 12.7 ms of every scan on both backends, 33.7 % of the `glim` latency and 56.0 % of the `glim_gpu` latency ([host breakdown](2026-12-08-node-stage-breakdown-host.md)). [#324](https://github.com/atinfinity/glim_localization/issues/324) asks first to split S3 into its steps, before choosing a change. This entry adds the probe only. It changes no behavior and has no measurement on the bench yet.
- **Change**:
  - **Probe** (`glim_localization_ros2/preprocess_probe.hpp`, `PreprocessProbe`): it registers three callbacks on GLIM's process-wide `glim::PreprocessCallbacks`. They are called synchronously inside `CloudPreprocessor::preprocess_impl` at the pinned commit:
    - `on_preprocessing_begin`, after the points, times and intensities are copied into a `PointCloudCPU`;
    - `on_downsampling_finished`, after `randomgrid_sampling`;
    - `on_filtering_finished`, after the distance filter, the sort by time and `sample` (the crop box and the outlier removal are off in the shipped config).

    After the last callback come the copy-out into the `PreprocessedFrame` and `find_neighbors` (kNN, k = 10). Each callback stores `StageTrace::now_ns()` in a `thread_local` slot and does not touch the points. The callbacks carry no frame stamp, but they run on the thread that calls `preprocess()`, so the thread is the key.
  - **Node** (`localization_node.cpp`): with the stage trace on, `activate()` calls `PreprocessProbe::install()` before it subscribes to the clouds. On each traced frame it resets the slots of its thread right before `preprocess()`. t3 is still taken when `preprocessed()` is called right after `preprocess()` returns; only the evaluation of `frame->scan_end_time` lies between them. Then it takes the slots and hands them to the new `StageTrace::preprocess_steps(stamp, begin, downsampled, filtered)`. With the trace off nothing is registered and the untraced path is unchanged.
  - **Stage trace CSV**: it appends three columns, `t3a_begin_ns`, `t3b_downsampled_ns` and `t3c_filtered_ns`, so the first thirteen columns are unchanged. A step that was not reached is an empty field.
  - **`stage_breakdown.py`**: when the header has the three columns, S3 is split into:
    - S3a copy-in (t3a - t2);
    - S3b downsampling (t3b - t3a);
    - S3c filter, sort and sample (t3c - t3b);
    - S3d copy-out and kNN (t3 - t3c).

    The split is reported under S3, like S5a/S5b, and is not added to the sum, so the closure is unchanged. A row of such a trace needs every step and t2 ≤ t3a ≤ t3b ≤ t3c ≤ t3. Otherwise it is not counted, which lowers the coverage. A trace without the columns is analysed exactly as before. A session whose traced runs mix traces with and without the columns is void (its own reason in the void list, next to the existing mix of `finish_time_s`/`t7_state_ns`). `docs/benchmark.md` describes the columns.
- **Decisions**:
  - **GLIM's callbacks, not a patch or a copy of the preprocessor**: they need no change to GLIM and give the boundaries GLIM itself defines. A copy of `preprocess_impl` would measure a different code path.
  - **`thread_local` slots, reset per frame**: a callback has no stamp to find its row. The preprocessing runs on the calling thread because `GTSAM_POINTS_USE_TBB` is off in the CPU and CUDA images (checked in `gtsam_points/config.hpp`; the Jetson image was not checked). GLIM's TBB arena could otherwise run it on another thread, and then the steps would stay unset, not borrow another frame's time. Unset steps make the row not counted, so such a run fails the coverage check rather than giving a wrong split.
  - **Registered once per process** (`std::call_once`), before the first traced subscription. `CallbackSlot::add` is not thread-safe against a dispatch. Every node of a process reads the same variable, and each one's `install()` returns only after the registration is done, so no traced preprocessing runs during it. A reactivation does not add the callbacks twice.
  - **Never removed**: the callbacks capture nothing, and they are code of `localization_publisher`, which stays loaded. A component unload does not close the library in `rclcpp_components` (not verified for this change).
  - **The columns decide the kind, not the values**: a trace with the columns and no step set is not mistaken for an old trace. All its rows are uncounted.
  - **Cost inside S3**: three clock reads and three `std::function` calls per frame while traced. Check 3 of the rule (the trace does not disturb) covers it in the measured session.
  - **Nothing else subscribes these slots**: the only code in the repository that names `PreprocessCallbacks` is the probe and its test (the other hits are comments and docs).
- **Verification**: Docker, amd64, image `glim_localization:i310-cpu`, CPU build (`build_core.sh` without its ctest, `build_colcon.sh`). Selected ctest of `glim_localization_ros2`, 12 of 12 passed:
  - `test_stage_trace`: the header has 16 columns, the steps are written and an unset step is empty, and a step without a row is a miss.
  - `test_preprocess_probe`, new. It runs GLIM's preprocessor with the R2 config on a synthetic scan, in 4 cases:
    - nothing is registered before `install()`;
    - t2 ≤ begin ≤ downsampled ≤ filtered ≤ t3 on 3 frames;
    - another thread's preprocessing leaves this thread's slots unset;
    - the frame is the same as before `install()`.
  - `test_launch_r2.py` and `test_launch_r2_component.py`: every preprocessed row of the node's trace has t2 ≤ t3a ≤ t3b ≤ t3c ≤ t3.
  - The linters: cppcheck, cpplint, cpplint_derived, uncrustify, flake8, pep257, copyright and lint_cmake.

  `scripts/tests/test_stage_breakdown.py` (pytest, on the host): 40 passed and 1 skipped (the comparison with `compare_methods.py`, which needs numpy). Five tests are new:
  - the split on a plain trace and on a trace with the state, with closure and shares;
  - rows with out-of-order or unset steps are not counted;
  - a trace with the columns and no steps is not counted;
  - a mixed session is void;
  - old traces are not split.

  Not run: the rest of `ci.sh` (core ctest, the other ROS tests, the script tests) and the GPU build. GitHub Actions runs them.
- **Open**: the measurement on the benchmark host of the [host breakdown](2026-12-08-node-stage-breakdown-host.md), `glim` and `glim_gpu`, under a rule posted on [#324](https://github.com/atinfinity/glim_localization/issues/324) before any run. Then rank the candidate change by the measured shares of S3a to S3d.
