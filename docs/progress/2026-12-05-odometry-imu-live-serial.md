# The live `~/odometry_imu` test runs alone ([#250](https://github.com/atinfinity/glim_localization/issues/250))

- **Change**: `test_r1_odometry_imu_live` is registered with the ctest property `RUN_SERIAL`, so `ctest -j` runs no other test of the package next to it. `scripts/test_colcon.sh` fails when the property is missing. The bound (0.0121 m, 0.259 deg) and every other rule of the test are unchanged.
- **Cause** (measured before the change, Docker arm64 on a Mac, container limited to 4 CPUs, load from N busy loops inside the container, the test unchanged, with temporary logging of every IMU sample and correction that is not committed):
  - In R1 live, each `~/odometry_imu` sample is a prediction from the newest correction. Under load GLIM's frames are processed late, so the prediction horizon (the sample stamp minus the correction stamp) grows, and the error grows with it.

    | Run | Worst error | Published / received IMU samples | Correction delay, median (max) | Horizon, median (max) |
    | --- | ---: | ---: | ---: | ---: |
    | no load, 3 runs | 3.79, 4.23, 3.79 mm | 881 / 881 | 20 ms (65 ms) | 70 ms (160 ms) |
    | 4 loops, 2 runs | 3.98, 3.79 mm | 881 / 881 | 20 ms (34 ms) | 70 ms (130 ms) |
    | 8 loops, 2 runs | 7.90, 7.24 mm | 891 / 891 | 110 ms (303 ms) | 150 ms (400 ms) |
    | 12 loops, run 1 | 13.62 mm (fails) | 194 / 901 | 890 ms (1867 ms) | 190 ms (500 ms) |
    | 12 loops, run 2 | 15.29 mm (fails) | 871 / 891 | 215 ms (442 ms) | 240 ms (500 ms) |
    | 16 loops, 2 runs | 12.84, 20.32 mm (both fail) | 506 / 901, 539 / 900 | about 475 ms (1202 ms) | 330, 270 ms (500 ms) |

    During the two runs with 12 loops, a build in another container also used about 4 CPUs. The CI failure (0.01555 m, 791 samples published) looks like the second run with 12 loops.
  - Error against horizon, over all runs: 0 to 100 ms, mean about 1.4 mm, worst 3.8 mm; 100 to 200 ms, 1.6 to 2.7 mm, worst 6.3 mm; 200 to 300 ms, 3 to 5 mm, worst 10 mm; 300 to 500 ms, 5 to 9 mm, worst 20 mm. At a given horizon the load makes no difference; samples within 100 ms stayed at 3.4 mm or less in every loaded run. The worst samples sit at the end of a ramp up to the 0.5 s `odometry_imu_max_propagation` limit, and each was received within 50 ms of its stamp.
  - Ruled out:
    - dropped IMU samples: no gap above 15 ms in the received stamps, except one of 40 ms far from the worst sample; the samples not published are those past the 0.5 s limit;
    - the reference: `~/pose` under load was identical to the run without load at every common stamp;
    - the correction and a re-propagation fault: the 278 samples with the same stamp and the same correction in a loaded run and a run without load were identical to the bit.
  - The bound (3 x the worst of 3 runs) was set on runs with horizons up to about 130 ms, so it assumes that the corrections keep up in real time. `ctest -j` next to other heavy tests on a 4-vCPU runner does not guarantee that.
- **Decisions**:
  - Fix the schedule, not the criterion. Comparing only samples with a short horizon, or a lower `odometry_imu_max_propagation` in the test, would change what the test checks; the second would also move the failure to the count rule.
  - `RUN_SERIAL` rather than a `RESOURCE_LOCK`: a lock keeps only the listed tests apart, and every other test still adds load. Cost: about 15 s run alone in the `rest` part of CI.
  - The predictor is not changed. A covariance growing with the horizon would describe the error better but not reduce it; not part of this change.
- **Verification** (Docker arm64, the ros2 package reconfigured): ctest lists the property (`RUN_SERIAL: true`) and the check in `scripts/test_colcon.sh` passes. Mutant, reverted: the property removed, the check fails with `not registered with RUN_SERIAL: test_test_r1_odometry_imu_live.py`.
- **Open**: `RUN_SERIAL` does not protect against load from outside ctest (another job on the same runner). If the test fails again in CI, that is a new finding for #250; the bound stays.
