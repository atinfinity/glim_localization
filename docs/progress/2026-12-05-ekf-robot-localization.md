# robot_localization EKF on ~/pose and ~/odometry ([#235](https://github.com/atinfinity/glim_localization/issues/235))

- **Change**: tests only. `glim_localization_ros2/test/test_r2_ekf.py` is an R2 launch test that runs the node in `tf_mode: none`, with the covariance example of `docs/ros2.md`, next to two real `ekf_node`s of robot_localization 3.8.4 (the image's apt package): `ekf_pose` fuses `~/pose` (`pose0`, `test/ekf_pose.yaml`) and `ekf_odometry` fuses `~/odometry` (`odom0`, pose and twist, `test/ekf_odometry.yaml`). Both use `world_frame: map`, `publish_tf: false`, sim time and 20 Hz. The test is registered in `CMakeLists.txt` and in `expected_launch` of `scripts/test_colcon.sh`. No product code changed.
- **Criteria** (frozen in [the issue comment](https://github.com/atinfinity/glim_localization/issues/235#issuecomment-7430259536), not changed), counted per filter from 3 s after the first pose to the last pose: E1 at least 5 outputs per bag second on `odometry/filtered`, in `map` / `base_link`, stamps not decreasing; E2 every output within 0.15 m and 1.5 deg of the ground truth interpolated at its stamp; E3 output variance of x in (1e-6, 0.01] and of yaw in (1e-8, 1e-4]; E4 no `/diagnostics` status of a filter with `was zero` or `will be ignored`; E5 `~/pose` and `~/odometry` within 0.1 m and 1 deg in the same run. Beyond the frozen text, E4 also fails when no filter status was seen at all (the check would be empty); the two filters' statuses carry the same names, so they are not told apart.
- **Readiness**: the filters consume the node's output, not the bag. With sim time an `ekf_node` logs "Waiting for clock to start..." and creates nothing until the clock is above 0, and a paused player publishes 0, so a wait for the filters' subscriptions before the bag resumes cannot work (the first attempt did that and timed out). They subscribe within milliseconds after the player resumes, and the node publishes its first pose after the bag has resumed. Measured: the first output of each filter is stamped at the first pose (+0.00 s). Counting starts 3 s later and E1 fails if a filter did not follow. On a timeout the test prints the subscriber counts of `~/pose` and `~/odometry`, the poses, the odometry messages and the outputs of both filters.
- **Verification** (Docker arm64, synthetic 12 s bag at rate 1.0; first pose 0, window 5.00 to 12.00 s, 70 or 71 outputs against the 35 needed; three runs gave the same numbers):

| Quantity | `ekf_pose` | `ekf_odometry` |
| --- | --- | --- |
| E1 outputs in the window (all) | 71 (101) | 71 (101) |
| E2 worst error | 0.0320 m, 0.095 deg | 0.0109 m, 0.064 deg |
| E3 x variance | 5.47e-3 to 5.54e-3 | 5.02e-3 |
| E3 yaw variance | 9.847e-5 | 9.839e-5 |
| E4 refusing statuses (of 96) | 0 | 0 |
| E5 `~/pose`, `~/odometry` | 0.0107 m, 0.062 deg (71 compared) | same |

  All of E1 to E5 hold. The yaw variance is 1.5 % below its bound and the x variance 55 % of its bound: the filter's output variance sits close to the input variance of the example, which is what the criteria were written for. The window holds about 10 outputs per second, not 20: the filter publishes with the measurements here.
- **Mutants** (publisher, `localization_publisher.cpp`; run, then reverted, not committed):
  - Pose covariance not written: killed by E3 (x and yaw variance 1e-9, the filter's clamp, in both filters) and E4 (one status with `was zero`).
  - Wrong `~/pose` frame: killed by E1 (`ekf_pose` 0 outputs; `ekf_odometry` publishes in `wrong_map` too, so its frames differ) and by E2 and E3 on `ekf_odometry` (worst 8.5 m, 18.9 deg; x variance up to 9.2).
  - **Wrong `~/odometry` child frame is not killed** by E1 to E5: all pass. The only difference is that `ekf_odometry` then matches `ekf_pose` number for number (0.0320 m, 0.095 deg, x variance 5.47e-3 to 5.54e-3), where unmutated it shows 0.0109 m and 5.02e-3, so the filter dropped the twist, whose frame it could not transform, and fused the pose only; no diagnostics status says so. The frozen criteria do not look at the twist, so this is a finding, not a threshold to move: a criterion on the fused velocity would be needed to kill it.
