# Integration docs: verified scope ([#235](https://github.com/atinfinity/glim_localization/issues/235))

- **Change**: docs only. New [`docs/integration.md`](../integration.md) lists the tested robot_localization parameters (`ekf_pose.yaml`, `ekf_odometry.yaml`), the tf2 lookup patterns of the consumer probe, their measured results and what is not tested. `DESIGN.md` section 6 (Nav2 and External EKF lines), `status.md` (the "not yet verified" integration item) and `ros2.md` (one link) now match that scope. No product code or test changed.
- **Decisions**:
  - Wording: "verified with robot_localization 3.8.4 `ekf_node` and with the tf2 lookup patterns of Nav2 Jazzy (c704655), on synthetic data"; "Nav2 itself not run", because the costmap smoke (PR D of the plan) is not done.
  - The drop of the `~/odometry` twist without a `/diagnostics` warning (child frame differing from the filter's `base_link_frame`, no TF) is documented as found by the EKF test mutant, together with the advice to match the frames.
  - Fusing `~/pose` and `~/odometry` in one filter is stated as not tested; the two come from one estimator, so double counting and an optimistic covariance are expected, not measured.
  - The `map_odom_transform_tolerance` recommendation for the IMU-rate output stays in `ros2.md`; `integration.md` links to it.
- **Verification**: every number in `integration.md` is copied from the [EKF](2026-12-05-ekf-robot-localization.md) and [tf2 consumer probe](2026-12-05-tf-consumer-probe.md) entries or from the two YAML files; relative links of the changed files were checked with a script. No build or test was run.
- **Open**: the costmap smoke (Nav2 itself), real data, and the not-tested list in `integration.md`.
