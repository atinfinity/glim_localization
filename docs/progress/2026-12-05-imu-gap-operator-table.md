# Operator table for IMU and clock faults ([#8](https://github.com/atinfinity/glim_localization/issues/8))

- **Change**: `docs/DESIGN.md` 5.4 has a table of the faults of items 1 to 3 of #8 (symptom, what `~/status` or `summary.json` shows, what to do), a paragraph on why the threshold of 5 rejected IMU stamps stays with the trigger for changing it, and a link to the [rule "real-gap"](https://github.com/atinfinity/glim_localization/issues/8#issuecomment-7439809894). Docs only, no code change.
- **Decisions**:
  - Items 1 to 3 stay not planned in the core: LOST is final, and a constant clock offset cannot be told apart from motion from the stamps. The table only documents what exists.
  - The threshold stays 5. Trigger: a recording or report with 2 or more consecutive rejected IMU stamps, or a LOST from this path; then a histogram of the run lengths and N = the longest benign run + 1.
  - Every row was checked against the code (`on_imu_gap`, `imu_gap_reset_max`, `hold_check_trips()`, `incomplete_drops()`, reset reason IMU_GAP, `first_pose_wait_drops`, `input_backlog_drops`, `pose_age`) and the node's call order: `localization_node.cpp` calls `validate_imu_stamp` of GLIM's `TimeKeeper` before `insert_imu`, so a rewound IMU stamp is rejected there first. The behaviour of `TimeKeeper::validate_imu_stamp` was read in a local copy of GLIM; its commit was not checked against 1a197c9 in this entry.
- **Verification**: none run (docs only). Links checked by reading the files.
- **Open**: the real-data run and its result under the rule "real-gap" (a later entry of #8). The rows for a forward LiDAR step and for IMU rewinds are from reading the code and the design of #8, not from a run.
