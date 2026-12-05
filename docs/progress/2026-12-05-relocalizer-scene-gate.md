# Relocalizer scene gate: FAIL on run 1, 0 of 20 frames; FPFH generator not planned ([#3](https://github.com/atinfinity/glim_localization/issues/3))

- **Change**: none to code, config or scene. The scene gate of the [frozen rule](2026-12-05-relocalizer-rule.md) was run once on the asymmetric scene of [PR 1](2026-12-05-asymmetric-scene.md), at main 7a43792 (the merge of [#258](https://github.com/atinfinity/glim_localization/pull/258)). The verdict is final for this scene; nothing was rerun, retuned or moved. No number of the rule was changed.
- **Decisions**:
  - The run is the rule's run as `scene_gate` judges it: the default frames (0, 6, ..., 114), offsets (-10, -8, ..., 10 m, 121 hints), 4 threads, and the shipped `glim_localization/config` (24 yaw candidates, 10 iterations, `init_yaw_search_min_points` 100). The tool printed a verdict, not "not judged".
  - The dataset and its dump map are the generator's defaults: `synthetic_replay_dataset --scene asymmetric <out> 12`, no seed argument (the fixed seeds of the tests), and the dump in `<out>/map`.
  - Per the rule, this counts as gate run 1. A redesign of the asymmetric scene was allowed at most twice (at most 3 gate runs); neither was used (see the decision below).
- **Verification** (Docker, arm64, 8 GB VM, 8 CPUs; image `ghcr.io/atinfinity/glim_localization:4dd22d7a…-arm64`):
  - Build: `cmake` configured as `scripts/build_core.sh` does (`-DCMAKE_BUILD_TYPE=Release -DBUILD_TESTS=ON -DGLIM_LOCALIZATION_USE_AMENT=OFF -DBUILD_WITH_CUDA=OFF`), then only the targets `scene_gate` and `synthetic_replay_dataset`.
  - Dataset: 121 frames; the dump map loads as 5 tiles.
  - Dry check (not judged): `--frames 0 --offsets 0` printed `scene gate: not judged (not the rule's run: frames, offsets)` and exited 0.
  - The gate run:

    ```
    scene_gate --data <out>/data --map <out>/map --config glim_localization/config --csv scene_gate.csv
    ```

    - Exit code 1 (failed). stderr was empty.
    - Wall time: 18 min 14 s (09:53:05 to 10:11:19 UTC). The per-frame times were 45 to 65 s. The 35 min estimate of PR 1 was from the 2-thread smoke test.
    - 58,080 registered poses (20 x 121 x 24), one CSV row each. No score was NaN.
    - Last lines:

      ```
      passed 0 of 20 frames
      scene gate (at least 19 of the 20 frames): FAIL
      ```

  - Per frame. "Wrong" is a pose more than 1 m or 30 deg from the truth, of 2,904 per frame. "Wrong >= 0.7" is the number of those that scored 0.7 or more. "Worst" is the highest wrong score and where it came from:

    | Frame | Wrong | Wrong >= 0.7 | Highest wrong score | Worst (hint dx dy, yaw candidate; registered error) |
    |---:|---:|---:|---:|---|
    | 0 | 2893 | 219 | 0.8502 | +2 +0 m, +180 deg; 1.54 m, 178.5 deg |
    | 6 | 2892 | 218 | 0.8500 | +2 +0 m, +180 deg; 1.53 m, 178.4 deg |
    | 12 | 2894 | 210 | 0.8518 | +2 +0 m, +180 deg; 1.54 m, 178.4 deg |
    | 18 | 2894 | 246 | 0.8413 | +2 -2 m, +0 deg; 1.52 m, 0.1 deg |
    | 24 | 2894 | 284 | 0.8191 | -8 -2 m, +0 deg; 7.02 m, 0.4 deg |
    | 30 | 2893 | 246 | 0.8568 | -8 +0 m, -30 deg; 7.71 m, 2.4 deg |
    | 36 | 2895 | 115 | 0.8464 | -8 +0 m, +15 deg; 7.40 m, 0.2 deg |
    | 42 | 2894 | 126 | 0.8453 | -8 +0 m, -30 deg; 7.90 m, 0.1 deg |
    | 48 | 2894 | 131 | 0.8595 | -10 +0 m, -15 deg; 11.94 m, 0.1 deg |
    | 54 | 2891 | 122 | 0.8716 | +2 -2 m, +0 deg; 1.83 m, 0.1 deg |
    | 60 | 2892 | 203 | 0.8911 | -10 -2 m, -15 deg; 9.09 m, 0.2 deg |
    | 66 | 2885 | 269 | 0.9008 | -10 +2 m, +15 deg; 9.24 m, 0.1 deg |
    | 72 | 2889 | 216 | 0.9081 | -10 +2 m, -15 deg; 9.54 m, 0.1 deg |
    | 78 | 2889 | 183 | 0.9249 | -10 -2 m, +0 deg; 9.47 m, 0.1 deg |
    | 84 | 2893 | 167 | 0.9250 | -10 -2 m, +15 deg; 9.51 m, 0.1 deg |
    | 90 | 2894 | 193 | 0.9235 | -10 -2 m, +0 deg; 9.75 m, 0.1 deg |
    | 96 | 2896 | 188 | 0.9146 | -10 -2 m, +0 deg; 9.79 m, 0.1 deg |
    | 102 | 2894 | 242 | 0.9131 | -10 +0 m, -30 deg; 9.74 m, 0.2 deg |
    | 108 | 2892 | 254 | 0.9032 | -10 +2 m, +15 deg; 9.77 m, 0.5 deg |
    | 114 | 2892 | 214 | 0.8823 | -10 +0 m, -15 deg; 9.00 m, 0.4 deg |

  - Over all frames, 4,046 wrong poses scored 0.7 or more. By distance from the truth: 495 within 3 m, 1,297 from 3 to 6 m, and 2,254 beyond 6 m. 1,355 of them are turned by more than 150 deg.
  - Read only, not a gate input: the poses within 1 m and 30 deg of the truth scored 0.7 or more in 7 to 19 of 8 to 19 per frame.
- **Decision: stopped after run 1; the two redesigns the rule allows are not used.** The failure is not specific to the shift or the flip. Far poses registered between the wall planes (-8 m < y < 5 m) score a median 0.61 (0.60 to 0.65 in every 30 deg heading bin), and poses turned 45 to 135 deg from the truth reach 0.72 to 0.81 and are at or above 0.7 on all 20 frames. The score is a 0.5 m voxel occupancy overlap, so floor points and chance hits in a cluttered scene give this level at any pose; by estimate from these scores (no run with the walls or boxes removed was made), the walls add about 0.2 at the right heading and the boxes remove 0.07 to 0.2. A scene that passed would need little visible floor and no continuous wall, which is not the corridor the generator was to be judged on. No number of the rule was changed and nothing was rerun. The hint-bounded FPFH + RANSAC generator is recorded as not planned under [#3](https://github.com/atinfinity/glim_localization/issues/3); no generator PR is opened and stages 1 and 2 are not run.

  > [!NOTE]
  > This stops earlier than the rule forces. The owner approved stopping after run 1.

- **Delivered and kept**: the candidate interface (`PoseCandidateGenerator`, `CandidateQuery`, `set_candidate_generator`); `distinct_translation` (default 0, behaviour unchanged); the asymmetric scene (`SyntheticMapParams::asymmetric`, `--scene`); the `scene_gate` tool and its CSV.
- **Open**: none for this item. The base level is input for item 4 of [#210](https://github.com/atinfinity/glim_localization/issues/210) (the 0.7 threshold), which this entry does not touch.
