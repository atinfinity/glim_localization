# Relocalizer PR 1: asymmetric scene, scene-gate tool, `replay_robustness.py --scene` ([#3](https://github.com/atinfinity/glim_localization/issues/3))

- **Change**: the tool additions of PR 1 in the [frozen rule](2026-12-05-relocalizer-rule.md). No number of the rule is changed, and no core code.
  - `SyntheticMapParams::asymmetric` (default false) in `glim_localization/test/synthetic/`:
    - side walls at y = +5 and -8;
    - 44 boxes on both sides of the path (`replay_map_params()`, x from -20 to 60), with lengths, depths, heights, gaps and distances from the path taken from Weyl sequences of irrational steps, so no size or spacing repeats;
    - one side branch through the -8 wall at x from 19 to 22.5, closed at y = -13, within the 15 m submap radius of the submap origin at x = 20;
    - no box in front of the branch opening.

    It replaces the pillars, the low boxes and the cross walls. The trajectory is unchanged.
  - `synthetic_replay_dataset --scene symmetric|asymmetric` (default symmetric).
  - Scene gate:
    - `scene_gate` (`glim_localization/test/scene_gate_tool.cpp`) and `glim_localization/test/synthetic/scene_gate.{hpp,cpp}`: a tool, not a ctest and not installed;
    - for each frame and each hint (the truth moved by (dx, dy)) it registers every yaw candidate of the config's search with `score_candidate`, without a deadline;
    - it prints per frame the highest score among the poses more than 1 m or 30 deg from the truth, the pass count and, with the rule's frames and offsets only, the verdict (at least 19 of 20);
    - `--csv` writes one row per registered pose.
  - `replay_robustness.py --scene`:
    - `object_mask`'s walls and cross walls follow the scene;
    - the asymmetric input is generated into `<out>/input_asymmetric`;
    - an input of the other scene (told by its `map.pcd`) is a setup error;
    - the scene is in `results.json` and `results.md`.
- **Decisions**:
  - The frame the gate scores is built as `run_init_search` builds it (preprocessed, moved to the IMU frame, covariances from the preprocessed neighbors), in `make_search_frame`.
  - The scorer is `init_search_params(...).scorer` of the given config, with `map_factors.num_threads` set to `--threads` (default 4, the rule's).
  - A frame below `init_yaw_search_min_points` is an error, since the search would wait for a later frame.
  - A score that is not a number counts as not below 0.7.
  - `--suite quick --scene asymmetric` is refused: the quick expectations were measured on the symmetric corridor. Stage 2's `relocalizer` suite is PR 4.
  - Density was chosen before any run, from a plain-Python estimate of the returns of one scan:
    - the floor is about half of them;
    - the boxes give about 31 to 50 %, where a first, sparser draft gave about 15 %.

    Floor and wall points stay inliers under a shift along x or a 180 deg turn, so the boxes must carry the difference. The 180 deg mirror about y = -1.5 aligns the two walls exactly, and the per-side box layouts break it.
- **Verification** (Docker, arm64):
  - Targeted builds of `test_synthetic_map`, `test_scene_gate`, `scene_gate` and `synthetic_replay_dataset`. ctest `SyntheticMapTest|SyntheticSceneTest|SceneGate`: 14 of 14 pass.
  - `SymmetricSceneIsUnchanged` holds point counts and coordinate sums of the symmetric scene (`replay_map_params()` and the defaults) and of its raycast boxes. It was run against `synthetic_map.{hpp,cpp}` of origin/main at 0a09bd7 and passes there unchanged, so the flag off changes nothing.
  - The one-frame smoke test (one hint at the truth, 24 candidates) takes about 0.9 s on 2 threads. At that rate the gate would take roughly 35 min, not measured.
  - `scripts/tests/test_replay_robustness.py`: 8 of 8 pass.
  - A sanity check on generated maps:
    - symmetric `map.pcd`: 44,264 points, y from -5.04 to 5.04, told as symmetric;
    - asymmetric `map.pcd`: 67,098 points, y from -13.04 to 5.03, told as asymmetric; `object_mask` marks 20,866 of its points as boxes.
  - 15 mutants, all killed:
    - the flag on by default;
    - a symmetric low box taller;
    - the +5 wall at +5.5 and the -8 wall at -7;
    - no branch, or boxes in front of it;
    - a repeating gap;
    - far by xy distance only, or by yaw only;
    - `<=` in place of `<` at 0.7;
    - a hint without its offset;
    - one CSV row dropped by the tool;
    - in `replay_robustness.py`: the asymmetric wall at -5, the generator called without `--scene`, and no scene check on the input.
  - The gate itself was not run here: the rule runs it once after the merge.
- **Open**: the scene gate run (at most 3, per the rule), then PRs 2 to 4 on [#3](https://github.com/atinfinity/glim_localization/issues/3).
