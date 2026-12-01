# Maps made before the session in the benchmark ([#147](https://github.com/atinfinity/glim_localization/issues/147), PR 2b)

- **Change**: `sim_benchmark.sh` accepts maps made before the session (`sdf`, `dump`, `dump_pcd`), each judged against a reference in the frame of its map, which it passes to each run as `--gt` ([PR 2a](2026-12-01-bench-reference-per-map.md)); `bench_maps.py source` and the checks of these maps. Usage: [Prepared maps](../benchmark.md#prepared-maps). No result here, no recording, no host.
- **Decisions**:
  - `sdf` is a prepared map too, made from the PCD of the recording with the same compiler as `dump_pcd`, and the control of such a session. All three are compiled before the session and only copied in it.
  - Only a session of prepared maps has references; it is not mixed with `world_variant.py` variants. Other sessions write the same bytes as before, so old results and tools stay valid.
  - NDT on `dump` would be NDT on the cloud that `dump_pcd` was compiled from; the runs are not made, and an existing one is an error.
- **Verification**: `test_bench_maps.py` and `test_compare_methods.py` (172 and 106 passed). Mutants of the checks of the prepared maps and of the NDT skip: 5, 4 killed; the survivor was a re-check of the copy that nothing needs, so the check was removed. Byte identity of sessions without prepared maps: `prepare`/`ref`/`finish` 25 files against the scripts before (one-off, synthetic). Not run: Gazebo, a recording, a GPU, the node.
- **Open**: the mapping run, the fit, the replay gate and the session ([#147](https://github.com/atinfinity/glim_localization/issues/147), PR 3); the prepared maps have not been made with real data.
