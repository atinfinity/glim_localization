# Traced and untraced runs in one benchmark session ([#272](https://github.com/atinfinity/glim_localization/issues/272))

- **Change**: `scripts/sim_benchmark.sh` reads `SIM_BENCH_STAGE_TRACE`.
  - `alternate`: the even runs of every glim method (`glim_gpu` too) get `SIM_BENCH_STAGE_TRACE=1` for `bench_run.sh`, the odd runs do not. Run 1 is untraced, run 2 traced, and so on, which is the order of the [#272 rule](https://github.com/atinfinity/glim_localization/issues/272#issuecomment-7474070114) (3 runs with the trace and 3 without, alternating).
  - `1`: every glim run is traced. Unset, empty or `0`: nothing changes, and the docker calls are the same as before.
  - `host.json` records the setting as `stage_trace` when it is not off.
  - Any other value, `alternate` with an odd number of runs (the default is 3), and any value but off together with maps or offsets, exit 2 before anything runs.
  - A run retried at the end for the load keeps its parity (traced or not), so the order then no longer alternates; the rule does not void that.
  - The session's own `bench/benchmark.md` mixes traced and untraced glim runs; the session is read with `stage_breakdown.py --trace <even runs> --no-trace <odd runs>`.
- **Decisions**: the Mac session called `bench_run.sh` by hand ([entry](2026-12-07-node-stage-breakdown-cpu-arm64.md), "Deviations"), so it had no `host.json` and no session checks from the script. The host CPU and GPU sessions of #272 need both, and the GPU checks of the script (`gpu_idle`, the GPU record). One session with `SIM_BENCH_METHODS=glim SIM_BENCH_GPU=1 SIM_BENCH_STAGE_TRACE=alternate` and 6 runs gives both cells with one commit and one set of images. Baseline methods never get the variable; `bench_run.sh` already ignores it for them.
- **Review** (agent): an odd run count gave 1 traced and 2 untraced runs with exit 0 under the default of 3, so it is refused now; the docs say 6 runs, the retry order and the mixed session table; tests added for the retry, offsets and a scan loss arm.
- **Verification** (Docker, amd64): `scripts/tests/test_bench_stage_trace.py` (new, with the docker stub of `test_bench_maps.py`): the alternation over 4 runs with a baseline and `glim_gpu` in the round, a scan loss arm, `1`, three spellings of off, four bad values, odd and default run counts, maps, offsets, and a run retried for the load. With `test_bench_arms.py`, `test_bench_maps.py` and `test_bench_init.py`, 292 tests pass.
- **Open**: the host CPU and GPU sessions of #272.
