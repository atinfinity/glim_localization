# Control corridor: the benchmark host session for the X2 option ([#187](https://github.com/atinfinity/glim_localization/issues/187)), PR 4

- **Change**: documentation only. The host session of [#187](https://github.com/atinfinity/glim_localization/issues/187): X2 (`map_voxel_resolutions` [0.25, 0.5, 1.0], nothing else changed) in offline replay and in the node, CPU and GPU, on the control and the plain corridor. Results in [docs/benchmark.md](../benchmark.md#map-voxel-resolutions-option), and the option paragraph of [Map voxel resolutions](../maps.md#map-voxel-resolutions) now covers the GPU odometry and the node.
- **Result**: in the control, **X2 passes on the CPU odometry, in replay and in the node**, and on the GPU odometry it passes in replay and meets the shipped-QoS half of the node line. The GPU node has no reliable runs (deviation D1), so it cannot read "pass". In the plain corridor no X2 replay or node run counts (reported, not judged). The shipped default on the GPU replay fails the control too.
- **Unchanged**: no config or code. The CPU default stays [0.5, 1.0, 2.0] and X2 stays a documented option (the e2e gate of the [step-2 entry](2026-12-03-control-drift-step2.md#gates-for-the-default) and the [yaw search entry](2026-12-03-yaw-search-map-levels.md) decide that, not this session). The [#180](https://github.com/atinfinity/glim_localization/pull/180) control results stay as published, and the shipped default stays in every table as the failure it is. The thresholds and rule v1 are those of the issue.

> [!NOTE]
> Every X2 row is an **option** row. The shipped default rows are copied from existing numbers: replay K = 2 of 10 at one thread and 0 of 10 at two threads, and K_B (also within 0.5 m over B) 0 of 10 at both ([#183](https://github.com/atinfinity/glim_localization/issues/183), CPU, Mac), node 0 of 3 on the CPU and 0 of 3 on the GPU ([#180](https://github.com/atinfinity/glim_localization/pull/180)). No default node run and no default CPU replay was repeated.

## Session

- The benchmark host of the other tables (Intel i7-9800X, 16 cores, RTX 2080 Ti, Docker, amd64), 2026-12-03 21:26 to 2026-12-04 01:30 JST, main at `2ccdc76` (clean; every `host.json` has `dirty: false`). The images of the earlier host sessions were used under new tags, with the same IDs; no image was built.
- The plan (blocks, cuts, run matrix, lines, predictions, gates and void rules) was written on 2026-12-03 before any run, frozen on the host with its md5 and not edited afterwards. Deviations went to a separate timed log; they are D1 to D6 below.
- The driver ended at 01:29:40, inside the owner's window, so no block was cut.
- Readings: `sim/scripts/redraw_sweep.py read` for the replays, `sim/scripts/corridor_readings.py bench` for the node, from the `2ccdc76` checkout.

**Lines (copied from the issue, not moved).** A run counts when it recovers in C and max |e_x| over B <= 0.5 m (rule v1).
- Replay, per cell: K_B >= 9 of 10, spread of e_x at the end of A <= 0.05 m, median preprocess + odometry <= 2x the cell's denominator. The acceptance names 1 and 2 threads; the GPU cells are read by the same lines and labelled GPU.
- Node, per arm: at least 4 of 5 shipped-QoS runs and 3 of 3 reliable runs count. A reliable run with a missing cloud does not count.
- Plain corridor: the same readings, reported, no verdict.

**Matrix.**
- Replay: the 10 drop sets k11 to k20 of each world (made on the host with `redraw_sweep.py make`, defaults), the world's 50 m map of [#180](https://github.com/atinfinity/glim_localization/pull/180), cells {CPU, GPU} x {T1: every thread count 1; T2: preprocess 2, the rest 1}, 10 replays per cell, one at a time: 80 replays. The denominators are one replay per cell of the undropped control dataset with the default list (time and memory only, not K readings).
- Node: unmodified `scripts/sim_benchmark.sh <world> 5` with `glim` (X2 CPU, shipped QoS), `glim_r` (X2 CPU, reliable; runs 1 to 3 judged, 4 and 5 reported), `lidarloc` (NDT with IMU; runs 1 to 3 are the issue's "NDT 3") and `glim_gpu` (X2 GPU, shipped QoS), shipped threads. X2 is set in both the CPU and the GPU odometry config of the run.
- P6 (optional): the default list on the GPU replay of the control, T1 and T2, 10 sets each. It fills the "default, GPU replay" row, which did not exist.
- The rotation block of [#145](https://github.com/atinfinity/glim_localization/issues/145) ran in the same session (valid, 12 runs). Its results follow in [#145](https://github.com/atinfinity/glim_localization/issues/145).

## Validity

| Block | Time (JST) | Validity |
|---|---|---|
| Gates G0 to G3 | 21:40 to 21:58 | pass |
| First P1 attempt (D5) | 21:59:53 | no run; marked void by the driver (no `host.json`), treated as a non-run |
| Control replays (P2) | 22:00 to 22:17 | complete: 44 replays, every exit 0, no rerun |
| Control node (P1) | 22:18 to 23:23 | valid: exit 0, 20 runs, every run started below a 1 min load of 1.0 (max 0.99) |
| Plain node (P3) | 23:25 to 00:25 | valid: exit 0, 20 runs, max start load 0.98 |
| Plain replays (P5) | 01:06 to 01:22 | complete: 40 replays, no rerun; one LOST replay (below) |
| Default GPU replays (P6) | 01:23 to 01:29 | complete: 20 replays, every exit 0 |

No block that ran is void, and no block was run twice. The driver marked the D5 non-run void (no `host.json`). We treat it as a non-run, decided at 22:04 before any result was read. Under the literal rule (plan section 4), the P1 that ran is its single rerun, and it was valid. Either reading gives the same numbers. The driver saw no foreign container at any check.

- **G0**: the declared container only, GPU utilisation 0 % and no foreign GPU process, 1 min load 0.51, 0.44 and 0.21 a minute apart.
- **G1**: `2ccdc76`, clean; the sha256 lists of the [#180](https://github.com/atinfinity/glim_localization/pull/180) inputs (bag, map, `map_export.pcd`, `traj_gt.txt`) match for both worlds.
- **G2**: one X2 CPU T1 replay of the undropped control set has e_x +0.013 m at the end of A and max |e_x| 0.128 m over B (Mac, step 2: +0.013 m, 0.13 m). The effective resolutions are [0.25, 0.5, 1.0] in both the CPU and the GPU cell, with the GPU backend in the GPU cell (D6).
- **G3**: one smoke run of each method, rc 0, with the X2 list in the configs of `glim`, `glim_r` and `glim_gpu`. Smoke runs are not results.

## Control (`corr_feat`), judged

**Replay** (P2):

| Cell | K | K_B | Worst max \|e_x\| B [m] | e_x end A [m] | Spread [m] | Median pre + odo [ms] | Denominator [ms] | Ratio | Verdict |
|---|---|---|---|---|---|---|---|---|---|
| X2 CPU T1 | 10 of 10 | 10 of 10 | 0.13 | +0.008 to +0.015 | 0.007 | 21.17 | 20.48 | 1.03x | pass |
| X2 CPU T2 | 10 of 10 | 10 of 10 | 0.13 | +0.010 to +0.014 | 0.004 | 18.93 (flagged) | 19.31 | 0.98x | pass |
| X2 GPU T1 | 10 of 10 | 10 of 10 | 0.13 | +0.008 to +0.015 | 0.007 | 11.90 | 11.24 | 1.06x | pass |
| X2 GPU T2 | 10 of 10 | 10 of 10 | 0.13 | +0.010 to +0.014 | 0.005 | 9.58 | 8.92 | 1.07x | pass |

The denominators (default list, undropped set) fail the control as known: e_x at the end of A +1.115 m (CPU T1), +1.338 m (CPU T2), +1.116 m (GPU T1), +1.342 m (GPU T2); max |e_x| over B 1.75, 27.71, 1.66 and 20.90 m.

GPU memory: the GPU map tiles peak at 49.1 MB with X2 against 40.8 MB with the default (1.20x). The device memory (`nvidia-smi`, 1 Hz, including the desktop at about 570 MiB idle) peaks at 829 MiB in P2 and 834 MiB in P6 (default list), so about 1.0x at the device level.

**Node** (P1):

| Arm | Runs that count | max \|e_x\| B [m] | Not received (median, range) | Outcomes | Verdict |
|---|---|---|---|---|---|
| X2 CPU, shipped QoS (`glim`) | 5 of 5 | 0.109 to 0.139 | 24 (10 to 58) | 5 inaccurate | half met |
| X2 CPU, reliable (`glim_r`) | 3 of 3 judged (runs 4 and 5 also count) | 0.115 to 0.118 | 0 | 5 inaccurate | half met |
| X2 GPU, shipped QoS (`glim_gpu`) | 5 of 5 | 0.109 to 0.119 | 19 (16 to 35) | 5 inaccurate | half met |
| X2 GPU, reliable | not run (D1) | | | | |
| NDT with IMU (`lidarloc`) | 3 of 3 judged (5 of 5) | 0.099 | n/a | 5 inaccurate | as in [#180](https://github.com/atinfinity/glim_localization/pull/180) |

- **X2 CPU node: pass** (5 of 5 shipped QoS, 3 of 3 reliable, no reliable run with a missing cloud).
- **X2 GPU node: shipped-QoS half met, reliable half not run (D1).** Peak GPU memory of the node 254 MiB (251 to 257). [#180](https://github.com/atinfinity/glim_localization/pull/180) published no GPU memory for the default in this world, so there is no node ratio.
- Every run reads "holds" by rule v1, and none is silent. "inaccurate" is the 0.1 m limit of `pass` in `compare_methods.py`, as for NDT in [#180](https://github.com/atinfinity/glim_localization/pull/180).

**Verdict and wording** (the table of the plan, fixed before the runs):
- CPU replay and CPU node pass: "the option holds the control on the CPU odometry, replay and node".
- GPU replay passes and the GPU node meets the shipped half: GPU note "usable with the GPU config, reliable runs not measured (D1)", with the memory figure.

The issue's host session item is met except the 3 reliable GPU runs.

## P6: the default on the GPU replay of the control

| Cell | K | K_B | Worst max \|e_x\| B [m] | e_x end A [m] | Spread [m] | Median pre + odo [ms] |
|---|---|---|---|---|---|---|
| default GPU T1 | 0 of 10 | 0 of 10 | 77.97 | +1.093 to +1.466 | 0.373 | 11.45 |
| default GPU T2 | 1 of 10 | 0 of 10 | 71.98 | +1.070 to +1.435 | 0.365 | 9.03 (flagged) |

The default fails the control on the GPU odometry too, as on the CPU.

## Plain corridor (`corr`), reported, not judged

**Replay** (P5), X2:

| Cell | K | K_B | Worst max \|e_x\| B [m] | e_x end A [m] | Spread [m] | Median pre + odo [ms] |
|---|---|---|---|---|---|---|
| X2 CPU T1 | 0 of 10 | 0 of 10 | 21.33 | -2.871 to -1.439 | 1.432 | 20.60 |
| X2 CPU T2 | 0 of 10 | 0 of 10 | 18.48 | -2.871 to -1.718 | 1.152 | 18.41 (flagged) |
| X2 GPU T1 | 0 of 10 | 0 of 10 | 14.94 | -2.628 to -1.450 | 1.178 | 11.62 (flagged) |
| X2 GPU T2 | 1 of 10 | 0 of 10 | 9.58 | -2.501 to -1.675 | 0.825 | 9.40 (flagged) |

**Node** (P3): no run counts. Every run reads "drifts", and `compare_methods.py` gives `diverged` for all 20.
- `glim` 0 of 5 and `glim_gpu` 0 of 5 recover in C.
- `glim_r` recovers in C in runs 3 and 5 (run 3 is a judged run), with max |e_x| over B of 4.44 and 5.26 m, so neither counts.
- NDT with IMU: 0 of 3 (0 of 5).
- The X2 runs start to drift at t about 38 s, x about 58 m; NDT at x 114.5 m.

## The LOST replay

P5, X2 GPU T1, k18: the replay stopped LOST at the frame of 123.4 s (exit 1, attempt 1), after 1216 poses. By the replay rule of the plan a LOST replay counts in N and not in K; it is not a kill, so it was not rerun. Its max |e_x| over B (14.94 m) is the worst of the cell. It is in the plain world, so it changes no verdict.

## Timing flags

A timing column whose replays started above a 1 min load of 2.0 is flagged (load is not a void condition for K):
- P2 X2 CPU T2: k18 (2.68), k19 (2.30);
- P5 X2 CPU T2: k20; X2 GPU T1: k11; X2 GPU T2: k16, k18, k19, k20 (2.03 to 2.21);
- P6 default GPU T2: k16 to k20 (2.02 to 2.24).

At most 5 of the 10 replays of a cell are flagged. The flagged times are kept in the medians, not dropped.

## Predictions (written before the runs)

| Prediction | Result | Held |
|---|---|---|
| Control replay CPU: K_B 10 of 10, worst max B <= 0.2 m, spread <= 0.02 m, time 0.9x to 1.1x | 10 and 10, 0.13 m, 0.007 and 0.004 m, 1.03x and 0.98x | held |
| Control replay GPU: K_B >= 9 of 10, spread <= 0.05 m, time <= 1.2x, GPU memory <= 1.5x | 10 and 10, 0.007 and 0.005 m, 1.06x and 1.07x, 1.20x (tiles) | held |
| Control node X2 CPU: 5 of 5 shipped, 3 of 3 reliable | 5 of 5, 3 of 3 | held |
| Control node X2 GPU: at least 4 of 5 shipped | 5 of 5 | held |
| Control NDT: 3 of 3 hold, max B 0.09 to 0.11 m | 3 of 3, 0.099 m | held |
| Plain: K_B 0 of 10 in every X2 cell | 0 of 10 in all four | held |
| Plain: no node run recovers | `glim_r` runs 3 and 5 recover in C (neither counts) | **broken** |
| Plain: NDT 0 of 3 | 0 of 3 | held |
| P6: K_B <= 3 of 10 in both cells | 0 and 0 of 10 | held |

The rotation predictions are read with its results in [#145](https://github.com/atinfinity/glim_localization/issues/145).

## Deviations

- **D1** (known before the runs, from the plan): the issue asks for 3 reliable GPU node runs. The reliable arm exists for the CPU odometry only (`ros_config.py` refuses `--arm` with `--gpu`), and no script was patched on the host. So the GPU node arm has no reliable runs, and its verdict can only be "fails" or "shipped-QoS half met, reliable half not run".
- **D2**: one idle container of the owner was declared as expected before the session (`SIM_BENCH_EXPECTED_CONTAINERS`), as in [#180](https://github.com/atinfinity/glim_localization/pull/180). The plan named a second one, a transient container of other work that had stopped by then, so the declared list was amended to the one. A first attempt (21:19 to 21:22) found an undeclared container and a load of 3.9 and stopped before any host write or run; the owner stopped that work.
- **D3** (owner-approved): the first-look recording of the rotation world was gone, so it was recorded again on the host with the first-look settings, and `check_data.py` passed. It concerns [#145](https://github.com/atinfinity/glim_localization/issues/145) only.
- **D4**: compose could not create its network (Docker's address pools were used up by older networks). No network was removed; the executor created the project's network with compose labels so that compose reused it. Every run is in one container with `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, so the network does not enter a run.
- **D5**: a bug in the session driver (a loop variable without `local` in a shell helper) made the first P1 call `sim_benchmark.sh` with the wrong world, which refused at its own precondition before any restamp, build or run. No P1 run existed and no result was seen. The driver was stopped after P2 (unaffected), fixed, and a second driver ran P1, P3, P4, P5 and P6. So the order became P2, P1, P3 to P6. We treat it as a non-run, not a rerun, since P1 had no run (decided at 22:04, before any result was read). The driver itself marked this non-run void (no `host.json`). Under the literal rule (plan section 4), the P1 that ran is its single rerun, and it was valid. Either reading gives the same numbers.
- **D6**: G2 evidence form. The replay log does not print the module file name, so the GPU odometry is shown by the GPU map tiles line (printed only by the GPU map path) and the effective backend `gpu` in `replay_args.json`, and the resolutions by its effective list, not by a log line. Checked before any judged result was read.
- Procedure, no line changed: the host checkout was cloned from GitHub at `2ccdc76` (it also holds [#192](https://github.com/atinfinity/glim_localization/pull/192), the docs of step 2 only); the replay datasets were made on the host with `scripts/bag_to_replay.py` (the control dataset is byte-identical to the Mac's); the G3 smoke script was hardened before it ran.

## Open

- A reliable arm for the GPU odometry in `ros_config.py` and a window to run it would complete the GPU node line. Whether that is worth a PR is the owner's call, asked on [#187](https://github.com/atinfinity/glim_localization/issues/187).
- Whether X2 can become a default needs its own pre-registered check ([yaw search entry](2026-12-03-yaw-search-map-levels.md)).
- The yard and room gates of step 2 were CPU only; X2 on the GPU odometry is measured in the corridor worlds only.

## Files

Logs, run outputs, readings and the frozen plan stay outside the repository. No bag and no map is committed.
