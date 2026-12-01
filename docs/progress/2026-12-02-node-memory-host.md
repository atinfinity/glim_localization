# Node memory over one hour, the host results ([#146](https://github.com/atinfinity/glim_localization/issues/146))

- **Why**: the [tooling entry](2026-12-02-node-memory.md) fixed the rule and the predictions before any run and left the results open. This entry holds them. The Mac pilot was invalid, so both runs were made on the benchmark host.
- **Setup**: code at `dfd0832` (main after the tooling PR). Node, recorder and `ros2 bag play` in one container, rate 1.0, `bench_run.sh glim` unchanged, `ROS_DOMAIN_ID` 42 and localhost discovery. One hour of the simulated yard loop (36001 clouds at 10 Hz, 720001 IMU samples, the data check passed). One run, one machine, one world.
- **Images were not built.** On the host the shared simulation image is not ours, so the three lines of the wrapper that name the repository root, build the simulation image and pull images were replaced (the repository root, no build, `--pull never`); the images already on the host were used as they are (the run log says so). Nothing else of the wrapper was changed. The names and tags of the images on the host are not recorded here.
- **The pilot's source** was the stored 600 s bag of an earlier run, copied from the Mac to the host; the sha256 of every copied file was checked against the original (all equal; the check is not in the stored logs).
- **The Mac pilot was invalid** by the gate fixed before it: 2712 of 3001 scans had a pose (90.4 %, gate 95 %). The node received 2712 clouds (final diagnostics entry, `missing_by_stamp` 288) and the recorder got 3001 of 3001 on the same bag, so the clouds were lost before the node. Its 891.4 MiB maximum RSS is not a result by the rule. It is not mixed with the numbers below.
- **Session**: no foreign container before and after; the 1 minute load was 0.16 at the start of the pilot and 1.01 at the start of the hour, 0.96 before and 0.85 after the hour. Every number below is recomputed from the files of the run (the stored `node_memory.json` of both runs equals a new judging of the same files).

## Pilot (300 s, one block)

Outcome `pilot_pass`. 2907 of 3001 scans have a pose (96.87 %), p95 latency 45.5 ms, no LOST, maximum RSS 904.5 MiB, ATE max 7.4 mm and 0.053 deg. It ran 04:25 to 04:37 (host local time).

## Hour (six blocks of 600 s)

Outcome **bounded**, exit 0; 04:37 to 06:15 (5879 s in all: 590 s of simulation at 6.1 times real time, 3600 s of the node, and the rest, about 1690 s, for the build, conversion, map, data check, restamp and judging). No LOST, node not exited, ATE max 7.9 mm and 0.060 deg (35105 poses evaluated, rmse 3.4 mm).

| Block (data min) | Scans | With a pose | Share | Max RSS [MiB] | Median RSS [MiB] | p95 [ms] |
|---|---|---|---|---|---|---|
| 0 to 10 | 6001 | 5884 | 98.05 % | 915.5 | 904.6 | 44.9 |
| 10 to 20 | 6000 | 5880 | 98.00 % | 917.8 | 905.6 | 45.2 |
| 20 to 30 | 6000 | 5896 | 98.27 % | 920.2 | 905.7 | 44.8 |
| 30 to 40 | 6000 | 5847 | 97.45 % | 909.1 | 905.7 | 44.7 |
| 40 to 50 | 6000 | 5746 | **95.77 %** | 924.7 | 905.7 | 44.7 |
| 50 to 60 | 6000 | 5852 | 97.53 % | 919.1 | 905.7 | 44.7 |

- **Received share**: 35105 of 36001 scans have a pose (97.51 %); 896 clouds were not received by the node (`missing_by_stamp` 895, plus scan 0, which no stamp gap can show). That is 2.49 % over the hour.
- **Block 5 of 6 (40 to 50 min) is close to the gate**: 5746 of 6000 is 95.77 % against the 95 % gate, 46 scans above the limit (254 without a pose, 4.23 %; the other blocks have 1.7 to 2.6 %). It passed; 47 more lost clouds in that block and the run would have been invalid. Why that block lost more is not known and was not looked into.
- **Memory**: after about 6 min the node's RSS sits at 905.6 to 905.7 MiB in every block (the per-second median); the block maximum comes from excursions of 5 to 26 s (28 of them after 6 min) to at most 19 MiB above that level. The last one is cut by the end of the run, so the hour does not end at the level. The recorder's high-water mark (`VmHWM`) of the node is 945020 kB (922.9 MiB), 1.8 MiB below the highest sample (924.7 MiB); why the two differ was not looked into, and the rule uses the samples. The first minutes are not flat (817 MiB at 10 s, 866 MiB at 1 min, 905 MiB at 5 min).
- **Latency**: p95 44.7 to 45.2 ms per block. This is about twice the 21.8 ms of the Mac pilot. Nothing here explains it: the two machines, the odometry threads and the images were not compared, and no claim is made about the cause.

## The predictions, one by one

| Prediction (fixed before the run) | Measured | |
|---|---|---|
| bounded | bounded; the last block is 0.38 % above the first and 3 of 5 steps are up | held |
| block maxima between 800 and 1000 MiB | 909.1 to 924.7 MiB | held |
| the last within 5 % of the first | +0.38 % (919.1 against 915.5 MiB) | held |
| a line through the six maxima below 5 MiB per block | least squares 0.78 MiB per block | held |
| lost clouds 1 to 5 % as on the host | 2.49 % over the hour, 1.73 to 4.23 % per block | held |
| the node's level within 100 MiB of the replay's (911 to 924 MiB) | block maxima 909.1 to 924.7 MiB | held |

The two held ones that stand closest to their limit are the pose share of block 5 of 6 (against the gate, above) and the 1 to 5 % range (4.23 % in that block). Nothing was missed.

## What this does and does not show

- One hour, on one machine, with one world and one path, one run. A bounded hour does not show that the RSS is bounded over longer runs or on other maps.
- The rule sees a creep above about 10 % over the hour, not one of a few MiB per 10 min: the line has 0.78 MiB per block, but six block maxima that move by 15 MiB between each other cannot exclude a smaller trend.
- What the memory consists of (map, smoother, allocator) was not measured. The "grows" branch with `MALLOC_ARENA_MAX=1` was not needed and not run.
- Two figures (the node RSS over time with the six block maxima, and the share of scans without a pose per block) were made from these files and are not committed.
