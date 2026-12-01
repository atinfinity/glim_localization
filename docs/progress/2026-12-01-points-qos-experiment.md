# Second scan loss experiment: `points_qos` and the shared memory segment ([#129](https://github.com/atinfinity/glim_localization/issues/129))

The [first experiment](2026-12-01-gpu-benchmark.md#scan-loss-experiment) showed that the R2 node loses scans before its callback in the benchmark. This entry is the second one: which setting the loss follows.

## Change

Documentation only: the result below, a paragraph on `points_qos` in [ros2.md](../ros2.md), one line in [benchmark.md](../benchmark.md). No default changes: `points_qos` stays `{ "profile": "sensor_data" }` (best effort, depth 5).

## Decisions

**After the first experiment, before the second.** The first one had these arms, all with the CPU odometry, 3 runs each, missing of 601 clouds:
- A, as shipped (best effort, depth 5): 9, 10, 76.
- B, best effort, depth 100: 14, 23, 13.
- C, reliable, depth 100: 0, 0, 0.
- D, as A in the CUDA image: 30, 26, 24.

C changed reliability and depth together, and the transport was not looked at. Decided then:
- Separate the two (E: reliable with depth 5) and look at the Fast DDS transport. The rows of the benchmark keep the shipped QoS, whatever the result.
- An arm F with `/dev/shm` at 2 GB was planned and dropped before any run: the check of the settings showed about 2.4 of 64 MiB in use, and the Fast DDS segments keep their size (549,408 bytes) with the larger `/dev/shm`. One cloud is 1,048,753 bytes.
- The arm without shared memory was first planned under `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` with `FASTDDS_DEFAULT_PROFILES_FILE`. The check showed that it would have done nothing: the Fast DDS of the image (2.14.7) knows only `FASTRTPS_DEFAULT_PROFILES_FILE`, and the transports of a profile are ignored under `LOCALHOST`. G and S therefore use `SYSTEM_DEFAULT`, with H as their control, and S (a larger segment) was added.
- No loss data of these arms had been seen when the arms and readings were fixed.

**Arms**, 3 runs each, 15 runs, order rotated per round (A E H G S, E H G S A, H G S A E), no rerun, one look at the end:

| Arm | Discovery range | Fast DDS profile | Cloud subscription | Control |
| --- | --- | --- | --- | --- |
| A | `LOCALHOST` | none | best effort, depth 5 (as shipped) | |
| E | `LOCALHOST` | none | reliable, depth 5 | A |
| H | `SYSTEM_DEFAULT` | none | as A | A |
| G | `SYSTEM_DEFAULT` | UDPv4 only | as A | H |
| S | `SYSTEM_DEFAULT` | UDPv4 and shared memory with a 16 MiB segment | as A | H |

The profile of S (the elements inside `<profiles>`), given to every process of the container by `FASTRTPS_DEFAULT_PROFILES_FILE`:

```xml
<transport_descriptors>
  <transport_descriptor><transport_id>udp4</transport_id><type>UDPv4</type></transport_descriptor>
  <transport_descriptor>
    <transport_id>shm</transport_id><type>SHM</type><segment_size>16777216</segment_size>
  </transport_descriptor>
</transport_descriptors>
<participant profile_name="shm16m" is_default_profile="true">
  <rtps>
    <userTransports><transport_id>udp4</transport_id><transport_id>shm</transport_id></userTransports>
    <useBuiltinTransports>false</useBuiltinTransports>
  </rtps>
</participant>
```

G is the same with the `udp4` transport only.

**Readings, fixed before.** Missing is 601 minus the clouds the node received. Clean: at most 1 missing in all three runs. Lossy: at least 5 in at least two of three. Anything between is unclear and documents nothing.
- The session is void if A is not lossy, or with a foreign container or a load above the limit (1 minute load below 1.0 at the start of a run, waited for up to 5 min).
- E clean: reliability is the factor and depth is not. E not clean: depth matters too, no QoS advice.
- H lossy: the discovery range is not the factor, and G and S can be read. H clean or unclear: they cannot.
- With H lossy: S clean, a cloud larger than the segment is the cause in the shared memory transport; G clean, the loss is in that transport. Both clean: the default segment size is the cause, S is the setting to name and G the cross-check. G clean and S not: shared memory itself. Neither: not the transport kind.
- Latency and the cloud at stamp 0.0 are recorded, not judged.
- Documented may be: E clean, that `reliability: reliable` received every cloud; S or G clean, the profile as an option with its conditions; otherwise the numbers only. Three runs name a direction, not a rate.

## Verification

Where: the amd64 host of the benchmark (16 CPUs, `schedutil`), CPU image, CPU odometry, commit `19d0905`, the recording of the first experiment (the same hash in all arms), one container, `ros2 bag play` at 1x with the reliable player QoS of the benchmark. 2026-12-01, 12:42:44 to 13:07:35 JST.

The settings were checked outside the measured runs, without looking at the loss:
- The effective QoS of each subscription: E reliable and depth 5, the other four best effort and depth 5.
- The segment files with the node, the recorder and the player: 3 of 549,408 bytes in H (A and E also had that size, with the node, the player and the ROS daemon); 3 of 17,564,192 bytes in S; none in G.

The output of these checks (the QoS of each arm, the segment files, the `/dev/shm` figures, the size of a cloud, the case with a fourth participant) was read during the session and not archived with the run data; only the scripts were kept.

Conditions: load 0.33 to 0.99 at the start of the runs; 0 remote clients before, at the start of each run and after; GPU 0 % before and after; 15 containers created, started and removed, all of them the experiment's. The compose network was a bridge of its own without published ports, host `mc_forwarding` 0, `ROS_DOMAIN_ID` 42 in all arms.

| Run | Load before (1 min) | Received | Missing of 601 | First stamp [s] | p95 latency [ms] | Loopback [MB] |
| --- | --- | --- | --- | --- | --- | --- |
| A1 | 0.50 | 581 | 20 | 0.1 | 330 | 3 |
| E1 | 0.96 | 601 | 0 | 0.0 | 365 | 3 |
| H1 | 0.98 | 599 | 2 | 0.1 | 345 | 0 |
| G1 | 0.33 | 600 | 1 | 0.1 | 369 | 1274 |
| S1 | 0.99 | 601 | 0 | 0.0 | 327 | 0 |
| E2 | 0.93 | 601 | 0 | 0.0 | 364 | 3 |
| H2 | 0.95 | 586 | 15 | 0.1 | 308 | 0 |
| G2 | 0.96 | 600 | 1 | 0.1 | 352 | 1273 |
| S2 | 0.92 | 601 | 0 | 0.0 | 365 | 0 |
| A2 | 0.95 | 554 | 47 | 0.1 | 195 | 3 |
| H3 | 0.94 | 588 | 13 | 0.1 | 298 | 0 |
| G3 | 0.82 | 600 | 1 | 0.1 | 350 | 1272 |
| S3 | 0.35 | 601 | 0 | 0.0 | 339 | 0 |
| A3 | 0.50 | 567 | 34 | 0.1 | 275 | 3 |
| E3 | 0.98 | 601 | 0 | 0.0 | 374 | 3 |

In the order of the runs. In all 15 the recorder got 601 clouds and the node 12001 IMU samples, the clouds received equal the poses, the drop counters and the TF lookup failures are 0, and the exit code is 0. Loopback is the bytes received on `lo` in the container over the whole run. The median latency is 39 to 41 ms in every run. The percentiles are the linear ones of `compare_methods.py`.

**Reading by the rules:**
- A lossy (20, 47, 34): the session is valid.
- E clean (0, 0, 0): reliability is the factor, depth is not.
- H lossy (2, 15, 13): the discovery range is not the factor, G and S can be read.
- S clean (0, 0, 0) and G clean (1, 1, 1): the rule's reading is that the default segment size is the cause, with S as the setting to name and G as the cross-check. Confounder: S and G also replace the built-in transports, and no arm ran that with the default segment (limit 3).
- Recorded: p95 of E 365, 364, 374 beside A 330, 195, 275; of S 327, 365, 339 and G 369, 352, 350 beside H 345, 308, 298. The cloud at stamp 0.0 arrives in every run of E and S, and in none of A, H and G; in G it is the only missing one.

**Limits, and what does not fit:**
1. H1 lost only 2, so H is lossy on exactly two runs. H lost 30 in total and A 101: a smaller effect of the discovery range is not excluded.
2. G is clean although the cloud travels in UDP fragments. The UDP counters of its containers show 46, 28 and 24 receive buffer errors. Which socket dropped them, and why G always loses the first cloud, is not known.
3. S and G also replace the built-in transports (`useBuiltinTransports` false), and no arm ran the same profile with the default segment: S against H is not the segment size alone. S also does not separate "one cloud is larger than the segment" from "the segment holds too few clouds in flight": 16 MiB holds about 16 clouds, and one size was tested.
4. Three 16 MiB segments take about 50 of the 64 MiB of Docker's default `/dev/shm`. In a check with a fourth participant (the ROS daemon) the player had no segment, and its clouds went over loopback UDP (86 MB in 8 s). A larger `--shm-size` with S, or a smaller segment, was not tested. In the runs of S the loopback traffic shows no fallback; the segment files were not looked at during the runs.
5. p95 is over the received scans, so it is not comparable across loss levels: in A, the runs with more loss have the lower p95 (A2 the lowest). The difference of E and A is not the price of reliable alone.
6. One host, one container, `ros2 bag play`, one recording, three runs per arm.

## Open

- The size of the segment that is enough, the cloud against the number in flight, and `--shm-size`: not tested. [#129](https://github.com/atinfinity/glim_localization/issues/129) also covers the received count in the benchmark results.
- A real LiDAR driver and a publisher on another host were not run.
