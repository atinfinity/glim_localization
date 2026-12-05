# Odyssey Tunnel: no usable map, gate M failed on both map runs ([#5](https://github.com/atinfinity/glim_localization/issues/5))

- **Change**: none in the code. This entry records the outcome of the Tunnel route of the independent-traversal evaluation, run by the rule that was posted on #5 before any run ([rule](https://github.com/atinfinity/glim_localization/issues/5#issuecomment-7427913653)) with the scripts of [#226](https://github.com/atinfinity/glim_localization/pull/226) and [#227](https://github.com/atinfinity/glim_localization/pull/227) at `9282caedaf953268576c4acdf8831d8588fa100a`.
- **Data** (not committed): [Odyssey](https://odyssey.uni-goettingen.de/), [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/), [arXiv:2512.14428](https://arxiv.org/abs/2512.14428) (Kurda, Steuernagel, Jung, Baum), route Tunnel. Tunnel2 is the query; Tunnel1 (about 144 days earlier) is the map, and Tunnel3 (the same day as Tunnel2) is the fallback map, in an order frozen by the rule.

  | | Tunnel1 (map) | Tunnel2 (query) | Tunnel3 (fallback map) |
  |---|---:|---:|---:|
  | archive size [bytes] | 19929642636 | 3367944096 | 11053886452 |
  | SHA-256 of the archive | `ca7af1a9cad09f4f50e6225f84324e1a2c044b4366f6f41f5b662ae3c461a773` | `d967700c117963413f9b21790c464d1c072276aab478aa7be591b1a25f9541df` | `0a3bb28a497bab967933cc6c68383b4ec81c21f2df340960079c44438d16fc6e` |
  | LiDAR frames converted (none missing or empty) | 4591 | 783 | 2570 |

- **Rule (gate M, before any localization run)**: after a rigid fit of the map run's GLIM trajectory to its reference, every map pose on the query route must be within 1.0 m of the reference, and the query route must be covered. A mapper crash, out-of-memory kill or `failed: true` fails the gate too. If Tunnel1 fails, Tunnel3 is tried with the query cut at 62.2 s (`--query-to 1761298236.35`); if both fail, nothing is run and #5 records that Tunnel gave no usable map.
- **Verification** (Docker limited to 8 GB on an arm64 Mac, mapper alone, shipped mapping config, `MAP_ONLY=1` of `scripts/odyssey_eval.sh`):

  | | Tunnel1 | Tunnel3 |
  |---|---:|---:|
  | mapper | 4591 frames, 43 submaps, `failed: false` | 2570 frames, 67 submaps, `failed: false` |
  | time, peak RSS | 135.5 s, 1.43 GB | 71.5 s, 2.74 GB |
  | poses selected (on the query route) | 4505 of 4559 | 2470 of 2538 |
  | median, p95, max error | 22.841 m, 29.506 m, 29.674 m | 0.194 m, 0.927 m, 1.130 m |
  | coverage | ok | ok |
  | gate M | **fails** | **fails** |

  Gate output, Tunnel1: `selected 4505 of 4559, max 29.674 m at stamp 1748860518.200171, median 22.841 m, p95 29.506 m, coverage ok`. Tunnel3: `selected 2470 of 2538, max 1.130 m at stamp 1761298652.899960, median 0.194 m, p95 0.927 m, coverage ok`. Posted on #5: [Tunnel1](https://github.com/atinfinity/glim_localization/issues/5#issuecomment-7428094851), [Tunnel3](https://github.com/atinfinity/glim_localization/issues/5#issuecomment-7428166378).

  > [!IMPORTANT]
  > Tunnel3 missed the line narrowly (1.130 m against 1.0 m). The line was not moved after the result: by the rule, no localization run, sweep or yaw search was made on Tunnel. The rule's criteria S and S_in, its yaw-search rows at `out` and all five of its predictions are untested: neither failed nor held.

- **Observations** (checks of the map trajectories only, not part of the rule):
  - **Tunnel1: the tunnel is shortened by about 25 %.** Lengths over the reference poses paired with the GLIM poses (GLIM starts 3.1 s after the reference; the whole reference run is 408.7 m): GLIM 365.8 m against 403.1 m. Inside the tunnel (123 s to 319 s of Tunnel1, 125 s of it standing in stop-and-go traffic) GLIM covers 114.3 m against 151.8 m; before the tunnel 136.6 m against 136.3 m, after it 114.4 m against 114.6 m. All of the lost length is inside the tunnel. The maximum error, 29.674 m, is at 69.1 s, before the tunnel. A rigid fit cannot absorb a shortened section, hence the large error along the whole run. This is GLIM mapping, not localization, but it is the same weakness along a corridor as in [Status and limitations](../status.md) (long plain corridors).
  - **Tunnel3: the length is kept** (383.6 m against 384.9 m over the paired reference poses). The 95 poses above 1.0 m are all between 12.1 s and 21.5 s of Tunnel3, with the maximum at 20.7 s; from 60 s to the end the maximum is 0.41 m.
  - The reference is inertial inside the tunnel: its sigma is up to 0.18 m in Tunnel1 and, over the whole of Tunnel3, up to 0.136, 0.144 and 0.135 m per axis, by the filter's own figures, not verified. Map errors below that are not resolved, so whether the Tunnel3 excess comes from the map or from the inertial reference is not established.
- **Decisions**:
  - Nothing from these gate results is reused to pick a pass line.
  - Trimming the first 22 s of Tunnel3 and running the gate again was considered and rejected: the interval is known only from the failed gate's output, so it would be a rescue after the result, not a rule. Tunnel is not reused for #5 under any rule.
  - What #5 does next is a new decision with its own rule, posted on #5 before any run.
- **Open**: the next real-data route of [#5](https://github.com/atinfinity/glim_localization/issues/5); the map-form arms of [#223](https://github.com/atinfinity/glim_localization/issues/223) on real data wait for it.
