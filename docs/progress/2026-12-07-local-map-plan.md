# Local map publisher: plan, rule and predictions ([#229](https://github.com/atinfinity/glim_localization/issues/229))

- **Change**: this entry fixes the rule for a default change, the pass lines and the predictions of the opt-in `~/local_map` publisher before any code is measured. They are copied unchanged from the [design comment on the issue](https://github.com/atinfinity/glim_localization/issues/229#issuecomment-7428722778). The defaults do not change in this work.
- **Decisions**: one `LocalMapPublisher` serves both options. A radius of its own over the loaded map (`MapManager::query`, whole tiles, no per-point crop); a worker thread does the query, the voxel build and `publish()`, and the odometry thread only hands over the pose (lock, copy, notify). Published only while the topic has a subscriber, reliable, volatile, depth 1, republished once when a subscriber joins.

| | `publish_map` | `map_cloud_voxel` | `publish_local_map` |
|---|---|---|---|
| Today (default, unchanged) | true | 0.5 | false |
| Option 1: overview + local | true | 2.0 | true |
| Option 2: local only | false | - | true |

## Rule for a default change (fixed now, before any run)

The default becomes option 1 only if all of the following hold on map M below. Otherwise the default stays, and options 1 and 2 are documented as opt-in. Option 2 is never the default, because a viewer would lose the overview.

1. Points held by a viewer (latched overview plus the newest local cloud), maximum over the route: at most 25 % of today's.
2. Peak RSS of the node: not above today's (3 runs each, medians compared).
3. Odometry time per frame: median and p95 within 5 % of `publish_map: false`, or within the spread of 3 repeats if that is larger.
4. Local cloud build time: p95 at most 200 ms. Each message: at most 5 MB.

**Data**: map M is made with `scripts/make_synthetic_cloud.py --points 10000000 --size 1000` and compiled with `map_compiler`. It is generated, not committed, and not run in CI. If the node's peak RSS exceeds 5 GB, 5 million points and 700 m are used instead, decided before the measured runs. The route is fixed: a straight 800 m line at 2 m/s, then 60 s standing, as scripted poses (the synthetic cloud has no scans). The odometry time per frame is measured on the Gazebo yard run instead (3 repeats), with a stress setting (`local_map_update_distance` 0.5, `local_map_min_period` 0.1) and a subscriber attached. RViz drawing cost is not measured headless; the number of points received stands in for it.

## Predictions

| Quantity | Today | Option 1 | Option 2 |
|---|---|---|---|
| `~/map` points / size | 3.4-4.2 M / 41-50 MB | 0.25-0.35 M / 3-4 MB | none |
| `~/local_map` points / size | - | at most 150 k / 1.8 MB | same |
| Points held by a viewer, max | 3.4-4.2 M | at most 0.5 M (about 12 %) | at most 150 k (about 4 %) |
| Peak RSS over `publish_map: false` | +200 to +300 MB | at most +40 MB | at most +20 MB |
| Local build time p95 | - | 20-60 ms | same |
| Publishes on the route / standing | 1 / 0 | at most 160 (expected 20-40) / 0 | same |
| Odometry time per frame | baseline | within noise | within noise |

## PRs

1. `docs`: this entry.
2. `feat(ros)`: `LocalMapPublisher` and its tests (trigger logic without ROS: distance gate, tile-set change, period cap, first pose, new subscriber, no subscriber; one rclcpp test for QoS and a late subscriber; a test that the pose hand-over does not block). Not wired yet. This PR (part of [#229](https://github.com/atinfinity/glim_localization/issues/229)).
3. `feat(ros)`: wiring in both front ends, config, RViz, the R1 remap, docs and a launch test.
4. `test`/`docs`: measurement script, then the results entry.
5. Only if the rule passes: the default change, alone.

## Open

- The exact place in each front end where the pose is handed over, the node memory with the 10M-point map, and anything on a GPU host are not verified.
