# The yaw search at 8 start stamps of an InnerCity drive ([#210](https://github.com/atinfinity/glim_localization/issues/210))

- **Change**: docs only. Item 3 of [#210](https://github.com/atinfinity/glim_localization/issues/210) asks whether the shipped yaw search rejects the right pose on a second real drive, as it did on the OS1-128 tail ([earlier entry](2026-12-05-yaw-search-start-stamps.md)). This entry records 26 runs on the InnerCity map of [#5](https://github.com/atinfinity/glim_localization/issues/5) ([entry](2026-12-07-odyssey-innercity.md)). No code, config or default changes.
- **Rule**: the [frozen rule](https://github.com/atinfinity/glim_localization/issues/210#issuecomment-7482445156) was posted before any run. Nothing in it moved after a result. It fixes:
  - the 8 grid stamps g1 to g8, over the moving frames of window W;
  - the runs per stamp;
  - a gate that repeats the [#5](https://github.com/atinfinity/glim_localization/issues/5) run at the window start;
  - the outcome rows O1, U, O2 and O3, and three predictions.

  The rule also chose 8 held-out stamps; they were not run.

## Setup

- Commit `bb9a852` with a clean tree. This is the commit of the [#5](https://github.com/atinfinity/glim_localization/issues/5) sweep, and every `sweep_meta.json` (w and g1 to g8) records it with `dirty: false`.
- The same build volume and the same `ghcr.io/atinfinity/glim_localization:4dd22d7a…-arm64` image as the [#5](https://github.com/atinfinity/glim_localization/issues/5) sweep.
- Mac arm64 Docker, CPU, one container at a time.
- Map: the cached InnerCity1 map of [#5](https://github.com/atinfinity/glim_localization/issues/5), reused in every run. No sweep log has a `FAIL:` line.
- Query: InnerCity3. Every run ends at the end of W (`--end 1748867385.45`).
- Config: shipped config and threads, search keys as shipped (0.700 score threshold).
- "Right" means position error < 1.0 m and rotation error < 5 deg against the reference.

> [!NOTE]
> **The first gate attempt was void.** The container mounted the git worktree without its git directory, so `sweep_meta.json` recorded `"commit": "unknown"`. The other gate checks passed on that attempt (map reused, Gate E, `exact_search@w` ACCEPTED at 0.976).
> - Before the rerun, the cause was [posted on the issue](https://github.com/atinfinity/glim_localization/issues/210#issuecomment-7498404671).
> - The output of the void attempt was set aside, and step A ran again with the git directory mounted read-only.
> - No grid stamp was run before the second gate passed.

## Results

[Result comment](https://github.com/atinfinity/glim_localization/issues/210#issuecomment-7499427889).

**Gate (step A)**: passes.
- `exact_nosearch@w`: Gate E passes, 1411 of 1411 rows right, ATE rmse 0.2426 m.
- `exact_search@w`: ACCEPTED, 24 of 24 candidates, not truncated, score 0.976 (required band 0.966 to 0.986).

**Grid (steps B and C)**: 24 runs, all `completed` with exit 0, so no run is void. Every report exits 0, and Gate E passes at every stamp.

| Stamp | Start (s) | N | `r_first` | `r_tracked` | `exact_search` | `yaw90_search` | Classes, all 3 runs |
|---|---|---|---|---|---|---|---|
| g1 | 1748867248.35 | 1371 | 0.823 | 0.974 | ACCEPTED 0.973, yaw -0.22°, runner-up 0.125 | ACCEPTED 0.974, yaw -90.22° | right 1371/1371, LOST 0 |
| g2 | 1748867256.35 | 1291 | 0.840 | 0.926 | ACCEPTED 0.904, yaw -0.64°, runner-up 0.179 | ACCEPTED 0.904, yaw -90.64° | right 1291/1291, LOST 0 |
| g3 | 1748867264.35 | 1211 | 0.770 | 0.953 | ACCEPTED 0.953, yaw -0.18°, runner-up 0.221 | ACCEPTED 0.952, yaw -90.18° | right 1211/1211, LOST 0 |
| g4 | 1748867331.25 | 542 | 0.909 | 0.974 | ACCEPTED 0.951, yaw +0.33°, runner-up 0.281 | ACCEPTED 0.951, yaw -89.67° | right 542/542, LOST 0 |
| g5 | 1748867339.25 | 462 | 0.945 | 0.969 | ACCEPTED 0.951, yaw -0.16°, runner-up 0.350 | ACCEPTED 0.951, yaw -90.16° | right 462/462, LOST 0 |
| g6 | 1748867363.25 | 222 | 0.942 | 0.967 | ACCEPTED 0.967, yaw -0.20°, runner-up 0.278 | ACCEPTED 0.968, yaw -90.20° | right 222/222, LOST 0 |
| g7 | 1748867371.25 | 142 | 0.899 | 0.973 | ACCEPTED 0.924, yaw +0.03°, runner-up 0.217 | ACCEPTED 0.924, yaw -89.97° | right 142/142, LOST 0 |
| g8 | 1748867379.25 | 62 | 0.932 | 0.974 | ACCEPTED 0.950, yaw -0.02°, runner-up 0.242 | ACCEPTED 0.950, yaw -90.02° | right 62/62, LOST 0 |

How to read the table:
- **Search results**: every search evaluated 24 of 24 candidates, was not truncated, and gave reason `NONE`. The yaw is the offset the search applied to the start pose; `yaw90_search` starts 90° off. Its runner-up scores were within 0.003 of those of `exact_search`.
- **Classes**: from the `all:` line of each report, identical for the three runs at a stamp. DEGRADED, `between` and `wrong` are 0 everywhere.
- **Not in the table**: the reference speed per stamp is in the rule's stamp table, and the score gap to the runner-up is in the [result comment](https://github.com/atinfinity/glim_localization/issues/210#issuecomment-7499427889).
- **`r_first`** is the first estimated frame of the no-search start. **`r_tracked`** is the same frame in the [#5](https://github.com/atinfinity/glim_localization/issues/5) run that tracked from the start of W.

**Outcome: O2.**
- All 8 stamps are valid.
- No stamp was rejected "below 0.700", so O1 does not match. U does not match either, since all 8 stamps are valid.
- Both searches were accepted right at every stamp.

**Predictions**:
1. The gate reproduces: hit.
2. `exact_search` is accepted at 7 to 8 of 8 stamps: hit (8 of 8). The added clause "a rejection, if any, at g7 or g8" was not tested, because no stamp was rejected.
3. `yaw90_search` is accepted right wherever `exact_search` is: hit (8 of 8).

## What this cannot show

- One route, one day and one map, with the same sensor model as the OS1-128 sample.
- The 8 starts lie in three moving stretches and share the data after them, so they are not independent.
- Standing starts are not tested.
- At g8, "right" rests on 62 frames.
- No threshold can be read from these numbers. The lowest accepted score is 0.904, at g2.
- Times are not reported (shared host).

Side by side, as observations only (no cause is claimed):
- Here, the first-scan deficit (`r_tracked - r_first`) was up to 0.182 (g3), and every search score was at least 0.904.
- On the OS1-128 tail ([earlier entry](2026-12-05-yaw-search-start-stamps.md)), the only rejection (598.552 s, 0.485) came at a stamp where `r_tracked` itself was 0.783. The largest deficit there (0.288 at 618.550 s) was accepted at 0.727.

## Open

- Per O2, the owner decides whether [#210](https://github.com/atinfinity/glim_localization/issues/210) can end with the `docs/ros2.md` warning kept. The held-out stamps stay unused.
