# Local map retry: the rule and the tooling ([#310](https://github.com/atinfinity/glim_localization/issues/310))

- **Rule**: posted on the issue before any run ([comment](https://github.com/atinfinity/glim_localization/issues/310#issuecomment-7504223828)). The #229 verdict stands. This issue tests option 1 with a coarser overview: `publish_map: true`, `map_cloud_voxel: 3.0` and `publish_local_map: true`.
  - **The overview option**: each choice and its reason.
    - A larger limit for the latched `~/map` message is rejected. Any number above the 6 474 097 bytes of #229 would be chosen from the known result.
    - A size cap is rejected here. It is new product code and changes the overview on every map, so it is left to a follow-up.
    - 3.0 m, not 2.5 m: the predicted margins on map M are 44 % against 19 %.
  - **Pass lines**: lines 1 to 3 and the build time are the #229 lines, unchanged. Line 4 is now split by topic: every `~/map` message and every `~/local_map` message a viewer received in an option 1 run must be at most 5 000 000 serialized bytes.
    - `~/map` has 9 messages: 3 route runs, 3 node-static runs and 3 yard B runs.
    - `~/local_map` comes from the route and yard B runs.
  - **Prediction for `~/map` on map M**: 232 268 points and 2 787 325 bytes.
    - The model is the map generator itself. The ground at z = 0 fills two voxel layers, which is the factor of 2 the #229 prediction lacked. Each wall fills one or two voxel columns.
    - The same count reproduces both #229 measurements: about 539 480 points at 2.0 m (measured 539 499) and about 5.746 M at 0.5 m (measured 5 745 049).
    - A message is 12 bytes per point plus 109 bytes.
  - **Host**: amd64, i7-9800X, CPU build. Every number is measured again on this host, and nothing is carried over from the #229 Mac.
- **Tooling** (this change):
  - `scripts/local_map_measure.sh`: option 1 and yard B set `map_cloud_voxel` to 3.0, through one variable `overview_voxel`. The yard name in `--print` becomes `yard310`.
  - `scripts/local_map_verdict.py`:
    - option 1 expects 3.0 m;
    - line 4 is printed as three lines: `4 build`, `4 ~/map` and `4 ~/local_map`, each naming the run of its largest value;
    - the node-static option 1 and yard B configs must show `map_cloud_voxel` 3.0, or the run is invalid;
    - exactly 9 option 1 `~/map` messages are required;
    - a yard B viewer needs exactly one `~/map` message.

    The verdict of #229 is this script as of `17a9c22`. A root of those runs (option 1 at 2.0 m) is invalid under the new script.
- **Tests**:
  - the `~/map` boundary at 5 000 000 / 5 000 001 bytes in a route, a node-static and a yard B run, each failing only `4 ~/map`;
  - the `~/local_map` boundary in a route and a yard B run;
  - a large `~/map` message of today and a large option 2 `~/local_map` message are not judged;
  - option 1 at 2.0 m is invalid on the route, and a node-static or yard B config at 2.0 m, without the key, or missing is invalid;
  - a yard B run without its `~/map` message is invalid;
  - `--print` shows 3.0 m for option 1 and B, and 0.5 m for today and C.
- **Open**: the runs. They wait for a quiet host (the #272 and #273 sessions first), at a clean checkout of the merged commit with its own compose project.
