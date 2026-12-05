# nav2_costmap_2d smoke test ([#235](https://github.com/atinfinity/glim_localization/issues/235))

- **Change**: `ros-jazzy-nav2-costmap-2d` (only this package, not `navigation2`) is installed in `docker/Dockerfile` and `docker/Dockerfile.cuda` in a new `RUN` after the robot_localization layer, with `--no-install-recommends` and a build-time `test -x` of `/opt/ros/jazzy/lib/nav2_costmap_2d/nav2_costmap_2d`. `docs/DEPENDENCIES.md` lists it (test only) and `package.xml` gets `<test_depend>nav2_costmap_2d</test_depend>`. `glim_localization_ros2/test/test_r2_costmap.py` (registered in `CMakeLists.txt` and `scripts/test_colcon.sh`) runs the real standalone costmap node next to the node in `external_odom` with `map_odom_transform_tolerance` 1.0 only, on the shared 12 s synthetic bag at rate 1.0. `test/costmap.yaml` is a rolling global costmap (frame `map`, base `base_link`, 20 m x 20 m, 0.1 m, sim time) with one obstacle layer marking `/points`; everything else is the Nav2 default (transform tolerance 0.3 s, filter tolerance 0.05 s). No product code changes.
- **Criteria** (frozen in [the issue comment](https://github.com/atinfinity/glim_localization/issues/235#issuecomment-7433077211), posted before anything was written, not changed after a run): C1 the costmap activates through its lifecycle within 60 s (from the request to ACTIVE); C2 a published costmap has at least one lethal cell (value 100); C3 after 3 s from the first pose no log line of any process contains `Message Filter dropping` or `Could not get robot pose`. Every deadline fails the test.
- **Harness**:
  - odom->base_link comes from the `tf_consumer_probe` of the TF consumer test (ground truth after a fixed offset), and a static transform puts the cloud frame `lidar` at `base_link` (the config has the identity for `T_base_imu` and `T_lidar_imu`).
  - The costmap blocks its activation until `map->base_link` exists, so the activation is requested before the bag plays and completes while it plays. Its obstacle layer subscribes to `/points` at that point, so only the node and the probe can be matched with the player before the resume.
  - The standalone costmap publishes on `/costmap`.
  - The settle mark for C3 is the number of captured output chunks when the first pose plus 3 s is reached.
- **Finding, not fixed**: `nav2_costmap_2d` 1.3.14 dies with SIGSEGV (exit -11) in its preshutdown callback when it gets SIGINT after any configure. Checked on the node alone: with a bond or without (`bond_heartbeat_period: 0`), after deactivate and cleanup, and after the shutdown transition; an unconfigured node exits 0. It happens after the checks, so `TestShutdown` accepts -11 for the costmap process only and the other three processes keep the usual codes. A costmap that is stuck in the activation at the end (the two mutants below) aborts with -6, which is not accepted.
- **Verification** (Docker, arm64, a throwaway container from the GHCR image of main with the package installed by `apt-get`; build volume of its own):
  - Three runs of the unmutated tree all pass: activation 6.20 s, 5.75 s, 6.20 s after the request (C1, limit 60 s); 15 costmaps published, 200 x 200 cells, lethal cells min 1025 to 1231 and max 10552 to 10605 (C2); 0 forbidden lines after the settle mark (C3). The only line with the strings in the whole log is one `Message Filter dropping` of the probe at stamp 2.2 or 2.3 s, before the first pose plus 3 s (the frame is older than the first transform); the costmap itself logs none.
  - Mutants (not committed, publisher edited, each reverted):

    | mutant | result |
    | --- | --- |
    | `map->odom` not published | killed by C1: the costmap logs `Invalid frame ID "map"` and never activates |
    | `map->odom` with the wrong parent frame | killed by C1, same |
    | `~/pose` frame mismatch (`wrong_map`) | not killed: the costmap does not read `~/pose` in `external_odom` |
    | tolerance not added to the `map->odom` stamp | not killed, as expected: with this data a drop needs a latency of about 0.2 s, and the probe test measures it |
    | `map->odom` inverted | not killed: the costmap activates and marks cells at the wrong place; the criteria do not look at where |

    A criterion on the position of the marked cells would kill the last one and is not added.
  - Lint: flake8, pep257, copyright, `lint_cmake` and xmllint on the changed files are clean.
- **Image**: measured in the container, adding the package to the image of main adds 10 packages (`bond`, `bondcpp`, `smclib`, `laser_geometry`, `map_msgs`, `nav2_common`, `nav2_msgs`, `nav2_util`, `nav2_voxel_grid`, `nav2_costmap_2d`; `angles` and `geographic_msgs` are already there): 3456 kB of archives, 49.6 MB by apt and 48 403 kB by the sum of `dpkg` installed sizes. The compressed size and the build time on both architectures are read from the CI run and the GHCR manifests after the merge: TBD (stop rule: more than 150 MB or 5 min on either architecture means the merge is reverted).
- **Open**: the compressed size above. The docs text "Nav2 itself was not run" changes with the integration docs of #235.
