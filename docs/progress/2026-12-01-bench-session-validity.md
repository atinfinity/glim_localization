# Validity rule of a benchmark session on changed maps ([#111](https://github.com/atinfinity/glim_localization/issues/111))

- **Change**: `scripts/compare_methods.py` judges a session by the amended rule of the issue, read from the result files, instead of the 95 % answered share; the tables of the glim_localization rows have "Not received" and "Received, no pose"; `scripts/sim_benchmark.sh` tries the runs that were not started for load once more at the end. Method text in `docs/benchmark.md` ("Session validity").
- **Decisions**:
  - The rule was changed after two sessions, which stay invalid, and before any further data: the shipped QoS alone loses 20 to 47 of 601 scans on a quiet host ([#129](https://github.com/atinfinity/glim_localization/issues/129)), so the 95 % rule would void a quiet session. The limits of the outcomes and the QoS are not touched.
  - Three results, not two: valid, invalid, cannot be judged. Old files without the records of the checks are "cannot be judged" (exit 3), never valid. A run whose recorded load is not below the recorded limit voids the session, and one without a load record cannot be judged.
  - A run counts as never started with two `not run: load` records and no result. One record is not enough: the second attempt may have started and failed, and a failed run has no load record, so it is an `error`. The limit of 6 counts different runs, not records; a record that cannot be written makes the script exit 1.
  - The shifted control uses the first glim_localization run on `same` that passed (before: the first run). If none passed, it is not evaluated and the session cannot be judged, because an incomplete run does not void the session any more but the control needs a pass.
  - "Received, no pose" is the received count minus the poses. Unknown if the count is missing, null or not after the last cloud, if either difference is negative (not clipped), and if a pose answers no cloud of its own (it could hide a scan without a pose). The label `incomplete: transport loss` needs a known count of at most 1; the outcome stays `incomplete`.
  - The recorded load is the reading that let the run start (or gave up), not a later one: the load may rise after the check, and that must not void a session that kept its checks.
  - With an `error` run the session is not complete and never valid, whatever else holds. `runs`, `methods` and `variants` must be in `host.json`, because without them a missing run is not noticed.
  - The exit code with missing runs stays 1 also for a valid session, so that it is noticed.
- **Verification** (synthetic data and stubs for `docker`, `sleep` and the load file): `scripts/tests/test_compare_methods.py` and `test_bench_maps.py` in the dev image (arm64, no network), 242 passed. Mutants of the new decision code: 19 of 19 detected (12 of the first version, 7 of the review changes).
- **Open**:
  - Not run: `scripts/ci.sh`, a real session, the compare on result files of a real session.
