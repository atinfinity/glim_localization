#!/bin/bash
# Initial pose sweep (A1 of the frozen rule on #5) on the OS1-128 sample: 7 cases, each with init_yaw_search false and true.
# Run inside the container, after a passing scripts/smoke_os1_128.sh run with a held-out tail:
#   scripts/docker_run.sh scripts/os1_128_pose_sweep.sh <smoke out dir> <smoke map cache dir> <new sweep out dir>
# It reuses that run's localization config, its cached prefix map (checked against the run's cache keys) and the --start and
# --init-pose of its held-out replay. Every replay sets record_map_conditioning true (threads and search keys as shipped); the
# initial pose is moved by d along the map x axis and turned by yaw about the map z axis through the IMU position.
# It holds the map cache lock of smoke_os1_128.sh for the whole sweep.
# Output (the directory must be new): <case>_<nosearch|search>/ with the replay output, replay.log and exit_code; exit_codes.tsv;
# sweep_meta.json with the git commit, whether the tree was dirty, and the key of the replay binary with its libraries and the
# GLIM modules of the config (smoke_map_cache.py key; its components in replay_key.json).
# Optional (rule on #210), both space separated: SWEEP_RUNS picks runs (<case>_<nosearch|search>, default all 14) and
# SWEEP_STAMPS start stamps [s]. For a stamp, --start is the stamp minus 0.01 s and the initial pose before the case's
# change is GLIM's pose nearest the stamp (within 0.01 s) in <cache>/map_full/traj_glim.txt; its runs go to <stamp>/<run>/,
# named so in exit_codes.tsv. sweep_meta.json then also lists both.
set -euo pipefail

usage="usage: os1_128_pose_sweep.sh <smoke out dir> <smoke map cache dir> <new sweep out dir>"
[ "$#" -eq 3 ] && [ "${1#-}${2#-}${3#-}" = "$1$2$3" ] || { echo "${usage}" >&2; exit 2; }  # no option, no path that looks like one
smoke="$1" cache="$2" out="$3"
repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
replay="${SWEEP_BUILD_DIR:-/ws/build/core}/tools/glim_localization_replay"  # override only for the tests (stub tool)
: "${GLIM_LOC_PYTHON:?GLIM_LOC_PYTHON is not set (run inside the dev container)}"
export PYTHONDONTWRITEBYTECODE=1
py() { env -u PYTHONPATH "${GLIM_LOC_PYTHON}" "$@"; }
fail() { echo "FAIL: $*" >&2; exit 1; }
cases="exact 0 0;near 0.5 2;yaw45 0 45;yaw90 0 90;yaw180 0 180;t4 4 0;t8 8 0"  # case, d [m], yaw [deg]

test -x "${replay}" || fail "${replay} not built (run build_core.sh first)"
[ ! -e "${out}" ] && [ ! -L "${out}" ] || fail "'${out}' exists; the sweep never overwrites, use a new out directory"
args_json="${smoke}/replay_heldout/replay_args.json"
for f in smoke_summary.json replay_heldout/replay_args.json cache_key_full.json cache_key_prefix.json config_localization; do
  test -e "${smoke}/${f}" || fail "${smoke}/${f} is missing: not a passing smoke_os1_128.sh run with a held-out tail"
done
test -d "${cache}/map_full" && test -d "${cache}/map_prefix" || fail "'${cache}' is not a smoke map cache"
# One run at a time per cache, as in smoke_os1_128.sh: a smoke run must not rebuild the maps under the sweep
[ ! -L "${cache}/.lock" ] || fail "'${cache}/.lock' is a symlink"
exec 9>> "${cache}/.lock"
flock -n 9 || fail "another run holds '${cache}/.lock'"
for label in full prefix; do  # the cached maps must be the ones of that smoke run
  reason="$(py "${repo_root}/scripts/smoke_map_cache.py" check --entry "${cache}/map_${label}" --key "${smoke}/cache_key_${label}.json")" \
    || fail "map_${label} in '${cache}' is not the map of that smoke run: ${reason}"
done

# Start stamp, dataset and the 7 initial poses (x y z qx qy qz qw) from the smoke run's held-out replay
plan="$(py - "${args_json}" "${cache}/map_prefix/compiled" "${cases}" "${SWEEP_RUNS:-}" "${SWEEP_STAMPS:-}" "${cache}/map_full/traj_glim.txt" <<'PY'
import decimal, json, math, os, re, sys
args = json.load(open(sys.argv[1]))
argv = args["argv"]
if os.path.realpath(args["map"]) != os.path.realpath(sys.argv[2]):
    sys.exit(f"the smoke run localized on {args['map']}, not on {sys.argv[2]}")
cases = [line.split() for line in sys.argv[3].split(";")]
names = [f"{c[0]}_{mode}" for c in cases for mode in ("nosearch", "search")]
runs, stamps = sys.argv[4].split() or names, sys.argv[5].split()
if not set(runs) <= set(names) or len(set(runs)) != len(runs):
    sys.exit(f"SWEEP_RUNS '{sys.argv[4]}': unknown or repeated run (runs: {' '.join(names)})")
if not all(re.fullmatch(r"[0-9]+(\.[0-9]+)?", s) for s in stamps) or len(set(stamps)) != len(stamps):
    sys.exit(f"SWEEP_STAMPS '{sys.argv[5]}': not distinct decimal stamps")
starts = []  # (run name prefix, --start, initial pose before the change of each case)
if not stamps:
    i = argv.index("--init-pose")
    starts.append(("", argv[argv.index("--start") + 1], [float(v) for v in argv[i + 1:i + 8]]))
else:
    glim = [[float(v) for v in line.split()[:8]] for line in open(sys.argv[6]) if line.split() and not line.startswith("#")]
for stamp in stamps:
    pose = min(glim, key=lambda p: abs(p[0] - float(stamp)))
    if abs(pose[0] - float(stamp)) > 0.01:
        sys.exit(f"no pose of {sys.argv[6]} within 0.01 s of {stamp} s")
    starts.append((f"{stamp}/", str(decimal.Decimal(stamp) - decimal.Decimal("0.01")), pose[1:8]))
print(args["data"])
for prefix, start, (x, y, z, qx, qy, qz, qw) in starts:
    for name, d, yaw in cases:
        c, s = math.cos(math.radians(float(yaw)) / 2), math.sin(math.radians(float(yaw)) / 2)
        # q_yaw(z) * q: turned about the map z axis; the IMU position stays, then moves by d along the map x axis
        pose = (x + float(d), y, z, c * qx - s * qy, c * qy + s * qx, c * qz + s * qw, c * qw - s * qz)
        for mode, search in (("nosearch", "false"), ("search", "true")):
            if f"{name}_{mode}" in runs:
                print(f"{prefix}{name}_{mode}", start, search, d, yaw, " ".join("%.17g" % v for v in pose))
PY
)" || fail "cannot plan the runs from ${args_json}"
data="$(head -n 1 <<< "${plan}")"
test -f "${data}/imu.csv" || fail "${data} is not a replay dataset"

commit="$(git -C "${repo_root}" rev-parse HEAD 2> /dev/null)" || commit=unknown
if changes="$(git -C "${repo_root}" status --porcelain 2> /dev/null)"; then
  dirty="$([ -n "${changes}" ] && echo true || echo false)"
else
  dirty=unknown
fi
mkdir -p -- "${out}"
# smoke_map_cache.py key --binary <replay> --modules <config>, over the files config.json names only: the config
# directory also holds the GPU odometry config, whose module a CPU build does not have
key="$(py - "${repo_root}/scripts" "${smoke}/config_localization" "${replay}" "${out}/replay_key.json" <<'PY'
import json, os, shutil, sys, tempfile
sys.path.insert(0, sys.argv[1])
import smoke_map_cache as cache
config, replay, out = sys.argv[2:5]
names = json.loads("".join(line.split("//", 1)[0] for line in open(os.path.join(config, "config.json"))))["global"]
with tempfile.TemporaryDirectory() as loaded:
    for name in ["config.json"] + [v for k, v in names.items() if k.startswith("config_") and k != "config_path"]:
        if os.path.isfile(os.path.join(config, name)):
            shutil.copy(os.path.join(config, name), loaded)
    try:
        key = cache.make_key(binaries=[replay], module_configs=[loaded])
    except cache.CacheError as error:
        sys.exit(str(error))
open(out, "w").write(json.dumps(key, indent=2, sort_keys=True) + "\n")
print(key["key"])
PY
)" || fail "cannot hash the replay binary and its modules"
py - "${out}/sweep_meta.json" "${commit}" "${dirty}" "${replay}" "${key}" "${SWEEP_RUNS:-}" "${SWEEP_STAMPS:-}" <<'PY'
import hashlib, json, sys
path, commit, dirty, replay, key, runs, stamps = sys.argv[1:8]
meta = {"commit": commit, "dirty": {"true": True, "false": False}.get(dirty, dirty), "replay": replay,
        "replay_sha256": hashlib.sha256(open(replay, "rb").read()).hexdigest(), "replay_key": key}
meta.update({k: v.split() for k, v in (("runs", runs), ("stamps", stamps)) if v.split()})
open(path, "w").write(json.dumps(meta, indent=2) + "\n")
PY
for search in false true; do
  config="${out}/config_search_${search}"
  cp -r "${smoke}/config_localization" "${config}"
  py - "${config}/config_odometry_localization_cpu.json" "${search}" <<'PY'
import sys
path, search = sys.argv[1:3]
text = open(path).read()
for old, new in (('"record_map_conditioning": false', '"record_map_conditioning": true'), ('"init_yaw_search": false', f'"init_yaw_search": {search}')):
    assert text.count(old) == 1, f"{path}: {old} not found once"
    text = text.replace(old, new)
open(path, "w").write(text)
PY
done

printf 'run\td_m\tyaw_deg\tinit_yaw_search\texit\n' > "${out}/exit_codes.tsv"
while read -r run start search d yaw pose; do
  mkdir -p -- "$(dirname -- "${out}/${run}")"
  mkdir -- "${out}/${run}"
  echo "== ${run}: d ${d} m, yaw ${yaw} deg, init_yaw_search ${search}"
  status=0
  # shellcheck disable=SC2086  # the pose is 7 numbers
  "${replay}" --data "${data}" --config "${out}/config_search_${search}" --map "${cache}/map_prefix/compiled" --out "${out}/${run}" \
    --start "${start}" --init-pose ${pose} < /dev/null > "${out}/${run}/replay.log" 2>&1 || status=$?
  echo "${status}" > "${out}/${run}/exit_code"
  printf '%s\t%s\t%s\t%s\t%s\n' "${run}" "${d}" "${yaw}" "${search}" "${status}" >> "${out}/exit_codes.tsv"
  echo "   exit ${status}"
done <<< "$(tail -n +2 <<< "${plan}")"
echo "done: ${out} (reference ${cache}/map_full/traj_glim.txt)"
