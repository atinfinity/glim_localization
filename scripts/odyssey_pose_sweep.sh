#!/bin/bash
# Initial pose sweep of the Odyssey tunnel rule (draft on #5) around odyssey_eval.sh: 8 cases, each with init_yaw_search
# false and true, from each start. Run inside the container, after odyssey_eval.sh built <eval out>/map (and gate M):
#   SWEEP_STARTS="out=<stamp> in=<stamp>" scripts/odyssey_pose_sweep.sh <map run dataset> <query run dataset> <eval out> <name>
# SWEEP_STARTS (required): NAME=STAMP pairs, the query stamp [s] of each start; the replay starts at the first frame at or
# after it. The initial pose is the query GT pose there in the map frame, moved by s along the reference direction of travel
# at the first frame at or after the stamp (frame_signals.heading on <eval out>/<name>/align/traj_gt_map.txt, the fit odyssey_eval.sh makes too) and
# turned by yaw about the map z axis: INIT_PERTURB "s*hx s*hy yaw". A start with no direction of travel fails.
# FIT_FROM, FIT_TO (optional): map run stamps [s]; the rigid fit of the map to the GT (here and in every run) uses only the map poses in this window.
# SWEEP_RUNS (optional): the runs to make, <case>_<nosearch|search>@<start> (default all).
# Every run is odyssey_eval.sh <run> with <run> = <name>.<start>.<case>_<mode>, a config with record_map_conditioning true
# and init_yaw_search as the mode (LOCALIZATION_CONFIG), threads and the rest as shipped; REPLAYS, INIT_OFFSET and
# INIT_PERTURB are set here. A failing run does not stop the sweep. Output in <eval out>/<name>/ (must be new): align/,
# config_search_{false,true}/, <label>.log of each run, sweep_meta.json (git commit, dirty tree, starts, runs,
# and REPLAY_ARGS, SETTLE, T_LIDAR_IMU, FIT_FROM and FIT_TO, which every run inherits; null if unset) and
# runs.tsv (label, replay directory, start, stamp, s, yaw, INIT_PERTURB, init_yaw_search, odyssey_eval.sh exit). The
# frame_signals.py arguments are LABEL=DIR of runs.tsv: awk -F'\t' 'NR > 1 { print $1 "=" $2 }' runs.tsv
set -euo pipefail

usage="usage: odyssey_pose_sweep.sh <map run dataset> <query run dataset> <eval out dir> <sweep name>"
[ "$#" -eq 4 ] || { echo "${usage}" >&2; exit 2; }
for arg in "$@"; do
  case "${arg}" in '' | -*) echo "${usage}" >&2; exit 2 ;; esac
done
case "$4" in . | .. | map | *[!A-Za-z0-9_-]*) echo "FAIL: bad sweep name '$4'" >&2; exit 2 ;; esac
map_data="$1" query_data="$2" out="$3" name="$4"
sweep="${out}/${name}"
repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
eval_sh="${SWEEP_EVAL:-${repo_root}/scripts/odyssey_eval.sh}"  # override only for the tests (stub)
: "${GLIM_LOC_PYTHON:?GLIM_LOC_PYTHON is not set (run inside the dev container)}"
: "${SWEEP_STARTS:?SWEEP_STARTS is not set (NAME=STAMP pairs)}"
export PYTHONDONTWRITEBYTECODE=1
py() { env -u PYTHONPATH "${GLIM_LOC_PYTHON}" "$@"; }
fail() { echo "FAIL: $*" >&2; exit 1; }
cases="exact 0 0;near 0.5 2;s4 4 0;s8 8 0;s16 16 0;yaw45 0 45;yaw90 0 90;yaw180 0 180"  # case, s [m], yaw [deg]

[ -z "${MAP_ONLY:-}" ] || [ "${MAP_ONLY}" = 0 ] || fail "MAP_ONLY is set: every run would build the map only; unset it for the sweep"
test -f "${out}/map/traj_glim.txt" || fail "${out}/map/traj_glim.txt is missing: build the map with odyssey_eval.sh first"
[ ! -e "${sweep}" ] && [ ! -L "${sweep}" ] || fail "'${sweep}' exists; the sweep never overwrites, use a new name"
mkdir -p -- "${sweep}"
fit_window=()
[ -z "${FIT_FROM:-}" ] || fit_window+=(--fit-from "${FIT_FROM}")
[ -z "${FIT_TO:-}" ] || fit_window+=(--fit-to "${FIT_TO}")
py "${repo_root}/scripts/odyssey_align.py" prepare --map-data "${map_data}" --map-traj "${out}/map/traj_glim.txt" \
  --query-data "${query_data}" --out "${sweep}/align" "${fit_window[@]}" > "${sweep}/align.log" || fail "odyssey_align.py prepare failed (${sweep}/align.log)"

# One line per run: label run_name start stamp INIT_OFFSET s yaw dx dy search
plan="$(py - "${repo_root}/scripts" "${query_data}" "${sweep}/align/traj_gt_map.txt" "${cases}" "${SWEEP_STARTS}" "${SWEEP_RUNS:-}" "${name}" <<'PY'
import decimal, os, re, sys
sys.path.insert(0, sys.argv[1])
import frame_signals as fs
data, gt, cases, starts, runs, name = sys.argv[2:8]
frames = sorted(int(n[:-4]) for n in os.listdir(os.path.join(data, "points")) if n.endswith(".bin"))
pairs = [s.split("=", 1) for s in starts.split()]
if not pairs or any(len(p) != 2 or not re.fullmatch(r"[a-z0-9]+", p[0]) or not re.fullmatch(r"[0-9]+(\.[0-9]+)?", p[1]) for p in pairs) \
        or len({p[0] for p in pairs}) != len(pairs):
    sys.exit(f"SWEEP_STARTS '{starts}': not distinct NAME=STAMP pairs (lower-case name, decimal stamp)")
cases = [c.split() for c in cases.split(";")]
labels = [f"{c[0]}_{mode}@{start}" for start, _ in pairs for c in cases for mode in ("nosearch", "search")]
runs = runs.split() or labels
if not set(runs) <= set(labels) or len(set(runs)) != len(runs):
    sys.exit(f"SWEEP_RUNS '{' '.join(runs)}': unknown or repeated run (runs: {' '.join(labels)})")
ref = fs.read_tum(gt)
ref_ts = [p[0] for p in ref]
for start, stamp in pairs:
    offset = decimal.Decimal(stamp) - decimal.Decimal(frames[0]) / 10**9
    if offset < 0 or decimal.Decimal(stamp) > decimal.Decimal(frames[-1]) / 10**9:
        sys.exit(f"start {start}: {stamp} s is outside the query frames")
    first = next(f for f in frames if decimal.Decimal(f) >= decimal.Decimal(stamp) * 10**9)  # the frame the replay starts at
    h = fs.heading(ref, ref_ts, first * 1e-9)
    if h is None:
        sys.exit(f"start {start}: the reference moved less than {fs.HEADING_MIN_M} m in {2 * fs.HEADING_S} s around {stamp} s; no direction of travel")
    for case, s, yaw in cases:
        for mode, search in (("nosearch", "false"), ("search", "true")):
            if f"{case}_{mode}@{start}" in runs:
                print(f"{case}_{mode}@{start} {name}.{start}.{case}_{mode} {start} {stamp} {offset:f} {s} {yaw} "
                      f"{float(s) * h[0]:.6f} {float(s) * h[1]:.6f} {search}")
PY
)" || fail "cannot plan the runs"

commit="$(git -C "${repo_root}" rev-parse HEAD 2> /dev/null)" || commit=unknown
if changes="$(git -C "${repo_root}" status --porcelain 2> /dev/null)"; then
  dirty="$([ -n "${changes}" ] && echo true || echo false)"
else
  dirty=unknown
fi
py - "${sweep}/sweep_meta.json" "${commit}" "${dirty}" "${SWEEP_STARTS}" "$(cut -d ' ' -f 1 <<< "${plan}")" <<'PY'
import json, os, sys
path, commit, dirty, starts, runs = sys.argv[1:6]
meta = {"commit": commit, "dirty": {"true": True, "false": False}.get(dirty, dirty), "starts": starts.split(), "runs": runs.split()}
meta["inherited"] = {name: os.environ.get(name) for name in ("REPLAY_ARGS", "SETTLE", "T_LIDAR_IMU", "FIT_FROM", "FIT_TO")}
open(path, "w").write(json.dumps(meta, indent=2) + "\n")
PY
for search in false true; do
  config="${sweep}/config_search_${search}"
  mkdir "${config}"
  cp "${repo_root}"/glim_localization/config/*.json "${config}/"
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

printf 'label\tdir\tstart\tstamp\ts_m\tyaw_deg\tinit_perturb\tinit_yaw_search\texit\n' > "${sweep}/runs.tsv"
while read -r label run start stamp offset s yaw dx dy search; do
  echo "== ${label}: start ${stamp} s, s ${s} m, yaw ${yaw} deg, INIT_PERTURB '${dx} ${dy} ${yaw}', init_yaw_search ${search}"
  status=0
  REPLAYS=1 INIT_OFFSET="${offset}" INIT_PERTURB="${dx} ${dy} ${yaw}" LOCALIZATION_CONFIG="${sweep}/config_search_${search}" \
    "${eval_sh}" "${map_data}" "${query_data}" "${out}" "${run}" < /dev/null > "${sweep}/${label}.log" 2>&1 || status=$?
  printf '%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\n' "${label}" "${out}/${run}/replay_1" "${start}" "${stamp}" "${s}" "${yaw}" \
    "${dx} ${dy} ${yaw}" "${search}" "${status}" >> "${sweep}/runs.tsv"
  echo "   exit ${status}"
done <<< "${plan}"
echo "done: ${sweep}/runs.tsv"
