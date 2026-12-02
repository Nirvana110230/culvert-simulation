#!/usr/bin/env bash
set -euo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
work="${S1_WORK:?source env.sh first}"
run=${1:-$(cat "$work/latest.txt")}
run=$(realpath -e "$run")
cd "$run"
profile=${2:-short}
case "$profile" in
  short) min_seconds=12 ;;
  representative) min_seconds=75 ;;
  *) echo "未知建图档 $profile" >&2; exit 2 ;;
esac
test -s stop.json
test -s "$run/p1/keyframes/index.csv"
test -f "$work/pydeps/.s2-lock"
pgo="$work/upstream/pgo"
export PYTHONPATH="$work/pydeps:${PYTHONPATH:-}"
out=$(mktemp -d "$run/optimization-XXXXXXXX")
printf '%s\n' "$out"
common=(--index "$run/p1/keyframes/index.csv" --gravity "$run/p1/gravity_events.jsonl")
python3 "$pgo/backend/run.py" "${common[@]}" --mode automatic --min-seconds "$min_seconds" --out "$out/pgo"
python3 "$root/tools/s2/imu_input.py" "$pgo" "$run" "$out/imu.json"
python3 "$pgo/backend/structure_run.py" --base "$out/pgo" --imu "$out/imu.json" --out "$out/structure"
python3 "$root/tools/s2/score_mapping.py" "$run" "$out"
python3 "$root/tools/s2/score_geometry.py" "$run" "$out"
if [[ ! -e evaluation/mission.json ]]; then
  python3 "$root/tools/s2/freeze_prior.py" "$work/upstream/nav" "$out"
fi
printf '%s\n' "$out" > "$run/latest-optimization.txt"
