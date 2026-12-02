#!/usr/bin/env bash
set -euo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
export S1_WORK="$HOME/culvert-s2-estimator-p2-online"
export S2_SIM_TIME=1 S1_ROS_DOMAIN_OVERRIDE=118 OPENBLAS_NUM_THREADS=1
S1_P1_BINARY_OVERRIDE=$(realpath -e "${1:?用法：estimator_online_p2.sh <P2 可执行文件>}")
[[ -x "$S1_P1_BINARY_OVERRIDE" ]]
export S1_P1_BINARY_OVERRIDE
export S1_P1_MIN_UPDATE_PATCHES=16
source "$root/env.sh"

bash "$root/start.sh" --world real-short --profile standard --headless --p1 --seed 108
trap 'if [[ -S "$S1_WORK/control.sock" ]]; then bash "$root/stop.sh"; fi' EXIT
run=$(cat "$S1_WORK/latest.txt")
for ((attempt=0; attempt<150; attempt++)); do
  [[ -s "$run/p1/gravity_events.jsonl" ]] && break
  sleep .2
done
test -s "$run/p1/gravity_events.jsonl"
request="$run/online_guard_stop.json"

python3 "$root/tools/inspection.py" "$run/evaluation" --resolved "$run/resolved.json" \
  --config "$root/config/s2/main_survey.json" --route representative --mapping-only \
  --stop-request "$request" \
  > "$run/survey.log" 2>&1 &
survey=$!
python3 "$root/tools/s2/estimator_online_guard.py" "$run" "$request" \
  > "$run/online_guard.log" 2>&1 &
guard=$!
first_result=0
wait -n -p finished "$survey" "$guard" || first_result=$?
guard_result=0
survey_result=0
if [[ ${finished:-} == "$guard" ]]; then
  guard_result=$first_result
  if (( guard_result != 0 )); then
    python3 "$root/tools/s2/guard_stop_request.py" "$request" "$guard_result"
  fi
  wait "$survey" || survey_result=$?
else
  survey_result=$first_result
  if [[ ! -f "$run/evaluation/mission.json" ]]; then
    kill -TERM "$guard" 2>/dev/null || true
  fi
  wait "$guard" || guard_result=$?
fi
cat "$run/survey.log"
(( guard_result == 0 && survey_result == 0 ))
