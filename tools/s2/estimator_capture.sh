#!/usr/bin/env bash
set -euo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
export S1_WORK="$HOME/culvert-s2-estimator-diagnostics"
export S2_SIM_TIME=1 S1_ROS_DOMAIN_OVERRIDE=117 OPENBLAS_NUM_THREADS=1
source "$root/env.sh"

bash "$root/start.sh" --world real-short --profile standard --headless --p1 \
  --seed 108 --capture-estimator-inputs
trap 'if [[ -S "$S1_WORK/control.sock" ]]; then bash "$root/stop.sh"; fi' EXIT
run=$(cat "$S1_WORK/latest.txt")
for ((attempt=0; attempt<150; attempt++)); do
  [[ -s "$run/p1/gravity_events.jsonl" ]] && break
  sleep .2
done
test -s "$run/p1/gravity_events.jsonl"

# Store endpoint QoS and publisher identities with the run while motion begins.
(
  for topic in /clock /s1/livox/custom /s1/imu /s1/camera/image /s1/camera/camera_info /s1/p1/odom /s1/track/odom; do
    printf '\n%s\n' "$topic"
    ros2 topic info -v "$topic"
  done
) > "$run/dds_endpoints.txt" 2>&1 &
python3 "$root/tools/inspection.py" "$run/evaluation" --resolved "$run/resolved.json" \
  --config "$root/config/s2/main_survey.json" --route representative --mapping-only \
  --stop-after-branch-return --wall-cap 720 | tee "$run/survey.log"
