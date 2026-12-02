#!/usr/bin/env bash
set -euo pipefail
run=${1:?run dir required}
log="$run/pause_probe.log"
trial="$run/autonomous/events.jsonl"
paused=0
control() {
  gz service -s /world/culvert/control --reqtype gz.msgs.WorldControl \
    --reptype gz.msgs.Boolean --timeout 2500 --req "pause: $1"
}
restore() {
  if (( paused )); then control false >> "$log" 2>&1 || true; fi
}
trap restore EXIT
for ((tick=0; tick<300; tick++)); do
  if [[ -s "$trial" ]] && grep -Fq '"state": "RUNNING"' "$trial"; then
    sleep 2
    event=$(python3 -c 'import time; print(time.monotonic())')
    printf '%s pause_requested\n' "$event" >> "$log"
    paused=1
    reply=$(control true)
    printf '%s\n' "$reply" >> "$log"
    [[ "$reply" == *'data: true'* ]]
    sleep 1.6
    reply=$(control false)
    printf '%s\n' "$reply" >> "$log"
    [[ "$reply" == *'data: true'* ]]
    paused=0
    event=$(python3 -c 'import time; print(time.monotonic())')
    printf '%s unpaused\n' "$event" >> "$log"
    exit 0
  fi
  sleep .1
done
printf '%s\n' 'did not observe active FollowPath' >> "$log"
exit 1
