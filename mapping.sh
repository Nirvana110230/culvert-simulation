#!/usr/bin/env bash
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"
run="$(cat "$S1_WORK/latest.txt")"
motion="${1:-mapping}"
case "$motion" in static|mapping) ;; *) echo "工况须为 static 或 mapping" >&2; exit 2;; esac
out="$run/$motion-$(date +%Y%m%d-%H%M%S-%N)"
# Wait for a live estimate; the robot remains stationary throughout startup.
timeout 60 ros2 topic echo --once --field header /s1/p1/odom nav_msgs/msg/Odometry > /dev/null
python3 "$S1_ROOT/tools/experiment.py" "$out" --motion "$motion"
python3 "$S1_ROOT/tools/plot_tracks.py" "$run" "$out"
