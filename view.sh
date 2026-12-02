#!/usr/bin/env bash
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"
case "${1:-rviz}" in
  portal|follow)
    exec python3 "$S1_ROOT/tools/viewpoint.py" "$1"
    ;;
  teleop)
    shift
    exec python3 "$S1_ROOT/tools/teleop.py" "$@"
    ;;
  topics)
    exec ros2 topic list -t --no-daemon
    ;;
  imu)
    exec ros2 topic echo /s1/imu --once
    ;;
  *)
    exec python3 "$S1_ROOT/tools/supervise.py" view "${1:-rviz}"
    ;;
esac
