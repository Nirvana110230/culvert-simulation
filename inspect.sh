#!/usr/bin/env bash
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"
run="$(cat "$S1_WORK/latest.txt")"
route="${1:?需要 optics、short、branch、terminal 或 representative}"
shift
if ! python3 -c 'import json,sys; c=json.load(open(sys.argv[1])).get("inspection",{}); sys.exit(0 if c and c.get("render_cameras",True) else 1)' "$run/resolved.json"; then
  echo "巡检图像未启用。需要演示时，以 --world real-short --inspection-cameras 启动。" >&2
  exit 2
fi
out="$run/${route}-$(date +%Y%m%d-%H%M%S-%N)"
if [[ $route == rear-optics ]]; then
  exec python3 "$S1_ROOT/tools/rear_optics.py" "$out" --resolved "$run/resolved.json" "$@"
fi
exec python3 "$S1_ROOT/tools/inspection.py" "$out" --resolved "$run/resolved.json" --route "$route" "$@"
