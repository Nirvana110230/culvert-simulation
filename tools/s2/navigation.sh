#!/usr/bin/env bash
set -euo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
work="${S1_WORK:?source env.sh first}"
run=$1
route=$(realpath -e "$2")
prior=$(realpath -e "$3")
python3 - "$route/map_evidence.json" "$prior/prior/manifest.json" "$route/route.json" <<'PY'
import json
from pathlib import Path
import sys

evidence, manifest, route = (Path(arg) for arg in sys.argv[1:])
result = json.loads(evidence.read_text())
prior = json.loads(manifest.read_text())
if result['map_sha256'] != prior['sha256']:
    raise SystemExit('occupancy map/route is not bound to the requested prior')
if route.is_file() and result['invalid_path_samples_m']:
    raise SystemExit('route has unreleased footprint samples')
PY
set +u
source "$work/nav-install/local_setup.bash"
set -u
exec ros2 launch "$root/tools/s2/navigation.launch.py" run:="$run" \
  route:="$route" upstream:="$work/upstream/nav"
