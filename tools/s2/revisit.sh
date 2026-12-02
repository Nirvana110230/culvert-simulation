#!/usr/bin/env bash
set -euo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
work="${S1_WORK:?source env.sh first}"
run=$1
optimization=$(realpath -e "$2")
shift 2
set +u
source "$work/nav-install/local_setup.bash"
set -u
export LD_LIBRARY_PATH="$work/small-gicp/lib:${LD_LIBRARY_PATH:-}"
# Let the estimator measure its new gravity before instantiating the TF owner.
for ((attempt=0; attempt<300; attempt++)); do
  [[ -s "$run/p1/gravity_events.jsonl" ]] && break
  sleep .1
done
test -s "$run/p1/gravity_events.jsonl"
python3 "$root/tools/s2/localization_params.py" "$run" "$optimization" "$@"
ros2 launch "$root/tools/s2/revisit.launch.py" run:="$run"
