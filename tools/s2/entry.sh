#!/usr/bin/env bash
set -euo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
export S1_WORK="$HOME/culvert-s2" S2_SIM_TIME=1
export OPENBLAS_NUM_THREADS=1
source "$root/env.sh"
action=${1:?需要 S2 操作}
shift
case "$action" in
  start) exec bash "$root/start.sh" --world real-short --profile low --headless --p1 "$@" ;;
  stop) exec bash "$root/stop.sh" "$@" ;;
  status) exec bash "$root/status.sh" "$@" ;;
  view) exec bash "$root/view.sh" "$@" ;;
  experiment|survey)
    run=$(cat "$S1_WORK/latest.txt")
    python3 - "$run/options.json" "$action" <<'PY'
import json, sys
options = json.load(open(sys.argv[1]))
if options.get('s2_navigation'):
    raise SystemExit('S2 navigation owns the virtual chassis. Use trial to collect evidence.')
if sys.argv[2] == 'survey' and (
    options['world'] != 'real-short' or options['profile'] != 'standard'
    or not options['p1'] or options.get('s2_prior')
):
    raise SystemExit('Survey requires a dedicated real-short standard P1 mapping run.')
PY
    if [[ $action == survey ]]; then
      for ((attempt=0; attempt<100; attempt++)); do
        [[ -s "$run/p1/gravity_events.jsonl" ]] && break
        sleep .3
      done
      test -s "$run/p1/gravity_events.jsonl" || {
        echo 'Wait for the P1 IMU initialization gate before surveying.' >&2
        exit 1
      }
      exec python3 "$root/tools/inspection.py" "$run/evaluation" --resolved "$run/resolved.json" \
        --config "$root/config/s2/main_survey.json" --route representative --mapping-only "$@"
    fi
    exec python3 "$root/tools/experiment.py" "$run/evaluation" --motion-file "$root/config/s2/short_mapping.json" "$@"
    ;;
  trial)
    set +u
    source "$S1_WORK/nav-install/local_setup.bash"
    set -u
    run=$(cat "$S1_WORK/latest.txt")
    if [[ ${1:-} == --pause-probe || ${1:-} == --command-probe || ${1:-} == --p1-probe ]]; then
      test ! -e "$run/autonomous"
      kind=$1
      shift
      if [[ $kind == --pause-probe ]]; then
        bash "$root/tools/s2/pause_probe.sh" "$run" &
      else
        kind=${kind#--}
        python3 "$root/tools/s2/interrupt_probe.py" "$run" "${kind%-probe}" &
      fi
      probe=$!
      result=0
      python3 "$root/tools/s2/observe.py" "$run" "$@" || result=$?
      wait "$probe" || result=1
      exit "$result"
    fi
    exec python3 "$root/tools/s2/observe.py" "$run" "$@"
    ;;
  route)
    exec python3 "$root/tools/s2/route_map.py" "$S1_WORK/upstream/nav" "$@"
    ;;
  build) exec bash "$root/tools/s2/build.sh" "$@" ;;
  optimize) exec bash "$root/tools/s2/optimize.sh" "$@" ;;
  freeze) exec python3 "$root/tools/s2/freeze_prior.py" "$S1_WORK/upstream/nav" "$@" ;;
  collect)
    run=$(cat "$S1_WORK/latest.txt")
    # Copy only compact output. Maps remain in the run directory.
    tar -C "$run" -c --files-from="${1:?需要文件清单}" -f "${2:?需要 tar 输出路径}"
    ;;
  *) exit 2 ;;
esac
