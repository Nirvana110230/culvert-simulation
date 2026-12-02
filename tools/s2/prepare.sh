#!/usr/bin/env bash
set -euo pipefail
repo=${1:?需要仿真仓目录}
workspace="$HOME/culvert-s2"
mkdir -p "$workspace"/{source,wheels}
for item in sim p1; do
  test -d "$HOME/culvert-s1/$item/install"
  if [[ ! -e "$workspace/$item" ]]; then
    ln -s "$HOME/culvert-s1/$item" "$workspace/$item"
  fi
done
cd "$repo"
tar -cf - env.sh start.sh stop.sh status.sh p1.sh view.sh tools config launch tests |
  tar -xf - -C "$workspace/source"
algorithm_repo=${2:-$(dirname "$repo")/orangepi-dev}
pgo="$algorithm_repo/livo-pgo-dev"
nav="$algorithm_repo/culvert-navigation-route"
mkdir -p "$workspace/upstream/"{pgo,nav}
tar -C "$pgo" -cf - backend runtime/gravity.py tools/imu_velocity_balance.py |
  tar -xf - -C "$workspace/upstream/pgo"
tar -C "$nav" -cf - src third_party/small_gicp scripts/route_navigation scripts/r3 |
  tar -xf - -C "$workspace/upstream/nav"
(cd "$workspace/upstream"; sha256sum -c "$workspace/source/config/s2/sources.sha256")
printf '%s\n' "$workspace"
