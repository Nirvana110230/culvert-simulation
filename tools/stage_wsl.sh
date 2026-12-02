#!/usr/bin/env bash
set -euo pipefail
source="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)"
stage="$HOME/culvert-s1/source"
mkdir -p "$stage"
for dir in config launch src tests tools; do
  mkdir -p "$stage/$dir"
  cp -a "$source/$dir/." "$stage/$dir/"
done
cp -a "$source"/*.sh "$stage/"
printf '%s\n' "$stage"
