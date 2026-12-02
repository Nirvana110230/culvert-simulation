#!/usr/bin/env bash
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"
case "$S1_WORK" in /mnt/*) echo "S1_WORK 必须在 Linux 原生文件系统"; exit 2;; esac
mkdir -p "$S1_WORK/sim"
cd "$S1_WORK/sim"
# Never compile under /mnt; the source staging also avoids Windows metadata issues.
mkdir -p src
cp -a "$S1_ROOT"/src/. src/
export CMAKE_BUILD_PARALLEL_LEVEL="${S1_BUILD_JOBS:-2}"
if command -v colcon >/dev/null; then
  colcon build --merge-install --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release
else
  for package in livox_ros_driver2 culvert_s1; do
    cmake -S "src/$package" -B "build/$package" -DCMAKE_INSTALL_PREFIX="$PWD/install" -DCMAKE_BUILD_TYPE=Release
    cmake --build "build/$package" --target install
    export AMENT_PREFIX_PATH="$PWD/install:${AMENT_PREFIX_PATH:-}"
    export CMAKE_PREFIX_PATH="$PWD/install:${CMAKE_PREFIX_PATH:-}"
  done
fi
python3 -m unittest discover -s "$S1_ROOT/tests"
