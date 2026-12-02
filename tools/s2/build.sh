#!/usr/bin/env bash
set -euo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
work="${S1_WORK:?source env.sh first}"
dependencies="$work/upstream"
test "$(uname -m)" = x86_64
(cd "$dependencies"; sha256sum -c "$root/config/s2/sources.sha256")
if [[ ! -f "$work/pydeps/.s2-lock" ]] ||
   ! cmp -s "$root/config/s2/wheels.txt" "$work/pydeps/.s2-lock"; then
  python3 -m pip install --only-binary=:all: --no-deps --upgrade \
    --find-links "$work/wheels" --require-hashes -r "$root/config/s2/wheels.txt" --target "$work/pydeps"
  cp "$root/config/s2/wheels.txt" "$work/pydeps/.s2-lock"
fi
jobs="${S2_BUILD_JOBS:-2}"
cmake -S "$dependencies/nav/third_party/small_gicp" -B "$work/build-small-gicp" \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$work/small-gicp" -DBUILD_WITH_OPENMP=ON
cmake --build "$work/build-small-gicp" --parallel "$jobs"
cmake --install "$work/build-small-gicp"
export CMAKE_BUILD_PARALLEL_LEVEL="$jobs"
cd "$work"
colcon build --merge-install --executor sequential --base-paths "$dependencies/nav/src" \
  --build-base nav-build --install-base nav-install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS_RELEASE="-O2 -DNDEBUG" \
    "-Dsmall_gicp_DIR=$work/small-gicp/lib/cmake/small_gicp"
