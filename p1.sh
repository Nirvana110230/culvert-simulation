#!/usr/bin/env bash
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"
pin=076411d4aae7a640e225b3b59b3da32dc0255d14
source_dir="${S1_P1_SOURCE:-$S1_WORK/deps/p1-exact}"
p1_workspace="$S1_WORK/p1"
case "${1:-}" in
  fetch)
    mkdir -p "$S1_WORK/deps"
    if [[ ! -d "$source_dir/.git" ]]; then
      git clone --filter=blob:none --sparse --no-checkout \
        https://github.com/Nirvana110230/culvert-fast-livo2.git "$source_dir"
    fi
    git -C "$source_dir" sparse-checkout set src/fast_livo src/vikit_common src/vikit_ros deps/sophus include
    git -C "$source_dir" checkout --detach "$pin"
    ;;
  build)
    if [[ -d "$source_dir/.git" ]]; then
      [[ $(git -C "$source_dir" rev-parse HEAD) == "$pin" ]]
      [[ -z $(git -C "$source_dir" status --porcelain --untracked-files=no) ]]
    else
      python3 "$S1_ROOT/tools/p1_params.py" verify "$source_dir"
    fi
    test -e "$S1_WORK/sim/install/share/livox_ros_driver2/package.xml" ||
      { echo "请先构建 S1 Livox 消息包"; exit 2; }
    mkdir -p "$p1_workspace"
    cd "$p1_workspace"
    export CMAKE_BUILD_PARALLEL_LEVEL="${S1_BUILD_JOBS:-2}"
    colcon build --merge-install --executor sequential --base-paths \
      "$source_dir/src/fast_livo" "$source_dir/src/vikit_common" "$source_dir/src/vikit_ros" \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
      "-DCMAKE_PROJECT_INCLUDE=$S1_ROOT/config/p1-x86-pcl-abi.cmake" \
      "-DSophus_DIR=$source_dir/deps/sophus/share/sophus/cmake"
    sha256sum "$p1_workspace/install/lib/fast_livo/fastlivo_mapping" > "$p1_workspace/binary.sha256"
    ;;
  run)
    run="$(realpath "${2:?missing run directory}")"
    [[ -f "$run/resolved.json" ]]
    [[ -x "$p1_workspace/install/lib/fast_livo/fastlivo_mapping" ]] ||
      { echo "请先执行 p1.sh build"; exit 2; }
    set +u
    if [[ -f "$p1_workspace/install/local_setup.bash" ]]; then
      source "$p1_workspace/install/local_setup.bash"
    else
      export LD_LIBRARY_PATH="$p1_workspace/install/lib:${LD_LIBRARY_PATH:-}"
    fi
    set -u
    mkdir -p "$run/p1/Log/"{pcd,result,colmap}
    python3 "$S1_ROOT/tools/p1_params.py" config "$run/resolved.json" "$run/p1/p1.yaml"
    python3 "$S1_ROOT/tools/wait_imu.py" "$run/p1/startup_gate.json"
    cd "$run/p1"
    unset FAST_LIVO2_OFFLINE_BAG
    export OMP_NUM_THREADS="${S1_P1_THREADS:-3}"
    exec "$p1_workspace/install/lib/fast_livo/fastlivo_mapping" --ros-args \
      --params-file "$run/p1/p1.yaml" \
      -r /aft_mapped_to_init:=/s1/p1/odom -r /cloud_registered:=/s1/p1/cloud \
      -r /path:=/s1/p1/path -r /rgb_img:=/s1/p1/debug_image \
      -r /tf:=/s1/p1/tf -r /tf_static:=/s1/p1/tf_static
    ;;
  *)
    echo "用法：bash p1.sh fetch | build | run <运行目录>"
    exit 2
    ;;
esac
