#!/usr/bin/env bash
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/../env.sh"
[[ $# == 1 ]] || { echo "用法：bash tools/record.sh 新 Bag 路径"; exit 2; }
exec ros2 bag record --qos-profile-overrides-path "$S1_ROOT/config/bag_qos.yaml" -o "$1" /clock /tf_static /s1/livox/custom /s1/imu /s1/camera/image /s1/camera/camera_info
