#!/usr/bin/env bash
S1_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
export S1_ROOT
export S1_WORK="${S1_WORK:-$HOME/culvert-s1}"
export ROS_DOMAIN_ID=86 ROS_LOCALHOST_ONLY=1
if [[ ${S2_SIM_TIME:-0} == 1 ]]; then
  export ROS_DOMAIN_ID=87
fi
export ROS_DOMAIN_ID="${S1_ROS_DOMAIN_OVERRIDE:-$ROS_DOMAIN_ID}"
export GZ_PARTITION="culvert_s1_${ROS_DOMAIN_ID}_$(id -u)" GZ_IP=127.0.0.1
export QT_QPA_PLATFORM="${QT_QPA_PLATFORM:-xcb}"
if [[ -e /dev/dxg ]]; then
  export MESA_D3D12_DEFAULT_ADAPTER_NAME="${MESA_D3D12_DEFAULT_ADAPTER_NAME:-NVIDIA}"
fi
set +u
source /opt/ros/humble/setup.bash
if [[ -f "$S1_WORK/sim/install/local_setup.bash" ]]; then
  source "$S1_WORK/sim/install/local_setup.bash"
elif [[ -d "$S1_WORK/sim/install/share/livox_ros_driver2" ]]; then
  export LD_LIBRARY_PATH="$S1_WORK/sim/install/lib:${LD_LIBRARY_PATH:-}"
  export AMENT_PREFIX_PATH="$S1_WORK/sim/install:${AMENT_PREFIX_PATH:-}"
  export PYTHONPATH="$S1_WORK/sim/install/local/lib/python3.10/dist-packages:${PYTHONPATH:-}"
fi
set -u
export GZ_SIM_SYSTEM_PLUGIN_PATH="$S1_WORK/sim/install/lib${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
