#!/usr/bin/env bash
set -euo pipefail
[[ "$EUID" -eq 0 ]] || { echo "用法：sudo ./setup.sh"; exit 2; }
source /etc/os-release
[[ "$ID:$VERSION_ID:$(dpkg --print-architecture)" == ubuntu:22.04:amd64 ]] ||
  { echo "此安装入口要求 Ubuntu 22.04 amd64"; exit 2; }
if dpkg-query -W -f='${db:Status-Status} ${Package}\n' 'ros-humble-ros-gz*' 2>/dev/null |
  grep -E '^installed ros-humble-ros-gz($|[-_])'; then
  echo "此环境已装 Fortress 版 ros_gz，需使用隔离的 Harmonic 环境。"
  exit 2
fi
test -f /opt/ros/humble/setup.bash || { echo "请先安装 ROS 2 Humble Desktop"; exit 2; }
key="$(mktemp)"
trap 'rm -f "$key"' EXIT
curl -fsSL --retry 2 https://packages.osrfoundation.org/gazebo.gpg -o "$key"
fingerprint="$(gpg --show-keys --with-colons "$key" | awk -F: '$1=="fpr" && !seen++ {print $10}')"
[[ "$fingerprint" == D2486D2DD83DB69272AFE98867170598AF249743 ]]
install -m 0644 "$key" /usr/share/keyrings/culvert-s1-gazebo.gpg
printf '%s\n' 'deb [arch=amd64 signed-by=/usr/share/keyrings/culvert-s1-gazebo.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable jammy main' \
  > /etc/apt/sources.list.d/culvert-s1-gazebo.list
apt_get=(apt-get -o Acquire::Retries=2 -o Acquire::Languages=none)
if [[ "${S1_APT_DIRECT:-0}" == 1 ]]; then
  apt_get+=(-o Acquire::http::Proxy=DIRECT -o Acquire::https::Proxy=DIRECT)
fi
root="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
mapfile -t locked < "$root/config/apt-roots.txt"
packages=("${locked[@]}" libgz-sim8-dev libgz-transport13-dev nlohmann-json3-dev
  python3-colcon-common-extensions build-essential cmake git mesa-utils python3-yaml
  python3-matplotlib python3-opencv ros-humble-rviz2 ros-humble-rosbag2
  ros-humble-teleop-twist-keyboard libfmt-dev libpcl-dev libopencv-dev
  libboost-thread-dev libeigen3-dev ros-humble-pcl-conversions ros-humble-cv-bridge
  ros-humble-image-transport)
"${apt_get[@]}" update
plan="$("${apt_get[@]}" -s install "${packages[@]}")"
if [[ "${S1_APT_IN_OVERLAY:-0}" != 1 ]] && grep -q '^Remv ' <<<"$plan"; then
  grep '^Remv ' <<<"$plan"
  echo '安装计划需要移除原有包。请使用 Windows 的 OverlayFS 入口。'
  exit 2
fi
if [[ "${S1_APT_DIRECT:-0}" == 1 ]]; then
  python3 "$root/tools/prefetch.py" "${packages[@]}"
fi
DEBIAN_FRONTEND=noninteractive "${apt_get[@]}" install -y "${packages[@]}"
gz sim --version
