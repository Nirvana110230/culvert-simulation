#!/usr/bin/env bash
# Dedicated WSL mount layer over an existing Jammy/Humble installation.
set -euo pipefail
[[ $EUID == 0 ]] || { echo '请通过 wsl -u root 调用此脚本' >&2; exit 2; }
operation=${1:-}
shift
if [[ $operation != run && $operation != setup ]]; then
  echo '用法：wsl-overlay.sh setup <Linux 用户> 或 wsl-overlay.sh run <Linux 用户> 命令 [参数...]' >&2
  exit 2
fi
user=${1:?missing Linux username}
shift
uid="$(id -u "$user")"
gid="$(id -g "$user")"
[[ $uid -ge 1000 ]] || { echo '请输入常规 WSL 用户' >&2; exit 2; }
home="$(getent passwd "$uid" | cut -d : -f 6)"
base=/var/lib/culvert-s1-overlay
source="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)"
install -d -m 0700 "$base" "$base/work"
install -d -m 0755 "$base/upper"
mkdir -p "$base/root"
(
  flock -x 9
  if ! mountpoint -q "$base/root"; then
    mount -t overlay overlay -o "lowerdir=/,upperdir=$base/upper,workdir=$base/work" "$base/root"
  fi
  [[ $(findmnt -nro FSTYPE --mountpoint "$base/root") == overlay ]]
  for path in /dev /dev/pts /dev/shm /proc /sys /home /mnt/wsl /mnt/wslg /tmp/.X11-unix /usr/lib/wsl/lib /usr/lib/wsl/drivers; do
    if [[ -d "$path" && -d "$base/root$path" ]] && ! mountpoint -q "$base/root$path"; then
      mount --bind "$path" "$base/root$path"
    fi
  done
) 9>"$base/mount.lock"

if [[ $operation == setup ]]; then
  [[ "$source" == "$home/"* ]]
  unset http_proxy https_proxy HTTP_PROXY HTTPS_PROXY ALL_PROXY
  # Suppress service starts only inside the overlay package environment.
  if [[ ! -e "$base/root/usr/sbin/policy-rc.d" ]]; then
    printf '#!/bin/sh\nexit 101\n' > "$base/root/usr/sbin/policy-rc.d"
    chmod 0755 "$base/root/usr/sbin/policy-rc.d"
  fi
  exec chroot "$base/root" /usr/bin/env S1_APT_DIRECT=1 S1_APT_IN_OVERLAY=1 bash "$source/setup.sh" "$@"
fi
exec chroot --userspec="$uid:$gid" --groups="$gid" "$base/root" \
  /usr/bin/env HOME="$home" USER="$user" LOGNAME="$user" \
  DISPLAY="${DISPLAY:-:0}" WAYLAND_DISPLAY="${WAYLAND_DISPLAY:-wayland-0}" \
  XDG_RUNTIME_DIR="/mnt/wslg/runtime-dir" \
  /bin/bash -c 'cd "$HOME"; exec "$@"' _ "$@"
