#!/usr/bin/env bash
# Run in a Linux container with CAP_SYS_MODULE only when the VM has no vcan.
set -euo pipefail
if modprobe vcan 2>/dev/null; then
  exit 0
fi

release=$(uname -r)
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
cd "$tmp"
shopt -s nullglob

# Docker VMs can ship the Ubuntu kernel while omitting optional modules.
if [[ -d /ws/artifacts ]]; then
  existing=(/ws/artifacts/linux-modules-extra-"$release"_*.deb)
else
  existing=()
fi
if (( ${#existing[@]} == 0 )); then
  apt-get update -qq
  apt-get download "linux-modules-extra-$release"
  existing=(linux-modules-extra-"$release"_*.deb)
fi
dpkg-deb -x "${existing[0]}" "$tmp/modules"
for name in can can-raw can-dev vcan; do
  module=$(find "$tmp/modules" -name "$name.ko*" -print -quit)
  if [[ -n $module && ! -d /sys/module/${name//-/_} ]]; then
    insmod "$module"
  fi
done
test -d /sys/module/vcan
