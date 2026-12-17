#!/usr/bin/env bash
# Prepare X11 cookie for Docker GUI (RViz, etc.) and best-effort DDS socket buffers.
set -euo pipefail

XAUTH="${XAUTH:-/tmp/.docker.xauth}"
rm -f "${XAUTH}"
touch "${XAUTH}"
chmod 666 "${XAUTH}" || true

if command -v xauth >/dev/null 2>&1 && [[ -n "${DISPLAY:-}" ]]; then
  xauth nlist "${DISPLAY}" | sed -e 's/^..../ffff/' | xauth -f "${XAUTH}" nmerge - || true
  xhost + local:docker >/dev/null 2>&1 || true
fi

# Autoware DDS sysctl (docs) + TX buffers. Privileged container also applies on shell start.
# https://autowarefoundation.github.io/autoware-documentation/main/installation/additional-settings-for-developers/network-configuration/dds-settings/
if command -v sysctl >/dev/null 2>&1; then
  sudo -n sysctl -q -w \
    net.core.rmem_max=2147483647 \
    net.ipv4.ipfrag_time=3 \
    net.ipv4.ipfrag_high_thresh=134217728 \
    net.core.rmem_default=16777216 \
    net.core.wmem_max=2147483647 \
    net.core.wmem_default=16777216 \
    2>/dev/null \
    || echo "note: DDS sysctl applied inside privileged container on start" >&2
  sudo -n ip link set lo multicast on 2>/dev/null || true
fi

export XAUTH
echo "${XAUTH}"
