#!/usr/bin/env bash
# Prepare X11 cookie for Docker GUI (RViz, etc.).
set -euo pipefail

XAUTH="${XAUTH:-/tmp/.docker.xauth}"
rm -f "${XAUTH}"
touch "${XAUTH}"
chmod 666 "${XAUTH}" || true

if command -v xauth >/dev/null 2>&1 && [[ -n "${DISPLAY:-}" ]]; then
  xauth nlist "${DISPLAY}" | sed -e 's/^..../ffff/' | xauth -f "${XAUTH}" nmerge - || true
  xhost + local:docker >/dev/null 2>&1 || true
fi

export XAUTH
echo "${XAUTH}"
