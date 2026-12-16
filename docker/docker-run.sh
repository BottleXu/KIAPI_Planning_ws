#!/usr/bin/env bash
# Portable launcher via Docker Compose (see compose.yaml).
# KIAPI Autoware + alpamayo-autoware are host-mounted; Alpamayo venvs live in the image.
#
# Usage:
#   ./docker/docker-run.sh
#   KIAPI_WS=/path/to/KIAPI_Planning_ws ALPAMAYO_HOST_DIR=/path/to/alpamayo-autoware ./docker/docker-run.sh
#   docker compose -f docker/compose.yaml run --rm autoware   # after ./docker/prepare-x11.sh

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DEFAULT="$(cd "${SCRIPT_DIR}/.." && pwd)"

export IMAGE="${IMAGE:-kiapi/autoware-alpamayo:latest}"
export CONTAINER_NAME="${CONTAINER_NAME:-autoware_alpamayo}"
export KIAPI_WS="${KIAPI_WS:-${WS_DEFAULT}}"
export HF_CACHE="${HF_CACHE:-${HOME}/.cache/huggingface}"
export MAP_DIR="${MAP_DIR:-${HOME}/autoware_resource/map}"
export AUTOWARE_DATA="${AUTOWARE_DATA:-${HOME}/autoware_data}"
export MODELS_DIR="${MODELS_DIR:-${HOME}/autoware_resource/latest/git/models}"
export ALPAMAYO_HOST_DIR="${ALPAMAYO_HOST_DIR:-${HOME}/autoware_resource/latest/git/alpamayo-autoware}"
export XAUTH="${XAUTH:-/tmp/.docker.xauth}"

if [[ ! -d "${KIAPI_WS}" ]]; then
  echo "error: KIAPI_WS not found: ${KIAPI_WS}" >&2
  echo "  export KIAPI_WS=/path/to/KIAPI_Planning_ws" >&2
  exit 1
fi

if [[ ! -d "${ALPAMAYO_HOST_DIR}" ]]; then
  echo "error: ALPAMAYO_HOST_DIR not found: ${ALPAMAYO_HOST_DIR}" >&2
  echo "  export ALPAMAYO_HOST_DIR=/path/to/alpamayo-autoware" >&2
  exit 1
fi

# X11 cookie for RViz / GUI
# shellcheck source=/dev/null
source "${SCRIPT_DIR}/prepare-x11.sh" >/dev/null

echo "=== kiapi/autoware-alpamayo (compose) ==="
echo "  image:            ${IMAGE}"
echo "  KIAPI_WS:         ${KIAPI_WS}"
echo "  ALPAMAYO_HOST_DIR:${ALPAMAYO_HOST_DIR}"
echo "  HF_CACHE:         ${HF_CACHE}"
echo "  After start:"
echo "    source /root/KIAPI_Planning_ws/install/setup.bash"
echo "    cd \$ALPAMAYO_ROOT"
echo "    # Edge:  VENV=\$A2E_VENV ./run_alpamayo2_edge_node.sh ..."
echo "    # Super: ./run_alpamayo2_node.sh ..."
echo "  If install/ was built on another image and binaries fail, rebuild inside the container:"
echo "    cd /root/KIAPI_Planning_ws && colcon build --symlink-install"
echo "========================================"

cd "${SCRIPT_DIR}"
exec docker compose -f "${SCRIPT_DIR}/compose.yaml" run --rm --name "${CONTAINER_NAME}" autoware
