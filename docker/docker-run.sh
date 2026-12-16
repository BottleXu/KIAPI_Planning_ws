#!/usr/bin/env bash
# Portable launcher for kiapi/autoware-alpamayo.
# Autoware comes from a host-mounted KIAPI workspace; Alpamayo venvs live in the image.
#
# Usage:
#   ./docker/docker-run.sh
#   KIAPI_WS=/path/to/KIAPI_Planning_ws HF_CACHE=~/.cache/huggingface ./docker/docker-run.sh
#   MOUNT_ALPAMAYO_SRC=1 ALPAMAYO_HOST_DIR=/path/to/alpamayo-autoware ./docker/docker-run.sh

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DEFAULT="$(cd "${SCRIPT_DIR}/.." && pwd)"

IMAGE="${IMAGE:-kiapi/autoware-alpamayo:latest}"
CONTAINER_NAME="${CONTAINER_NAME:-autoware_alpamayo}"

KIAPI_WS="${KIAPI_WS:-${WS_DEFAULT}}"
HF_CACHE="${HF_CACHE:-${HOME}/.cache/huggingface}"
MAP_DIR="${MAP_DIR:-${HOME}/autoware_resource/map}"
AUTOWARE_DATA="${AUTOWARE_DATA:-${HOME}/autoware_data}"
MODELS_DIR="${MODELS_DIR:-${HOME}/autoware_resource/latest/git/models}"
ALPAMAYO_HOST_DIR="${ALPAMAYO_HOST_DIR:-${HOME}/autoware_resource/latest/git/alpamayo-autoware}"
# Set MOUNT_ALPAMAYO_SRC=1 to overlay host alpamayo sources onto the image tree (venvs stay in image).
MOUNT_ALPAMAYO_SRC="${MOUNT_ALPAMAYO_SRC:-0}"

if [[ ! -d "${KIAPI_WS}" ]]; then
  echo "error: KIAPI_WS not found: ${KIAPI_WS}" >&2
  echo "  export KIAPI_WS=/path/to/KIAPI_Planning_ws" >&2
  exit 1
fi

# X11
XAUTH="${XAUTH:-/tmp/.docker.xauth}"
rm -f "${XAUTH}"
touch "${XAUTH}"
if command -v xauth >/dev/null 2>&1 && [[ -n "${DISPLAY:-}" ]]; then
  xauth nlist "${DISPLAY}" | sed -e 's/^..../ffff/' | xauth -f "${XAUTH}" nmerge - || true
  xhost + local:docker >/dev/null 2>&1 || true
fi

MOUNTS=(
  --volume "${KIAPI_WS}:/root/KIAPI_Planning_ws"
  --volume "${HF_CACHE}:/root/.cache/huggingface"
)

[[ -d "${MAP_DIR}" ]] && MOUNTS+=(--volume "${MAP_DIR}:/root/autoware_resource/map")
[[ -d "${AUTOWARE_DATA}" ]] && MOUNTS+=(--volume "${AUTOWARE_DATA}:/root/autoware_data")
[[ -d "${MODELS_DIR}" ]] && MOUNTS+=(--volume "${MODELS_DIR}:/root/models")

if [[ "${MOUNT_ALPAMAYO_SRC}" == "1" ]]; then
  if [[ ! -d "${ALPAMAYO_HOST_DIR}" ]]; then
    echo "error: MOUNT_ALPAMAYO_SRC=1 but ALPAMAYO_HOST_DIR missing: ${ALPAMAYO_HOST_DIR}" >&2
    exit 1
  fi
  # Bind host sources; keep image venvs visible via separate mounts.
  MOUNTS+=(
    --volume "${ALPAMAYO_HOST_DIR}:/opt/alpamayo/alpamayo-autoware"
  )
  echo "note: host alpamayo source mounted; image venvs are hidden unless present on host." >&2
  echo "      Prefer unset MOUNT_ALPAMAYO_SRC to use image-baked a1_5_venv / a2e_venv." >&2
fi

echo "=== kiapi/autoware-alpamayo ==="
echo "  image:     ${IMAGE}"
echo "  KIAPI_WS:  ${KIAPI_WS}"
echo "  HF_CACHE:  ${HF_CACHE}"
echo "  After start:"
echo "    source /root/KIAPI_Planning_ws/install/setup.bash"
echo "    cd \$ALPAMAYO_ROOT"
echo "    # Edge:  VENV=a2e_venv ./run_alpamayo2_edge_node.sh ..."
echo "    # Super: ./run_alpamayo2_node.sh ..."
echo "  If install/ was built on another image and binaries fail, rebuild inside the container:"
echo "    cd /root/KIAPI_Planning_ws && colcon build --symlink-install"
echo "==============================="

# shellcheck disable=SC2086
docker run -it --rm \
  --platform amd64 \
  --privileged \
  --name "${CONTAINER_NAME}" \
  --workdir /root \
  --runtime=nvidia \
  --gpus all \
  --ipc=host \
  --ulimit memlock=-1 \
  --ulimit stack=67108864 \
  --network host \
  --env "DISPLAY=unix${DISPLAY:-}" \
  --env QT_X11_NO_MITSHM=1 \
  --env "XAUTHORITY=${XAUTH}" \
  --env HF_HOME=/root/.cache/huggingface \
  --env AUTOWARE_WS=/root/KIAPI_Planning_ws \
  --env ALPAMAYO_ROOT=/opt/alpamayo/alpamayo-autoware \
  --volume /tmp/.X11-unix:/tmp/.X11-unix \
  --volume "${XAUTH}:${XAUTH}" \
  "${MOUNTS[@]}" \
  "${IMAGE}" \
  bash
