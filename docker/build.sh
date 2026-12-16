#!/usr/bin/env bash
# Build kiapi/autoware-alpamayo:latest
#
# Local alpamayo (default):
#   ./docker/build.sh
#   ALPAMAYO_CONTEXT=/path/to/alpamayo-autoware ./docker/build.sh
#
# Remote GitHub:
#   ALPAMAYO_CONTEXT=https://github.com/BottleXu/alpamayo-autoware.git ./docker/build.sh

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
IMAGE="${IMAGE:-kiapi/autoware-alpamayo:latest}"
ALPAMAYO_CONTEXT="${ALPAMAYO_CONTEXT:-${HOME}/autoware_resource/latest/git/alpamayo-autoware}"

if [[ "${ALPAMAYO_CONTEXT}" != http* && ! -d "${ALPAMAYO_CONTEXT}" ]]; then
  echo "error: ALPAMAYO_CONTEXT not found: ${ALPAMAYO_CONTEXT}" >&2
  echo "  set ALPAMAYO_CONTEXT to a local clone or https://github.com/BottleXu/alpamayo-autoware.git" >&2
  exit 1
fi

echo "Building ${IMAGE}"
echo "  Dockerfile: ${SCRIPT_DIR}/Dockerfile"
echo "  alpamayo:   ${ALPAMAYO_CONTEXT}"

DOCKER_BUILDKIT=1 docker build \
  -t "${IMAGE}" \
  -f "${SCRIPT_DIR}/Dockerfile" \
  --build-context "alpamayo=${ALPAMAYO_CONTEXT}" \
  "${SCRIPT_DIR}"

echo "Done: ${IMAGE}"
docker images "${IMAGE}" --format 'table {{.Repository}}:{{.Tag}}\t{{.Size}}'
