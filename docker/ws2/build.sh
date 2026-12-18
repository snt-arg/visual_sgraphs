#!/usr/bin/env bash
# Build the image on ws2 from this checkout:  docker/ws2/build.sh [extra docker build args]
set -euo pipefail
REPO=$(realpath "$(dirname "$0")/../..")
exec docker build --network=host --progress=plain -t "${IMAGE:-vsgraphs:passage}" \
  -f "$REPO/docker/ws2/Dockerfile" --build-arg JOBS="${JOBS:-16}" "$@" "$REPO"
