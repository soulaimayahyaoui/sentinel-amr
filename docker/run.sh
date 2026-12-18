#!/usr/bin/env bash
# Run the container with access to the host display (Linux / X11).
set -euo pipefail
xhost +local:docker > /dev/null 2>&1 || true
docker run -it --rm \
  --net=host \
  --env DISPLAY="${DISPLAY}" \
  --env QT_X11_NO_MITSHM=1 \
  --volume /tmp/.X11-unix:/tmp/.X11-unix:rw \
  --volume "${HOME}/sentinel_maps:/root/sentinel_maps" \
  --volume "${HOME}/sentinel_reports:/root/.ros/sentinel_reports" \
  --device /dev/dri \
  sentinel-amr "$@"
