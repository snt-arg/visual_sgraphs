#!/usr/bin/env bash
# Run vS-Graphs with passage detection on an RGB-D bag, headless by default:  docker/ws2/run.sh [bag_dir] [out_dir]
#   RATE=0.5     playback speed (default 1.0)        DURATION=60  play only the first N seconds (default: all)
#   START=100    start offset in seconds             PARAMS=file  use another system_params.yaml
#   RVIZ=1       show RViz live; start it from a terminal inside the ws2 desktop (remote-env rdp ws2)
#   CAM=/camera/camera SENSOR=RealSense_D435i   camera topic prefix and config/RGB-D/<SENSOR>.yaml (AutoSense);
#                defaults: /camera/realsense and SMapper_RealSense
#   LAUNCH_ARGS="name:=value ..."                    extra arguments for rgbd.launch.py
# No host network: the container has its own, so its ROS topics never mix with other users'.
set -euo pipefail
BAG=$(realpath "${1:-$HOME/datasets/luxemburgo_real/smapper/David_-_13_pass_3-1970_01_01-01_13_55}")
OUT=${2:-$HOME/results/vsgraphs_passage/$(basename "$BAG")}
mkdir -p "$OUT"; OUT=$(realpath "$OUT")
PARAMS_MOUNT=()
[ -n "${PARAMS:-}" ] && PARAMS_MOUNT=(-v "$(realpath "$PARAMS")":/params.yaml:ro -e PARAMS=/params.yaml)
DISPLAY_ARGS=()
if [ "${RVIZ:-0}" = 1 ]; then
  if [ -z "${DISPLAY:-}" ]; then
    echo "RVIZ=1 needs a screen, but DISPLAY is not set. Open the desktop (remote-env rdp ws2) and run this in a terminal there." >&2
    exit 1
  fi
  # only this user's own X socket and cookie (read-only); same hostname, because the cookie can be tied to it
  XSOCK=/tmp/.X11-unix/X$(sed -E 's/^[^:]*:([0-9]+).*/\1/' <<< "$DISPLAY")
  [ -S "$XSOCK" ] || { echo "RVIZ=1: no local screen at $XSOCK (DISPLAY=$DISPLAY); ssh X forwarding is not supported" >&2; exit 1; }
  DISPLAY_ARGS=(-e RVIZ=1 -e DISPLAY="$DISPLAY" -v "$XSOCK":"$XSOCK" --hostname "$(hostname)"
    -e QT_QPA_PLATFORM=xcb -e QT_X11_NO_MITSHM=1 -e NVIDIA_DRIVER_CAPABILITIES=all)
  XAUTH=${XAUTHORITY:-$HOME/.Xauthority}
  [ -f "$XAUTH" ] && DISPLAY_ARGS+=(-v "$XAUTH":/tmp/.Xauthority_host:ro -e XAUTHORITY=/tmp/.Xauthority_host)
fi
exec docker run --rm --init --name "${NAME:-$(id -un)-vsgraphs-passage}" --gpus all --shm-size 8g \
  --user "$(id -u):$(id -g)" -e HOME=/tmp -e MPLCONFIGDIR=/tmp -e ROS_LOG_DIR=/output/ros_logs \
  -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  -e RATE="${RATE:-1.0}" -e DURATION="${DURATION:-}" -e START="${START:-}" -e CAM="${CAM:-/camera/realsense}" -e SENSOR="${SENSOR:-SMapper_RealSense}" -e LAUNCH_ARGS="${LAUNCH_ARGS:-}" \
  "${PARAMS_MOUNT[@]}" "${DISPLAY_ARGS[@]}" -v "$BAG":/bag:ro -v "$OUT":/output "${IMAGE:-vsgraphs:passage}"
