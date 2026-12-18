#!/usr/bin/env bash
# Run vS-Graphs on AsierRosbag and stop before tracking is lost (at ~382 s, bare wall):  docker/ws2/run_asier.sh [out_dir]
#   RVIZ=1 docker/ws2/run_asier.sh     show RViz on your ws2 desktop (also works from ssh while that desktop is open)
#   DURATION=200                       stop earlier (default 380 s); RATE, START, PARAMS, LAUNCH_ARGS: see run.sh
# Without out_dir, every run gets a new folder: ~/results/vsgraphs_passage/asier380_01, _02, ...
set -euo pipefail
BAG=${BAG:-$HOME/datasets/luxemburgo_real/vsgraphs/AsierRosbag}
export DURATION=${DURATION:-380}
OUT=${1:-}
if [ -z "$OUT" ]; then
  n=1
  while OUT=$HOME/results/vsgraphs_passage/asier${DURATION}_$(printf %02d $n); [ -e "$OUT" ]; do n=$((n + 1)); done
fi
if [ "${RVIZ:-0}" = 1 ] && [ -z "${DISPLAY:-}" ]; then   # started from ssh: use this user's own open desktop
  X=$(ps -C Xwayland -o user:32=,args= | awk -v u="$(id -un)" '$1 == u' | head -1)
  DISPLAY=$(grep -oE ' :[0-9]+' <<< "$X" | head -1 | tr -d ' ') || true
  XAUTHORITY=$(sed -nE 's/.* -auth ([^ ]+).*/\1/p' <<< "$X")
  export DISPLAY XAUTHORITY
fi
echo "== playing the first $DURATION s of $(basename "$BAG"); results: $OUT"
exec "$(dirname "$(realpath "$0")")/run.sh" "$BAG" "$OUT"
