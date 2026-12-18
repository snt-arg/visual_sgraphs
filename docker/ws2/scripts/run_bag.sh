#!/usr/bin/env bash
# Container entry point: launch vS-Graphs + YOSO (RViz only with RVIZ=1), play /bag, save the results to /output.
set -eo pipefail
. /opt/ros/jazzy/setup.bash
. /ws/install/setup.bash
set -m   # job control: background jobs get their own process group and do not ignore SIGINT
cd /output
CAM=${CAM:-/camera/realsense}; RGB=$CAM/color; DEPTH=$CAM/aligned_depth_to_color
SHOW_RVIZ=false; [ "${RVIZ:-0}" = 1 ] && SHOW_RVIZ=true
ros2 launch vs_graphs rgbd.launch.py launch_rviz:=$SHOW_RVIZ sensor_config:=${SENSOR:-SMapper_RealSense} \
  rgb_image_topic:=$RGB/image_raw rgb_camera_info_topic:=$RGB/camera_info depth_image_topic:=$DEPTH/image_raw \
  ${PARAMS:+sys_params_file:=$PARAMS} ${LAUNCH_ARGS} \
  > vsgraphs.log 2>&1 &
LAUNCH=$!
python3 /opt/passage/collect_results.py /output > collect.log 2>&1 &
COLLECT=$!
stop() { kill -INT -- -$COLLECT 2>/dev/null || true; wait $COLLECT || true
         kill -INT -- -$LAUNCH 2>/dev/null || true
         for _ in $(seq 20); do kill -0 $LAUNCH 2>/dev/null || return 0; sleep 1; done
         kill -KILL -- -$LAUNCH 2>/dev/null || true; }
trap stop EXIT

echo "== waiting for the segmenter model and the SLAM node"
for i in $(seq 120); do
  kill -0 $LAUNCH 2>/dev/null || { echo "launch died:"; tail -40 vsgraphs.log; exit 1; }
  grep 'process has died' vsgraphs.log && { echo "a node died at start:"; tail -40 vsgraphs.log; exit 1; }
  # the collector creates /tmp/slam_ready once vs_graphs publishes (the ros2 command line tools were slow and flaky here)
  grep -q 'Model loaded' vsgraphs.log && [ -e /tmp/slam_ready ] && break
  [ "$i" = 120 ] && { echo "not ready after 120 tries:"; tail -40 vsgraphs.log; exit 1; }
  sleep 1
done

# the subscribers are reliable, so publish reliably whatever QoS was recorded
for t in $RGB/image_raw $RGB/camera_info $DEPTH/image_raw; do
  printf '%s:\n  reliability: reliable\n  durability: volatile\n  history: keep_last\n  depth: 30\n' "$t"
done > /tmp/qos.yaml
echo "== playing the bag at ${RATE:-1.0}x"
ros2 bag play /bag --clock --rate "${RATE:-1.0}" --qos-profile-overrides-path /tmp/qos.yaml --disable-keyboard-controls \
  ${START:+--start-offset $START} ${DURATION:+--playback-duration $DURATION} \
  --topics $RGB/image_raw $RGB/camera_info $DEPTH/image_raw > play.log 2>&1
sleep 5
kill -0 $LAUNCH 2>/dev/null || { echo "launch died during playback:"; tail -40 vsgraphs.log; exit 1; }
if grep 'process has died' vsgraphs.log | grep -q rviz2; then echo "warning: RViz stopped during the run; the results are not affected"; fi
grep 'process has died' vsgraphs.log | grep -v rviz2 && { echo "a node died, see vsgraphs.log"; exit 1; }
echo "== playback finished, saving"
kill -INT -- -$COLLECT; wait $COLLECT || true
cat collect.log
