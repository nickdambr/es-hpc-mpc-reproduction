#!/bin/bash
# Diagnose which topics ov_msckf actually publishes (run on the offline bag, which inits).
#   docker run --rm -v esvio_data:/data esvio:phase3b bash /data/diag_topics.sh <config> <bag>
source /catkin_ws/install/setup.bash
CFG="$1"; BAG="$2"
ros2 run ov_msckf run_subscribe_msckf --ros-args \
    -p verbosity:=WARNING -p use_stereo:=false -p max_cameras:=1 -p config_path:=${CFG} \
    > /tmp/ov.log 2>&1 &
OV=$!
sleep 5
echo "=== topics (before play) ==="; ros2 topic list
ros2 bag play ${BAG} --rate 1.0 > /dev/null 2>&1 &
BP=$!
sleep 14
echo "=== ov_msckf topics (during play) ==="; ros2 topic list | grep -i ov_msckf
echo "=== odomimu hz ==="; timeout 4 ros2 topic hz /ov_msckf/odomimu || echo "(no /ov_msckf/odomimu)"
echo "=== poseimu hz ==="; timeout 4 ros2 topic hz /ov_msckf/poseimu || echo "(no /ov_msckf/poseimu)"
kill ${OV} ${BP} 2>/dev/null; pkill -9 -f run_subscribe 2>/dev/null; sleep 1
echo "done"
