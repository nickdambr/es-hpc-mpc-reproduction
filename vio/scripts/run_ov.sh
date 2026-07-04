#!/bin/bash
# In-container OpenVINS runner (mount the data volume at /data and run this inside
# esvio:humble). Runs run_subscribe_msckf DIRECTLY rather than via subscribe.launch.py,
# because the launch omits the filepath_* node params -- so save_total_state would
# default to the relative "state_estimate.txt" whose empty parent_path() crashes
# boost create_directories. We pass absolute filepath_* under /data/results.
#
#   docker run --rm -v esvio_data:/data esvio:humble \
#       bash /data/run_ov.sh <config> <ros2_bag_dir_name> [play_rate]
#
# Use a Docker NAMED VOLUME (not a bind mount of the WSL fs): Docker's engine runs in
# its own WSL2 distro, so bind-mounting the Ubuntu distro is cross-distro and slow,
# which starves rosbag2_player and makes OpenVINS diverge. From the fast volume,
# rate 1.0 runs real-time (~1 ms behind) and the estimate is accurate.
set -e
source /catkin_ws/install/setup.bash
CONFIG="${1:?config e.g. uzhfpv_indoor}"
BAG="${2:?ros2 bag dir under /data/datasets}"
RATE="${3:-1.0}"
mkdir -p /data/results
CFG=/catkin_ws/src/open_vins/config/${CONFIG}/estimator_config.yaml
EST=/data/results/${BAG}_est.txt
STD=/data/results/${BAG}_std.txt
GT=/data/results/${BAG}_gt.txt

echo "[run] starting run_subscribe_msckf (config=$CONFIG) ..."
ros2 run ov_msckf run_subscribe_msckf --ros-args \
    -p verbosity:=INFO \
    -p use_stereo:=true \
    -p max_cameras:=2 \
    -p save_total_state:=true \
    -p config_path:=${CFG} \
    -p filepath_est:=${EST} \
    -p filepath_std:=${STD} \
    -p filepath_gt:=${GT} \
    > /data/results/${BAG}_ov.log 2>&1 &
LP=$!
sleep 8   # let the node initialise and subscribe

echo "[run] playing bag /data/datasets/${BAG} at rate ${RATE} ..."
ros2 bag play /data/datasets/${BAG} --rate ${RATE} --read-ahead-queue-size 1000 || true
sleep 8   # let the last updates flush (each state line is std::endl-flushed)

kill ${LP} 2>/dev/null || true
sleep 3
kill -9 ${LP} 2>/dev/null || true

echo "[run] results dir:"; ls -la /data/results/
echo "[run] est lines:"; wc -l ${EST} 2>/dev/null || echo "NO EST FILE"
echo "[run] ov.log tail:"; tail -8 /data/results/${BAG}_ov.log 2>/dev/null || true
