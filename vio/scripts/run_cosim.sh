#!/bin/bash
# Phase-3B (WIP): launch OpenVINS + the co-sim node in one container (shared ROS2 graph).
#   docker run --rm -v ~/es_hpc_vio:/src -v ~/es_hpc_vio/src:/pkg esvio:phase3b \
#       bash /src/vio/scripts/run_cosim.sh /src/vio/config/quadpayload_3b/estimator_config.yaml 25
# OpenVINS initializes live on the rendered stream; the full closed loop is WIP (see
# sim/PHASE3B.md). quadpayload_3b/ uses static init (the live co-sim feeds a hover + pop).
set -e
source /catkin_ws/install/setup.bash
CFG="${1:?config_path}"; SECS="${2:-30}"

ros2 run ov_msckf run_subscribe_msckf --ros-args \
    -p verbosity:=INFO -p use_stereo:=false -p max_cameras:=1 -p config_path:=${CFG} \
    > /tmp/ov.log 2>&1 &
OV=$!
sleep 6
echo "--- ov_msckf topics ---"; ros2 topic list | grep -i ov_msckf || echo "(none yet)"
MUJOCO_GL=osmesa python3 /src/sim/closed_loop_node.py --seconds ${SECS} --xml /src/sim/quad_payload_room.xml "${@:3}" || true
kill ${OV} 2>/dev/null || true; sleep 2; kill -9 ${OV} 2>/dev/null || true
echo "--- ov.log tail ---"; tail -20 /tmp/ov.log
