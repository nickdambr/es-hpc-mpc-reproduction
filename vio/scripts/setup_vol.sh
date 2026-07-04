#!/bin/bash
# Copy a converted ROS2 bag from the (slow) workspace bind mount into the (fast) Docker
# named volume `esvio_data`. Run OpenVINS from the volume, NOT from a WSL bind mount:
# Docker's engine runs in its own WSL2 distro, so bind-mounting the Ubuntu distro is
# cross-distro 9p and slow -- it starves rosbag2_player and makes OpenVINS DIVERGE.
# From the volume the run is real-time and accurate.
#
#   docker run --rm -v ~/es_hpc_vio:/src -v esvio_data:/data \
#       -v "$PWD/vio/scripts":/scripts esvio:humble bash /scripts/setup_vol.sh <bag_dir>
set -e
BAG="${1:?ros2 bag dir name e.g. indoor_forward_6_ros2_v8}"
mkdir -p /data/datasets /data/results
echo "[vol] copying ${BAG} into the volume (one-time; reads the slow bind mount)..."
cp -rn /src/datasets/${BAG} /data/datasets/
echo "VOL_READY"
ls -la /data/datasets/${BAG}
