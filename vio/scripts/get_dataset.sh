#!/usr/bin/env bash
# Download a VIO sequence and convert the ROS 1 .bag to a ROS 2 bag (OpenVINS-ROS2
# plays ROS 2 bags). Sequences land in ~/es_hpc_vio/datasets/<name>/.
#
#   bash vio/scripts/get_dataset.sh uzhfpv <seq>     # PRIMARY (quadrotor)
#   bash vio/scripts/get_dataset.sh euroc  <seq>     # baseline sanity
#   bash vio/scripts/get_dataset.sh url <name> <bag-url>
#
# Examples:
#   bash vio/scripts/get_dataset.sh uzhfpv indoor_forward_6_snapdragon_with_gt   # PRIMARY
#   bash vio/scripts/get_dataset.sh euroc  V1_01_easy                            # baseline
#
# NOTE: the EuRoC ETH host (robotics.ethz.ch) is frequently down/unreachable; if the
# euroc download times out, use UZH-FPV (different host) instead. UZH-FPV indoor
# forward sequences (snapdragon, with ground truth): 3,5,6,7,9,10 (1.2-2.6 GB).
set -euo pipefail
KIND="${1:?usage: get_dataset.sh <euroc|uzhfpv|url> <seq> [url]}"
SEQ="${2:?missing sequence name}"
DATA="$HOME/es_hpc_vio/datasets"
IMG="${IMG:-esvio:humble}"
mkdir -p "$DATA"

case "$KIND" in
  euroc)
    # EuRoC MAV ROS1 bags (ETH ASL). vicon_room1 => V1_*, vicon_room2 => V2_*, MH => machine_hall
    case "$SEQ" in
      V1_*) SUB="vicon_room1" ;; V2_*) SUB="vicon_room2" ;; MH_*) SUB="machine_hall" ;;
      *) echo "unknown EuRoC seq $SEQ"; exit 1 ;;
    esac
    URL="http://robotics.ethz.ch/~asl-datasets/ijrr_euroc_mav_dataset/${SUB}/${SEQ}/${SEQ}.bag"
    ;;
  uzhfpv)
    URL="http://rpg.ifi.uzh.ch/datasets/uzh-fpv-newer-versions/v3/${SEQ}.bag"
    ;;
  url)
    URL="${3:?for 'url' kind, pass the bag URL as the 3rd arg}"
    ;;
  *) echo "unknown kind $KIND"; exit 1 ;;
esac

BAG="$DATA/${SEQ}.bag"
echo "[get] $URL"
[ -f "$BAG" ] || wget -c -O "$BAG" "$URL"

echo "[convert] ROS1 .bag -> ROS2 bag (rosbags-convert, inside container)"
# --dst-version 8 + --dst-typestore ros2_humble are REQUIRED: rosbags defaults to
# metadata version 9 (Iron/Jazzy), which Humble's rosbag2 cannot parse
# ("yaml-cpp bad conversion" on offered_qos_profiles / type_description_hash).
docker run --rm -v "$DATA":/data -w /data "$IMG" \
  rosbags-convert --src "${SEQ}.bag" --dst "${SEQ}_ros2" \
                  --dst-version 8 --dst-typestore ros2_humble
echo "[done] ROS2 bag at $DATA/${SEQ}_ros2 (verify: ros2 bag info)"
