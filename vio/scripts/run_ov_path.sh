#!/bin/bash
# In-container: run OpenVINS (mono) with an explicit config_path, then evaluate ATE/RPE
# against a ground-truth file. For Phase-3A (rendered nadir camera).
#   docker run --rm -v esvio_data:/data esvio:humble \
#       bash /data/run_ov_path.sh <config_path> <ros2_bag> <gt.txt> [align]
set -e
source /catkin_ws/install/setup.bash
CFG="${1:?config_path}"; BAG="${2:?ros2 bag}"; GT="${3:?ground-truth file}"; ALIGN="${4:-se3}"
mkdir -p /data/results
EST=/data/results/p3a_est.txt

ros2 run ov_msckf run_subscribe_msckf --ros-args \
    -p verbosity:=INFO -p use_stereo:=false -p max_cameras:=1 \
    -p save_total_state:=true -p config_path:=${CFG} \
    -p filepath_est:=${EST} -p filepath_std:=/data/results/p3a_std.txt \
    -p filepath_gt:=/data/results/p3a_gt.txt \
    > /data/results/p3a_ov.log 2>&1 &
LP=$!
sleep 8
ros2 bag play ${BAG} --rate 1.0 --read-ahead-queue-size 1000 || true
sleep 8
kill ${LP} 2>/dev/null || true; sleep 3; kill -9 ${LP} 2>/dev/null || true

echo "[run] est lines: $(grep -vc '^#' ${EST} 2>/dev/null || echo 0)"
echo "[run] ov.log tail:"; tail -10 /data/results/p3a_ov.log
# reorder OpenVINS total-state (t q p v...) -> ov_eval/TUM (t tx ty tz qx qy qz qw)
ESTC=/data/results/p3a_est_tum.txt
echo "# t tx ty tz qx qy qz qw" > "${ESTC}"
awk '!/^#/ {print $1,$6,$7,$8,$2,$3,$4,$5}' "${EST}" >> "${ESTC}"
echo "[eval] === ov_eval error_singlerun ${ALIGN} ==="
ros2 run ov_eval error_singlerun "${ALIGN}" "${GT}" "${ESTC}"
