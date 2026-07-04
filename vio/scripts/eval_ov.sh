#!/bin/bash
# In-container evaluator: reorder the OpenVINS total-state estimate into the ov_eval
# trajectory format and compute ATE/RPE against ground-truth.
#
#   docker run --rm -v esvio_data:/data esvio:humble \
#       bash /data/eval_ov.sh <bag_name> <gt_path_in_image> [align_mode]
#
# e.g. gt for uzhfpv:  /catkin_ws/src/open_vins/ov_data/uzhfpv_indoor/indoor_forward_6_snapdragon_with_gt.txt
#      align_mode:     se3 (6-DoF) or posyaw (4-DoF, gravity-aware -- more correct for VIO)
set -e
source /catkin_ws/install/setup.bash
BAG="${1:?bag name e.g. indoor_forward_6_ros2_v8}"
GT="${2:?full path to GT file}"
ALIGN="${3:-se3}"
EST=/data/results/${BAG}_est.txt
ESTC=/data/results/${BAG}_est_tum.txt

# OpenVINS total-state columns: t q(4: qx qy qz qw) p(3: px py pz) v bg ba ... ->
# ov_eval/TUM format: t tx ty tz qx qy qz qw
echo "# timestamp(s) tx ty tz qx qy qz qw" > "${ESTC}"
awk '!/^#/ {print $1, $6, $7, $8, $2, $3, $4, $5}' "${EST}" >> "${ESTC}"
echo "[eval] est lines: $(grep -vc '^#' ${ESTC})   gt lines: $(grep -vc '^#' ${GT})"
echo "[eval] === ov_eval error_singlerun ${ALIGN} ==="
ros2 run ov_eval error_singlerun "${ALIGN}" "${GT}" "${ESTC}"
