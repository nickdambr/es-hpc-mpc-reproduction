#!/bin/bash
# One SELF-CONTAINED co-simulation run. Creates /src/runs/<name>_<UTCstamp>/ holding:
#   run.md + meta.json  (run description + results, written by the node)
#   log.csv             (30 Hz time series)
#   console.log         (node output)   ov.log (OpenVINS output)
#   config/             (exact OpenVINS config used)
# In-container usage (run_cosim.sh stays for the legacy flow):
#   docker run --rm -v ~/es_hpc_vio:/src -v ~/es_hpc_vio/src:/pkg esvio:phase3b \
#       bash /src/vio/scripts/run_sim.sh <config_path> <seconds> <name> [node args...]
set -e
source /catkin_ws/install/setup.bash
CFG="${1:?config_path}"; SECS="${2:?seconds}"; NAME="${3:?run name}"; shift 3

RID="${NAME}_$(date -u +%Y%m%d_%H%M%SZ)"
OUT="/src/runs/${RID}"
mkdir -p "${OUT}"
cp -r "$(dirname "${CFG}")" "${OUT}/config"

ros2 run ov_msckf run_subscribe_msckf --ros-args \
    -p verbosity:=INFO -p use_stereo:=false -p max_cameras:=1 -p config_path:=${CFG} \
    > "${OUT}/ov.log" 2>&1 &
OV=$!
sleep 6
MUJOCO_GL=osmesa python3 /src/sim/closed_loop_node.py --seconds ${SECS} \
    --xml /src/sim/quad_payload_room.xml --outdir "${OUT}" "$@" 2>&1 | tee "${OUT}/console.log" || true
kill ${OV} 2>/dev/null || true; sleep 2; kill -9 ${OV} 2>/dev/null || true
echo "[run_sim] ${RID} -> ${OUT}"
