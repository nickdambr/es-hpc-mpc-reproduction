#!/usr/bin/env bash
# Smoke-test the esvio:humble build using OpenVINS' built-in simulator (no dataset):
# runs the full MSCKF estimator on a synthetic trajectory and prints the per-update
# error-to-ground-truth (deg, m), validating ROS2 + OpenVINS end to end.
#
#   bash vio/scripts/sim_smoke.sh [config]      # default config: rpng_sim
#
# Use the rpng_sim config: it carries the simulator parameters (sim_traj_path,
# sim_freq_cam, ...). The real-dataset configs (euroc_mav, uzhfpv_*) do NOT, so
# run_simulation aborts with "unable to parse all parameters" on those.
set -euo pipefail
CONFIG="${1:-rpng_sim}"
IMG="${IMG:-esvio:humble}"

# Run from /catkin_ws so the config's relative sim trajectory path
# (src/open_vins/ov_data/sim/udel_gore.txt) resolves; the config is passed as the
# ROS2 parameter `config_path` (a bare positional arg is NOT accepted).
docker run --rm "$IMG" bash -lc "
  source /catkin_ws/install/setup.bash &&
  cd /catkin_ws &&
  ros2 run ov_msckf run_simulation --ros-args \
    -p config_path:=/catkin_ws/src/open_vins/config/${CONFIG}/estimator_config.yaml
"
