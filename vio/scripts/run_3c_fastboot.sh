#!/bin/bash
# Fast-bootstrap option test: calibration fixed from previous runs -> short hover (2.5 s)
# and early handoff (8 s). Usage: bash run_3c_fastboot.sh [extra node args...]
set -e
CFG=/src/vio/config/quadpayload_3b_calib/estimator_config.yaml
docker run --rm -v $HOME/es_hpc_vio:/src -v $HOME/es_hpc_vio/src:/pkg esvio:phase3b \
    bash /src/vio/scripts/run_cosim.sh $CFG 28 --hover 2.5 --handoff 8 "$@" \
    2>&1 | grep -E "KICK|DONE|CLOSED|HANDOFF|log"
