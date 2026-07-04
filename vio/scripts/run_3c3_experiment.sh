#!/bin/bash
# Phase-3C.3 experiment (host-side, WSL): the M14 kick made image-level, without vs with
# the FoV CBF in the live NMPC. Runs two full co-simulations and prints the comparison.
set -e
CFG=/src/vio/config/quadpayload_3b/estimator_config.yaml
RUN="docker run --rm -v $HOME/es_hpc_vio:/src -v $HOME/es_hpc_vio/src:/pkg esvio:phase3b"

K="${1:-1.4}"
echo "===== RUN A: kick ${K} m/s, NO CBF ====="
$RUN bash /src/vio/scripts/run_cosim.sh $CFG 34 --kick ${K} 2>&1 | grep -E "KICK|DONE|CLOSED|HANDOFF"
echo "===== RUN B: kick ${K} m/s, WITH FoV CBF ====="
$RUN bash /src/vio/scripts/run_cosim.sh $CFG 34 --kick ${K} --cbf 2>&1 | grep -E "KICK|DONE|CLOSED|HANDOFF"
