#!/bin/bash
# Single 3C.3 run: bash run_3c3_single.sh <kick> [--cbf]
CFG=/src/vio/config/quadpayload_3b/estimator_config.yaml
docker run --rm -v $HOME/es_hpc_vio:/src -v $HOME/es_hpc_vio/src:/pkg esvio:phase3b \
    bash /src/vio/scripts/run_cosim.sh $CFG 34 --kick "$1" $2 2>&1 | grep -E "KICK|DONE|CLOSED|HANDOFF"
