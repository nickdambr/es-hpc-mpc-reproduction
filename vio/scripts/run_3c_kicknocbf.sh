#!/bin/bash
# Re-run the logged kick/no-CBF case (variance check).
set -e
CFG=/src/vio/config/quadpayload_3b_calib/estimator_config.yaml
docker run --rm -v $HOME/es_hpc_vio:/src -v $HOME/es_hpc_vio/src:/pkg esvio:phase3b \
    bash /src/vio/scripts/run_cosim.sh $CFG 32 --hover 2.5 --handoff 8 --kick 1.8 \
    --log /src/logs3c/kick_nocbf.csv 2>&1 | grep -E "KICK|DONE|CLOSED|HANDOFF|log"
