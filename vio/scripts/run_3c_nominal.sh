#!/bin/bash
# Re-run just the logged nominal co-sim (OpenVINS is stochastic run-to-run).
set -e
CFG=/src/vio/config/quadpayload_3b/estimator_config.yaml
docker run --rm -v $HOME/es_hpc_vio:/src -v $HOME/es_hpc_vio/src:/pkg esvio:phase3b \
    bash /src/vio/scripts/run_cosim.sh $CFG 34 --log /src/logs3c/nominal.csv 2>&1 | grep -E "DONE|CLOSED|HANDOFF|log"
