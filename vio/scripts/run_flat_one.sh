#!/bin/bash
# Single eval with FULL output (debug): bash run_flat_one.sh <flat|bob>
set -e
NAME="${1:?flat|bob}"
RUN="docker run --rm -v $HOME/es_hpc_vio:/src -v esvio_data:/data esvio:humble"
$RUN rm -rf /data/p3a /data/p3a_bag /data/results
$RUN cp -r /src/phase3_$NAME /data/p3a
$RUN python3 /src/vio/scripts/folder_to_bag.py /data/p3a /data/p3a_bag
$RUN bash /src/vio/scripts/run_ov_path.sh /src/vio/config/quadpayload/estimator_config.yaml /data/p3a_bag /data/p3a/groundtruth.txt se3
