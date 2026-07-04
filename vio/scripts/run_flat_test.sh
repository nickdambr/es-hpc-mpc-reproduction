#!/bin/bash
# Constant-altitude observability test: bag + OpenVINS + ATE for the two renders
# (flat vs bobbing, both on the enriched-structure scene). Run from WSL.
set -e
# NOTE: esvio:humble, the proven image for the offline bag path -- run_subscribe_msckf
# segfaults at startup under esvio:phase3b in this configuration (save_total_state path)
RUN="docker run --rm -v $HOME/es_hpc_vio:/src -v esvio_data:/data esvio:humble"

for NAME in flat bob; do
  echo "===== $NAME (enriched scene) ====="
  $RUN rm -rf /data/p3a /data/p3a_bag /data/results
  $RUN cp -r /src/phase3_$NAME /data/p3a
  $RUN python3 /src/vio/scripts/folder_to_bag.py /data/p3a /data/p3a_bag
  $RUN bash /src/vio/scripts/run_ov_path.sh /src/vio/config/quadpayload/estimator_config.yaml /data/p3a_bag /data/p3a/groundtruth.txt se3 \
      2>&1 | grep -E "rmse|ratio|est lines|seg 8|seg 16"
done
