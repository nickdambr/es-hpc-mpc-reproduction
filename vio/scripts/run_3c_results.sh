#!/bin/bash
# Generate the paper-style Phase-3 result logs: three logged co-simulations.
# Logs land in ~/es_hpc_vio/logs3c/*.csv (copy them to data/phase3_logs/ on Windows
# and plot with sim/plot_phase3_results.py).
set -e
# fast-bootstrap configuration (calibration fixed from previous runs): hover 2.5 s,
# handoff 8 s -- the best-performing setup (see sim/PHASE3B.md). Each run lands in its
# own self-contained dir under ~/es_hpc_vio/runs/ (run.md, meta.json, log.csv, logs,
# config copy); fetch to Windows with: py sim/fetch_runs.py
CFG=/src/vio/config/quadpayload_3b_calib/estimator_config.yaml
OPT="--hover 2.5 --handoff 8"
RUN="docker run --rm -v $HOME/es_hpc_vio:/src -v $HOME/es_hpc_vio/src:/pkg esvio:phase3b"

echo "===== nominal (no kick) ====="
$RUN bash /src/vio/scripts/run_sim.sh $CFG 32 nominal $OPT 2>&1 | grep -E "DONE|CLOSED|HANDOFF|run_sim"
echo "===== kick 1.8, no CBF ====="
$RUN bash /src/vio/scripts/run_sim.sh $CFG 32 kick_nocbf $OPT --kick 1.8 2>&1 | grep -E "KICK|DONE|CLOSED|HANDOFF|run_sim"
echo "===== kick 1.8, with CBF ====="
$RUN bash /src/vio/scripts/run_sim.sh $CFG 32 kick_cbf $OPT --kick 1.8 --cbf 2>&1 | grep -E "KICK|DONE|CLOSED|HANDOFF|run_sim"
echo "===== fetch 3A est/gt from the volume ====="
docker run --rm -v esvio_data:/data -v $HOME/es_hpc_vio:/out esvio:phase3b \
    bash -c "cp /data/results/p3a_est_tum.txt /out/logs3c/ 2>/dev/null; cp /data/p3a/groundtruth.txt /out/logs3c/p3a_gt.txt 2>/dev/null; ls /out/logs3c/"
