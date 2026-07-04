"""Sync co-simulation run directories from the WSL workspace to data/runs/ (Windows side).
Copies only COMPLETED runs (run.md present -- written at the end of the run) not yet
present locally, generates each new run's fig_summary.png (plot_run.py), and prints the
summary line from run.md. Importable via fetch().

    py sim/fetch_runs.py
"""
import os
import sys
import shutil

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from plot_run import plot_run

# Windows path to the WSL run dirs. Override for your distro/user with the
# ES_HPC_RUNS env var, e.g.
#   set ES_HPC_RUNS=\\wsl.localhost\Ubuntu-22.04\home\<you>\es_hpc_vio\runs
WSL_RUNS = os.environ.get(
    "ES_HPC_RUNS",
    r"\\wsl.localhost\Ubuntu-22.04\home\lionsroar\es_hpc_vio\runs")
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DST = os.path.join(ROOT, "data", "runs")


def rmse_of(rundir):
    md = os.path.join(rundir, "run.md")
    if os.path.exists(md):
        for line in open(md, encoding="utf-8"):
            if "tracking RMSE" in line:
                return line.split("|")[2].strip()
    return ""


def fetch(verbose=True):
    """Copy completed WSL run dirs not yet local (+ per-run figures); return new ids."""
    if not os.path.isdir(WSL_RUNS):
        raise RuntimeError("WSL runs dir not reachable: %s "
                           "(set ES_HPC_RUNS to your \\\\wsl.localhost\\<distro>\\"
                           "home\\<user>\\es_hpc_vio\\runs)" % WSL_RUNS)
    os.makedirs(DST, exist_ok=True)
    new, present = [], []
    for rid in sorted(os.listdir(WSL_RUNS)):
        src = os.path.join(WSL_RUNS, rid)
        dst = os.path.join(DST, rid)
        if not os.path.isdir(src) or not os.path.exists(os.path.join(src, "run.md")):
            continue                          # not a run dir, or still in progress
        if os.path.isdir(dst):
            present.append(rid)
            continue
        shutil.copytree(src, dst)
        plot_run(dst)                         # per-run figures into the run dir
        new.append(rid)
    if verbose:
        print("[fetch] %d new run(s), %d already present -> %s" % (len(new), len(present), DST))
        for rid in new:
            print("   + %-40s  tracking RMSE: %s" % (rid, rmse_of(os.path.join(DST, rid))))
    return new


if __name__ == "__main__":
    try:
        fetch()
    except RuntimeError as e:
        raise SystemExit(str(e))
