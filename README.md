# ES-HPC-MPC — Reproduction & Extension (Software Package)

Python reproduction of:

> L. F. Recalde, M. Sarvaiya, G. Loianno, G. Li — *"ES-HPC-MPC: Exponentially
> Stable Hybrid Perception-Constrained MPC for Quadrotor With Suspended
> Payloads"*, IEEE RA-L, vol. 11, no. 1, pp. 266–273, Jan. 2026.

Author: Niccolò D'Ambrosio (2001431) · *Aerial Robotics for Physical
Interaction and Manipulation*, Sapienza — DIAG (Prof. A. Franchi,
Dr. B. Bazzana), A.Y. 2025–26. Exam project for paper P19.

## What this is

The paper's **complete system**, rebuilt and running: the 3D
quadrotor–cable–payload loop closed through a **real VIO (OpenVINS) on
rendered onboard images**, with the payload measured **in the image** — no
ground truth anywhere in the measurement chain. Every result in the report
runs on the paper-faithful **19-state hybrid plant** (torque-level attitude +
body-rate inner loop, taut/slack guard, impact reset).

## Layout

| layer | role |
|---|---|
| `src/es_hpc_mpc/` | all the mathematics: hybrid dynamics, ES-CLF (eqs. 12–29), FoV CBF (eqs. 30–31), NMPC, §V estimators (UKF, ξ-EKF, eq.-35 detector) |
| `sim/` | the co-simulation: closed-loop node, NMPC builders (IPOPT + acados), truth-feedback bench, plotting |
| `vio/` | OpenVINS pipeline: Dockerfiles, configs, run scripts (WSL2 + Docker) |
| `tests/` | pytest: geometry/dynamics invariants, perception, NMPC smoke, estimators |

## Prerequisites (from a bare Windows PC)

Two independent run paths — pick what you need.

**Bench only (recommended first) — needs just Python.** Install **Python 3.9**
(registers the `py` launcher); that is the *only* prerequisite for the bench:

```
winget install -e --id Python.Python.3.9
```

**Live co-simulation — also needs WSL2 + Docker:**

1. `wsl --install` — run in an **elevated** PowerShell, then reboot. After the
   reboot, run `wsl.exe -d Ubuntu` once to start the distro and set your Linux
   username + password. If that errors, run `wsl --update` (also elevated) and
   retry `wsl.exe -d Ubuntu`.
2. Install Docker Desktop: `winget install -e --id Docker.DockerDesktop`. Then
   **start Docker Desktop** and wait until the whale icon reads *Engine running*
   — `docker` only works inside WSL while Docker Desktop is up. Open its
   **Settings** (gear icon, top-right) → **Resources** → **WSL integration**;
   under *"Enable integration with additional distros"* flip the toggle next to
   your Ubuntu distro **on**, then click **Apply & restart**. (If Ubuntu is your
   default distro, the *"…with my default WSL distro"* toggle at the top does the
   same.) Verify in the Ubuntu shell: `docker --version` must print a version,
   not *"could not be found in this WSL 2 distro"*. If `docker` instead prints
   *permission denied … /var/run/docker.sock* (the distro was already running
   when you enabled integration), run `wsl --shutdown` in **Windows PowerShell**,
   reopen the Ubuntu shell, and test with `docker run --rm hello-world` — the
   integration only takes effect on a freshly-restarted distro, and Docker
   Desktop must be running.
3. Put this repo in the WSL Ubuntu home **as `~/es_hpc_vio`**. The unzipped
   folder is called `es_hpc_mpc`, so it must be **renamed** to `es_hpc_vio` —
   its contents (`src/ sim/ vio/ …`) sit directly in `~/es_hpc_vio`, *not*
   nested in a subfolder. Copy the unzipped folder into the Ubuntu home
   (`\\wsl.localhost\Ubuntu\home\<you>\`), then in the Ubuntu shell:
   ```
   mv ~/es_hpc_mpc ~/es_hpc_vio
   ls ~/es_hpc_vio      # must show: pyproject.toml  src  sim  vio  tests
   ```
   (Or `git clone` it straight to `~/es_hpc_vio` once you create the GitHub
   repo.) Keep it under `~` (the Linux filesystem), not `/mnt/c`, and run all
   `docker` commands **from inside the Ubuntu shell**.

Building the two images is heavy: `esvio:humble` pulls ROS 2 Humble and builds
OpenVINS from source (~20–40 min), `esvio:phase3b` adds acados + MuJoCo
(~15–30 min), ~10–15 GB on disk total.

**All-in-one from Ubuntu (single copy, no Windows needed).** The bench is plain
Python — it runs inside WSL too. So once the repo is at `~/es_hpc_vio` (co-sim
step 3) you can do *everything* from the Ubuntu shell, no second copy on
Windows. Just replace `py` with `python3` and install into a virtualenv
(newer Ubuntu blocks `pip` into the system Python).

First get a **supported Python (3.10–3.12) as your default `python3`** plus the
venv package — on a bare Ubuntu `python3 -m venv` won't create the environment
without them:

```
sudo apt update && sudo apt install -y python3 python3-venv python3-pip
python3 --version        # must be 3.10–3.12
```

If `python3` is outside 3.10–3.12 (e.g. a newer 3.13, whose casadi/MuJoCo wheels
may be missing), install a supported one and make it the default:

```
sudo add-apt-repository -y ppa:deadsnakes/ppa
sudo apt install -y python3.12 python3.12-venv
sudo update-alternatives --install /usr/bin/python3 python3 /usr/bin/python3.12 1
sudo update-alternatives --config python3
```

At the `--config python3` prompt, type the number of the row whose path is
`/usr/bin/python3.12` — it is listed as *manual mode*. Do **not** pick *auto
mode* (`0`): auto keeps the highest-priority version (e.g. 3.13), which is what
you are trying to move away from. Then confirm with `python3 --version` → 3.12.x.

Then, from the repo:

```
cd ~/es_hpc_vio
python3 -m venv .venv && source .venv/bin/activate
pip install -e ".[dev]"
pytest -q
python3 sim/clf_bench.py --plant hybrid19 --kick 1.8 --cbf
```

The Windows-side commands below (with `py`) are the alternative if you prefer to
run the bench natively on Windows.

## Install and test (Windows: `py` = Python 3.9; on Ubuntu use `python3`)

```
pip install -e .[dev]
pytest -q
```

## Truth-feedback bench (no VIO stack needed)

Same plant, trajectory, OCP and timing as the live loop, with truth feedback
— isolates the controller. Prints metrics, writes a figure.

```
py sim/clf_bench.py --plant hybrid19                       # nominal, ES-CLF
py sim/clf_bench.py --plant hybrid19 --kick 1.8 --cbf      # kick + FoV CBF
py sim/clf_bench.py --plant hybrid19 --kick 1.8 --cbf --hard-cbf
py sim/clf_bench.py --plant hybrid19 --kick-up 2.5 --cbf   # true slack + impact
```

Table-III axes of the paper:

```
py sim/clf_bench.py --plant hybrid19 --rate 2.4                    # speed sweep (1.5–3.5 m/s)
py sim/clf_bench.py --plant hybrid19 --cbf --step-force 0.7        # 0.5–0.7 N x 0.5 s steps
py sim/clf_bench.py --plant hybrid19 --kick 1.8 --cbf --mls 1.25   # plant-mass mismatch
py sim/clf_bench.py --plant hybrid19 --kick 1.8 --soft-fov 2       # HPA-MPC-style soft cost
```

## Live co-simulation (WSL2 + Docker)

> Run **every** `docker` command in this section from inside the **WSL Ubuntu
> shell**, in the repo at `~/es_hpc_vio` — **not** Windows PowerShell and **not**
> a `/mnt/c` path (see co-sim prerequisite step 3 above).

Build the images once (base, then the co-sim image):

```
docker build -f vio/Dockerfile -t esvio:humble vio/
docker build -f vio/Dockerfile.phase3b -t esvio:phase3b vio/
```

One self-contained run — mount the repo root at `/src` and the package tree
(`src/`, which contains `es_hpc_mpc/`) at `/pkg` (the image bakes
`PYTHONPATH=/pkg`), then call the run script with `<config> <seconds> <name>
[node args]`:

```
docker run --rm -v ~/es_hpc_vio:/src -v ~/es_hpc_vio/src:/pkg esvio:phase3b \
    bash /src/vio/scripts/run_sim.sh \
    /src/vio/config/quadpayload_3b_calib/estimator_config.yaml \
    32 myrun --hover 2.5 --handoff 8 --plant hybrid19 --kick 1.8 --cbf
```

Both mounts are required — without `-v ~/es_hpc_vio/src:/pkg`, `es_hpc_mpc` is
not importable. Output lands in `~/es_hpc_vio/runs/myrun_<UTCstamp>/`
(root-owned; delete it via a container). The run is slower than real time by
design (software OSMesa rendering — no GPU or X server needed).

Useful node flags: `--kick-up 2.5` (true slack + impact), `--hard-cbf`,
`--solver acados`, `--quad-filter ukf --payload-filter xi --detector paper`
(the paper's §V estimation chain), `--preview 12 --record` (side-by-side
video.mp4). Every run writes a self-contained directory: `log.csv` (30 Hz),
`meta.json`, `run.md`, `console.log`, `ov.log`, the exact OpenVINS config.

From Windows, `py sim/fetch_runs.py` copies completed runs into `data/runs/`
(set `ES_HPC_RUNS` to your `\\wsl.localhost\<distro>\home\<user>\es_hpc_vio\runs`
first). Then `py sim/plot_phase3_results.py [three run names]` builds the report's
three **comparative** figures, while `py sim/plot_run.py data/runs/<rundir>` plots
a **single** run — a `fig_summary.png` (payload + quad error, FoV barrier h(t),
image-plane trace) written *into* that run's own directory. Point it at the copy
under `data/runs/`, not the root-owned `runs/` (else `savefig` hits *permission
denied*); `fetch_runs.py` already makes this figure for each freshly-fetched run,
so calling `plot_run.py` by hand is only for re-plotting one. **Ubuntu-only (no
Windows copy):** the
runs are already local, so instead `export ES_HPC_RUNS=$HOME/es_hpc_vio/runs`
(a Linux path, not `\\wsl.localhost\…`) then `python3 sim/fetch_runs.py` — it
copies the root-owned `runs/` into the user-owned `data/runs/` (needed because
`plot_run.py` writes its figure *into* the run dir), then
`python3 sim/plot_phase3_results.py`. The `vio/scripts/run_3c_*.sh`
helpers just wrap the `docker run` above for the report's three cases
(nominal / kick / kick+CBF).

## Reproduce the Phase-2 VIO on real data (UZH-FPV, optional)

The co-simulation above needs **no dataset** — it renders its own camera + IMU
stream. Phase 2 is a separate sanity check: OpenVINS on a **real** recorded
UZH-FPV flight, giving the ATE 0.243 m below. It is heavier (a ~2 GB download +
the ROS1→ROS2 conversion) and uses a Docker **named volume** `esvio_data` (a WSL
bind mount is too slow and makes OpenVINS diverge). Run from `~/es_hpc_vio`
**in the WSL Ubuntu shell**, with `esvio:humble` already built:

```
# 1. download the sequence + convert ROS1 .bag -> ROS2 bag (into datasets/)
bash vio/scripts/get_dataset.sh uzhfpv indoor_forward_6_snapdragon_with_gt

# 2. copy the ROS2 bag into the fast named volume
docker run --rm -v ~/es_hpc_vio:/src -v esvio_data:/data -v "$PWD/vio/scripts":/scripts \
    esvio:humble bash /scripts/setup_vol.sh indoor_forward_6_snapdragon_with_gt_ros2

# 3. run OpenVINS (its uzhfpv_indoor config ships inside the esvio:humble clone)
docker run --rm -v esvio_data:/data -v "$PWD/vio/scripts":/scripts \
    esvio:humble bash /scripts/run_ov.sh uzhfpv_indoor indoor_forward_6_snapdragon_with_gt_ros2

# 4. ATE/RPE vs ground truth (posyaw = 4-DoF gravity-aware alignment)
docker run --rm -v esvio_data:/data -v "$PWD/vio/scripts":/scripts esvio:humble \
    bash /scripts/eval_ov.sh indoor_forward_6_snapdragon_with_gt_ros2 \
    /catkin_ws/src/open_vins/ov_data/uzhfpv_indoor/indoor_forward_6_snapdragon_with_gt.txt posyaw
```

The `uzhfpv_indoor` config and the ground-truth file come from OpenVINS's own
`config/` and `ov_data/` (cloned into `esvio:humble`), not from this repo. The
absolute ATE depends on the alignment mode (`posyaw` vs `se3`).

## Results (pointers)

Headline numbers, all on the hybrid plant — details and every logged run in
the report and in the run directories shipped with the zip: nominal live
RMSE 0.057 m; kick 1.8 m/s + CBF 0.091 m with 0 detection losses (vs 6
frames out of FoV and 5 losses without the CBF); kick-up 2.5 m/s (0.51 s of
true slack + impact) 0.154 m, 0/480 solver failures; paper §V chain
kick+CBF 0.090 m; acados 0.40 ms/solve (~50× IPOPT).

**Shipped sample run** (`sample_runs/kickup_hardcbf/`): one self-contained
co-sim (`run.md` + `fig_summary.png` + `log.csv` + the exact OpenVINS config) of
the adversarial **vertical kick-up** under the hard FoV CBF and the paper §V
estimation chain. It documents a declared limitation — the barrier `h` stays
pinned at ~1 (payload angularly centred) while the image detector still loses
the payload for 9 frames at the kick: the FoV CBF is *geometric*, blind to the
range/scale collapse of a straight-up slack kick (0.53 s true slack, 0/480
solver failures, RMSE 0.182 m; est ≈ track, so not an estimator failure).
Reproduce it with `--kick-up 2.5 --cbf --hard-cbf --solver acados --quad-filter
ukf --payload-filter xi --detector paper` on `run_sim.sh`, then `sim/plot_run.py`.

**Demo videos** (`data/demo_videos/`): side-by-side co-sim recordings
(`--preview 12 --record`) for `nominal.mp4`, `kick_cbf.mp4`,
`kick_no_cbf.mp4`, `kickup_slack_impact.mp4` — the same four runs behind the
headline numbers above.

Real-data sanity (Phase 2): OpenVINS on the UZH-FPV `indoor_forward_6`
sequence, ATE 0.243 m (see the Phase-2 section above for the exact steps).
