"""Paper-style figures for Phase 3 from the logged co-simulations.

Inputs (produced by vio/scripts/run_3c_results.sh, copied to data/phase3_logs/):
  nominal.csv, kick_nocbf.csv, kick_cbf.csv   -- closed-loop time series @30 Hz
  p3a_est_tum.txt, p3a_gt.txt                 -- 3A offline VIO estimate + ground truth

Outputs (figures/):
  phase3b_tracking.png   -- payload tracking error, VIO estimation error, FoV barrier h(t)
  phase3c_imageplane.png -- payload trace in the image plane vs the FoV boundary
  phase3a_vio_traj.png   -- OpenVINS trajectory vs ground truth (SE3-aligned) + ATE

    py sim/plot_phase3_results.py
"""
import os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LOGS = os.path.join(ROOT, "data", "phase3_logs")
FIGS = os.path.join(ROOT, "figures")
os.makedirs(FIGS, exist_ok=True)
W, H, CX, CY = 640, 480, 320.0, 240.0
T_KICK, T_HANDOFF, T_SETTLE = 24.0, 8.0, 10.0   # fast-bootstrap runs (hover 2.5, handoff 8)

RUNS = [("nominal", "nominal", "#13293D"),
        ("kick, no CBF", "kick_nocbf", "#C0492F"),
        ("kick, with CBF", "kick_cbf", "#D98C00")]
if len(os.sys.argv) == 4:                    # optional: three run-name bases from the CLI
    RUNS = [(lbl, base, c) for (lbl, _, c), base in zip(RUNS, os.sys.argv[1:4])]
RUNDIR = os.path.join(ROOT, "data", "runs")


def resolve(base):
    """Latest run dir data/runs/<base>_<stamp>/log.csv, else legacy data/phase3_logs/<base>.csv.
    Only <base>_<TIMESTAMP> counts: a digit must follow the underscore, so e.g.
    ``hyb_nominal`` does not swallow ``hyb_nominal_pest_...``."""
    if os.path.isdir(RUNDIR):
        cands = sorted(d for d in os.listdir(RUNDIR)
                       if d.startswith(base + "_") and d[len(base) + 1:len(base) + 2].isdigit()
                       and os.path.exists(os.path.join(RUNDIR, d, "log.csv")))
        if cands:
            return os.path.join(RUNDIR, cands[-1], "log.csv"), cands[-1]
    return os.path.join(LOGS, base + ".csv"), base + ".csv (legacy)"


def load(base):
    path, label = resolve(base)
    print("[phase3] %-12s <- %s" % (base, label))
    with open(path) as fh:                  # header-aware: newer logs append V (+ mode)
        first = fh.readline()
    names = ["t", "phase", "trk", "est", "h", "det", "u", "v"]
    if first.startswith("#"):
        names += [c.strip() for c in first[1:].strip().split(",")[8:]]
    return np.genfromtxt(path, delimiter=",", names=",".join(names))


data = {name: load(base) for name, base, _ in RUNS}

# ----- results table (paper-style) -----
print("[phase3] closed-loop results (post-settle t>%.0fs):" % T_SETTLE)
print("   run               RMSE_pay   RMSE_est   det-rate  h<0 frames  max|e_pay|")
for name, fn, _ in RUNS:
    d = data[name]
    m = (d["phase"] == 1) & (d["t"] > T_SETTLE)
    det = d["det"][m]; trk = d["trk"][m]; est = d["est"][m]; h = d["h"][m]
    print("   %-16s  %6.3f m   %6.3f m   %5.1f%%     %3d        %6.2f m"
          % (name, np.sqrt(np.nanmean(trk**2)), np.sqrt(np.nanmean(est**2)),
             100 * np.nanmean(det), int(np.sum(h < 0)), np.nanmax(trk)))

# ----- figure 1: tracking error + estimation error + h(t) -----
fig, ax = plt.subplots(1, 3, figsize=(15, 4))
for name, fn, c in RUNS:
    d = data[name]; m = d["phase"] == 1
    ax[0].plot(d["t"][m], np.clip(d["trk"][m] * 100, 0, 80), color=c, label=name)
    ax[1].plot(d["t"][m], np.clip(d["est"][m] * 100, 0, 80), color=c, label=name)
for a in ax[:2]:
    a.axvline(T_KICK, ls=":", c="grey")
ax[0].annotate("kick", (T_KICK + 0.2, 70), fontsize=8, color="grey")
ax[0].set_title("Payload tracking error (clipped 80 cm)"); ax[0].set_xlabel("t [s]")
ax[0].set_ylabel("error [cm]"); ax[0].legend(fontsize=8); ax[0].grid(alpha=.3)
ax[1].set_title("VIO quad estimation error (clipped)"); ax[1].set_xlabel("t [s]")
ax[1].set_ylabel("error [cm]"); ax[1].legend(fontsize=8); ax[1].grid(alpha=.3)
for name, fn, c in [RUNS[1], RUNS[2]]:
    d = data[name]
    ax[2].plot(d["t"], d["h"], color=c, label=name, lw=1)
    lost = (d["det"] == 0) & (d["phase"] == 1)
    ax[2].plot(d["t"][lost], d["h"][lost], "x", color=c, ms=6,
               label="%s: detection lost" % name.split(",")[0] if lost.any() else None)
ax[2].axhline(0, ls="--", c="k", lw=1); ax[2].axvline(T_KICK, ls=":", c="grey")
ax[2].set_title("FoV barrier h(t) (camera ellipse)"); ax[2].set_xlabel("t [s]")
ax[2].set_ylabel("h"); ax[2].legend(fontsize=7); ax[2].grid(alpha=.3)
fig.tight_layout(); fig.savefig(os.path.join(FIGS, "phase3b_tracking.png"), dpi=130)
print("saved figures/phase3b_tracking.png")

# ----- figure 2: payload trace in the image plane (the paper's FoV figure) -----
fig, ax = plt.subplots(1, 2, figsize=(11, 4.6))
for axis, (name, fn, c) in zip(ax, [RUNS[1], RUNS[2]]):
    d = data[name]
    axis.add_patch(plt.Rectangle((0, 0), W, H, fill=False, ec="k", lw=1.2))
    th = np.linspace(0, 2 * np.pi, 200)
    axis.plot(CX + (W / 2) * np.cos(th), CY + (H / 2) * np.sin(th), "--", c="grey", lw=1,
              label="FoV ellipse (h=0)")
    pre = (d["t"] < T_KICK)
    axis.plot(d["u"][pre], d["v"][pre], ".", ms=2, color="#9AB8C8", label="before kick")
    post = (d["t"] >= T_KICK)
    axis.plot(d["u"][post], d["v"][post], ".", ms=3, color=c, label="after kick")
    lost = (d["det"] == 0) & (d["phase"] == 1)
    n_lost = int(lost.sum())
    axis.set_title("%s (%d frames lost)" % (name, n_lost))
    axis.set_xlim(-40, W + 40); axis.set_ylim(H + 40, -40)
    axis.set_xlabel("u [px]"); axis.set_ylabel("v [px]"); axis.legend(fontsize=7, loc="lower right")
fig.suptitle("Payload in the image plane across the kick", y=1.0)
fig.tight_layout(); fig.savefig(os.path.join(FIGS, "phase3c_imageplane.png"), dpi=130)
print("saved figures/phase3c_imageplane.png")

# ----- figure 3: 3A VIO trajectory vs ground truth (SE3-aligned, Horn) -----
est = np.loadtxt(os.path.join(LOGS, "p3a_est_tum.txt"))
gt = np.loadtxt(os.path.join(LOGS, "p3a_gt.txt"))
gt_i = np.column_stack([np.interp(est[:, 0], gt[:, 0], gt[:, j]) for j in range(1, 4)])
pe = est[:, 1:4]
mu_e, mu_g = pe.mean(0), gt_i.mean(0)
U, _, Vt = np.linalg.svd((pe - mu_e).T @ (gt_i - mu_g))
Rh = (U @ np.diag([1, 1, np.sign(np.linalg.det(U @ Vt))]) @ Vt).T
pa = (Rh @ (pe - mu_e).T).T + mu_g
ate = np.sqrt(np.mean(np.sum((pa - gt_i) ** 2, axis=1)))
fig, ax = plt.subplots(1, 2, figsize=(11, 4.6))
ax[0].plot(gt[:, 1], gt[:, 2], color="#B9C6CE", lw=3, label="ground truth (full flight)")
ax[0].plot(gt_i[:, 0], gt_i[:, 1], color="#13293D", lw=2, label="ground truth (est window)")
ax[0].plot(pa[:, 0], pa[:, 1], color="#1CA7A0", lw=1.2, label="OpenVINS (aligned)")
ax[0].plot(pa[0, 0], pa[0, 1], "o", color="#C0492F", ms=7, zorder=5,
           label="OpenVINS init (t=%.1f s)" % est[0, 0])
ax[0].set_title("Rendered figure-8, top view (ATE %.3f m)" % ate); ax[0].axis("equal")
ax[0].set_xlabel("x [m]"); ax[0].set_ylabel("y [m]"); ax[0].legend(fontsize=8); ax[0].grid(alpha=.3)
ax[1].plot(gt[:, 0], gt[:, 3], color="#B9C6CE", lw=3, label="ground truth z (full)")
ax[1].plot(est[:, 0], pa[:, 2], color="#1CA7A0", lw=1.2, label="OpenVINS z")
ax[1].axvline(est[0, 0], ls=":", c="#C0492F", lw=1)
ax[1].annotate("init", (est[0, 0] + 0.2, ax[1].get_ylim()[0]), fontsize=8, color="#C0492F")
ax[1].set_title("Altitude"); ax[1].set_xlabel("t [s]"); ax[1].set_ylabel("z [m]")
ax[1].legend(fontsize=8); ax[1].grid(alpha=.3)
fig.tight_layout(); fig.savefig(os.path.join(FIGS, "phase3a_vio_traj.png"), dpi=130)
print("saved figures/phase3a_vio_traj.png  (ATE %.3f m)" % ate)
