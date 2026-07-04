"""Per-run figures: generate fig_summary.png inside a co-simulation run directory
(three paper-style panels from its own log.csv: tracking/estimation error, FoV barrier
h(t) with detection losses, payload trace in the image plane) and link it in run.md.

    py sim/plot_run.py data/runs/<run_dir> [...]    # specific run(s)
    py sim/plot_run.py --all                        # every run under data/runs/
"""
import os
import sys
import json
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
W, H, CX, CY = 640, 480, 320.0, 240.0


def plot_run(rundir):
    log = os.path.join(rundir, "log.csv")
    if not os.path.exists(log):
        print("[plot_run] no log.csv in %s - skipped" % rundir)
        return False
    meta = {}
    mp = os.path.join(rundir, "meta.json")
    if os.path.exists(mp):
        meta = json.load(open(mp))
    a = meta.get("args", {})
    kick, t_kick, cbf = a.get("kick", 0.0), a.get("t_kick", 24.0), a.get("cbf", False)
    handoff = (meta.get("results", {}) or {}).get("handoff_t_s")

    with open(log) as fh:                   # header-aware: newer logs append V (+ mode)
        first = fh.readline()
    names = ["t", "phase", "trk", "est", "h", "det", "u", "v"]
    if first.startswith("#"):
        names += [c.strip() for c in first[1:].strip().split(",")[8:]]
    d = np.genfromtxt(log, delimiter=",", names=",".join(names))
    m2 = d["phase"] == 1
    fig, ax = plt.subplots(1, 3, figsize=(15, 4.2))

    # (1) tracking + estimation error
    ax[0].plot(d["t"][m2], np.clip(d["trk"][m2] * 100, 0, 100), color="#1CA7A0", label="payload tracking")
    ax[0].plot(d["t"][m2], np.clip(d["est"][m2] * 100, 0, 100), color="#C0492F", lw=1, label="quad estimation")
    if handoff:
        ax[0].axvline(handoff, ls="--", c="grey", lw=1)
    if kick:
        ax[0].axvline(t_kick, ls=":", c="k"); ax[0].annotate("kick", (t_kick + 0.2, ax[0].get_ylim()[1] * .9), fontsize=8)
    ax[0].set_title("Errors (clipped 1 m)"); ax[0].set_xlabel("t [s]"); ax[0].set_ylabel("error [cm]")
    ax[0].legend(fontsize=8); ax[0].grid(alpha=.3)
    if "V" in d.dtype.names and m2.any():   # ES-CLF Lyapunov value (exponential-decay check)
        axV = ax[0].twinx()
        axV.semilogy(d["t"][m2], np.maximum(d["V"][m2], 1e-5), color="#6A4C93", lw=1, alpha=.75)
        axV.set_ylabel("V (ES-CLF)", color="#6A4C93", fontsize=8)
        axV.tick_params(labelsize=7, colors="#6A4C93")

    # (2) FoV barrier + detection losses
    ax[1].plot(d["t"], d["h"], color="#13293D", lw=1, label="h(t), camera ellipse")
    lost = (d["det"] == 0) & m2
    if lost.any():
        ax[1].plot(d["t"][lost], d["h"][lost], "x", color="#C0492F", ms=7, label="detection lost")
    ax[1].axhline(0, ls="--", c="k", lw=1)
    if kick:
        ax[1].axvline(t_kick, ls=":", c="k")
    ax[1].set_title("FoV barrier"); ax[1].set_xlabel("t [s]"); ax[1].set_ylabel("h")
    ax[1].legend(fontsize=8); ax[1].grid(alpha=.3)

    # (3) payload in the image plane
    ax[2].add_patch(plt.Rectangle((0, 0), W, H, fill=False, ec="k", lw=1.2))
    th = np.linspace(0, 2 * np.pi, 200)
    ax[2].plot(CX + (W / 2) * np.cos(th), CY + (H / 2) * np.sin(th), "--", c="grey", lw=1, label="FoV ellipse")
    if kick:
        pre, post = d["t"] < t_kick, d["t"] >= t_kick
        ax[2].plot(d["u"][pre], d["v"][pre], ".", ms=2, color="#9AB8C8", label="before kick")
        ax[2].plot(d["u"][post], d["v"][post], ".", ms=3, color="#D98C00", label="after kick")
    else:
        ax[2].plot(d["u"], d["v"], ".", ms=2, color="#1CA7A0", label="payload")
    ax[2].set_xlim(-40, W + 40); ax[2].set_ylim(H + 40, -40)
    ax[2].set_title("Image plane"); ax[2].set_xlabel("u [px]"); ax[2].set_ylabel("v [px]")
    ax[2].legend(fontsize=7, loc="lower right")

    name = os.path.basename(os.path.normpath(rundir))
    fig.suptitle("%s%s" % (name, "  [FoV CBF]" if cbf else ""), y=1.0)
    fig.tight_layout()
    out = os.path.join(rundir, "fig_summary.png")
    fig.savefig(out, dpi=130); plt.close(fig)

    md = os.path.join(rundir, "run.md")
    if os.path.exists(md):
        txt = open(md, encoding="utf-8").read()
        if "## Figures" not in txt:
            with open(md, "a", encoding="utf-8") as f:
                f.write("\n## Figures\n\n![summary](fig_summary.png)\n")
    print("[plot_run] %s -> fig_summary.png" % name)
    return True


if __name__ == "__main__":
    args = sys.argv[1:]
    if not args or args[0] == "--all":
        base = os.path.join(ROOT, "data", "runs")
        targets = [os.path.join(base, r) for r in sorted(os.listdir(base))] if os.path.isdir(base) else []
    else:
        targets = args
    n = sum(1 for r in targets if os.path.isdir(r) and plot_run(r))
    print("[plot_run] %d run(s) plotted" % n)
