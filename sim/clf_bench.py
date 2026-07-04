"""Standalone truth-feedback bench for the co-sim NMPC (no ROS, no VIO, no render).

Same 16-state taut plant, same time-warped Lissajou reference, same NMPC and timing
as closed_loop_node.py (200 Hz plant, 20 Hz solve, handoff at --handoff, kick at
--t-kick): the only difference is x_hat = x (truth feedback), so this isolates the
CONTROLLER for the Phase-A fidelity work — the ES-CLF constraint (paper) vs the
legacy swing-damping cost term (3C.3 extension).

    py sim/clf_bench.py                         # ES-CLF, nominal
    py sim/clf_bench.py --kick 2 --cbf          # ES-CLF + FoV CBF, kick
    py sim/clf_bench.py --no-clf --swing-damp 6 --kick 2 --cbf   # legacy 3C controller

Prints a one-line summary (post-settle RMSE, kick max err, min h, CLF slack, fails,
empirical post-kick V decay rate) and optionally writes figures/clf_bench_<tag>.png.
"""
import time
import argparse
import numpy as np
import casadi as ca

from cosim_traj import make_traj
from nmpc_ipopt import build_nmpc, build_nmpc_slack
from es_hpc_mpc import DEFAULT as P
from es_hpc_mpc.perception import h_fov_ellipse_3d
from es_hpc_mpc.control.esclf import clf_terms_3d
from es_hpc_mpc.dynamics.spatial import step as plant_step

ap = argparse.ArgumentParser()
ap.add_argument("--seconds", type=float, default=34.0)
ap.add_argument("--handoff", type=float, default=14.0)
ap.add_argument("--hover", type=float, default=4.0)
ap.add_argument("--flat", action="store_true")
ap.add_argument("--kick", type=float, default=0.0)
ap.add_argument("--kick-up", type=float, default=0.0,
                help="upward payload kick (slackens the cable; needs --plant hybrid19)")
ap.add_argument("--t-kick", type=float, default=24.0)
ap.add_argument("--plant", choices=("taut16", "hybrid19"), default="taut16")
ap.add_argument("--kw", type=float, default=100.0)
ap.add_argument("--solver", choices=("ipopt", "acados"), default="ipopt",
                help="NMPC backend (acados: container-only; hybrid19 schedules a "
                     "mode=slack acados solver, exercising the taut<->slack switch)")
ap.add_argument("--cbf", action="store_true")
ap.add_argument("--hard-cbf", action="store_true")
ap.add_argument("--tu", type=float, default=0.85, help="CBF ellipse half-tangent (wide axis)")
ap.add_argument("--tv", type=float, default=0.65, help="CBF ellipse half-tangent (narrow axis)")
ap.add_argument("--no-clf", action="store_true")
ap.add_argument("--swing-damp", type=float, default=0.0)
ap.add_argument("--gamma", type=float, default=0.8)
ap.add_argument("--rho", type=float, default=2e3)
# --- Table-III axes of the paper (speed sweep, step-force disturbance, model
#     mismatch, HPA-MPC-style soft perception cost) ---
ap.add_argument("--rate", type=float, default=1.0,
                help="trajectory time-scaling (speed multiplier; paper sweeps 1.5-3.5 m/s)")
ap.add_argument("--step-force", type=float, default=0.0,
                help="external step force on the payload [N] (paper: 0.5-0.7 N)")
ap.add_argument("--step-dur", type=float, default=0.5, help="step-force duration [s]")
ap.add_argument("--step-dir", choices=("x", "z"), default="z",
                help="step-force direction (z = vertical, can slacken the cable)")
ap.add_argument("--t-step", type=float, default=24.0)
ap.add_argument("--mls", type=float, default=1.0,
                help="PLANT payload-mass scale (NMPC keeps the nominal model)")
ap.add_argument("--mqs", type=float, default=1.0,
                help="PLANT quad-mass scale (NMPC keeps the nominal model)")
ap.add_argument("--soft-fov", type=float, default=0.0,
                help="HPA-MPC-style soft FoV cost weight (baseline; use with no --cbf)")
ap.add_argument("--tag", default="")
ap.add_argument("--plot", action="store_true")
args = ap.parse_args()

g, l = P.g, P.l
f_hover = P.f_hover
DT = 1.0 / 200.0
CTRL_EVERY = int(round(0.05 / DT))
LOG_EVERY = int(round((1.0 / 30.0) / DT))
e3 = np.array([0.0, 0.0, 1.0])
W, H = 640, 480
FY = (H / 2) / np.tan(np.deg2rad(70.0) / 2)
TU_CAM, TV_CAM = (W / 2) / FY, (H / 2) / FY     # true FoV ellipse (render pinhole)

traj = make_traj(hover=args.hover, flat=args.flat, rate=args.rate)
pva, quat_ref = traj["pva"], traj["quat_ref"]

# Perturbed PLANT parameters (model mismatch: the NMPC keeps the nominal model)
from dataclasses import replace as dc_replace
MISMATCH = (args.mls != 1.0) or (args.mqs != 1.0)
P_plant = dc_replace(P, mL=P.mL * args.mls, mQ=P.mQ * args.mqs) if MISMATCH else P

anm = anm_slk = nmpc = nmpc_slk = None
if args.solver == "acados":
    from nmpc_acados import AcadosNMPC              # container-only import
    anm = AcadosNMPC(use_cbf=args.cbf, use_clf=not args.no_clf, swing_w=args.swing_damp,
                     gamma=args.gamma, rho=args.rho, hard_cbf=args.hard_cbf)
    if args.plant == "hybrid19":
        anm_slk = AcadosNMPC(mode="slack", use_clf=not args.no_clf,
                             gamma=args.gamma, rho=args.rho)
    from es_hpc_mpc.dynamics.spatial import dynamics_omega
    from es_hpc_mpc.integrators import rk4_io
    f_dyn = dynamics_omega(P)
    rk4 = lambda x, u, dt: rk4_io(f_dyn, x, u, dt)
    N, dtc = anm.N, anm.dt
else:
    nmpc = build_nmpc(use_cbf=args.cbf, use_clf=not args.no_clf,
                      swing_w=args.swing_damp, gamma=args.gamma, rho=args.rho,
                      hard_cbf=args.hard_cbf, tu=args.tu, tv=args.tv,
                      soft_fov_w=args.soft_fov)
    f_dyn, rk4, N, dtc = nmpc["f_dyn"], nmpc["rk4"], nmpc["N"], nmpc["dt"]
    nmpc_slk = build_nmpc_slack(use_clf=not args.no_clf, gamma=args.gamma, rho=args.rho) \
        if args.plant == "hybrid19" else None
clf_log = clf_terms_3d(f_dyn)

# The taut16 plant integrator (perturbed only under mismatch; identical otherwise)
if MISMATCH:
    from es_hpc_mpc.dynamics.spatial import dynamics_omega as _dyn_om
    from es_hpc_mpc.integrators import rk4_io as _rk4_io
    _f_plant = _dyn_om(P_plant)
    rk4_plant = lambda x, u, dt: _rk4_io(_f_plant, x, u, dt)
else:
    rk4_plant = rk4

t0 = args.handoff
pQ0, vQ0, _ = pva(t0)
x = np.concatenate([pQ0, vQ0, quat_ref(t0), pQ0 - l * e3, vQ0])
y19 = None; s_true = 1; tau_cur = np.zeros(3); ctl_mode = 1
if args.plant == "hybrid19":
    y19 = np.concatenate([x[0:3], x[3:6], x[6:10], traj["omega_ref"](t0), x[10:13], x[13:16]])
u0 = np.array([f_hover, 0, 0, 0])
Xg = np.tile(x.reshape(-1, 1), N + 1); Ug = np.tile([f_hover, 0, 0, 0], (N, 1)).T

ts, errs, Vs, hs = [], [], [], []
nmpc_fail = nmpc_tot = 0
slack_max = 0.0; solve_ms = []
kick_maxerr = 0.0; mode_sw = 0; slack_ticks = 0

steps = int(round((args.seconds - t0) / DT))
for k in range(steps):
    t = t0 + k * DT

    if k % CTRL_EVERY == 0:
        tw = t + np.arange(N + 1) * dtc
        pvas = [pva(s) for s in tw]
        PRv = np.array([pp[0] - l * e3 for pp in pvas]).T
        VRv = np.array([pp[1] for pp in pvas]).T
        ARv = np.array([pp[2] for pp in pvas[:N]]).T
        # mode-scheduled controller (truth feedback -> schedule on the TRUE mode)
        has_slk = (nmpc_slk is not None) or (anm_slk is not None)
        want = 1 if (s_true == 1 or not has_slk) else 0
        if want != ctl_mode:
            ctl_mode = want
            Xg = np.tile(x.reshape(-1, 1), N + 1)
            Ug = np.tile([f_hover, 0, 0, 0], (N, 1)).T
            print("[bench] t=%.2f CTRL: %s NMPC takes over"
                  % (t, "taut" if ctl_mode == 1 else "slack"), flush=True)
        nmpc_tot += 1; tic = time.time()
        if anm is not None:                          # acados backend
            act_a = anm if ctl_mode == 1 else anm_slk
            Xg, Ug, ok = act_a.step(x, PRv, VRv, ARv, Xg, Ug)
            if ok:
                u0 = Ug[:, 0]
            else:
                nmpc_fail += 1
        else:
            act = nmpc if ctl_mode == 1 else nmpc_slk
            o = act["opti"]
            o.set_value(act["x0p"], x); o.set_value(act["PR"], PRv); o.set_value(act["VR"], VRv)
            o.set_value(act["AR"], ARv)
            o.set_initial(act["X"], Xg); o.set_initial(act["U"], Ug)
            try:
                s = o.solve(); Xg = s.value(act["X"]); Ug = s.value(act["U"]); u0 = Ug[:, 0]
                if act["D"] is not None:
                    slack_max = max(slack_max, float(np.max(s.value(act["D"]))))
            except RuntimeError:
                try:                                 # M15 lesson: cold retry once
                    o.set_initial(act["X"], np.tile(x.reshape(-1, 1), N + 1))
                    o.set_initial(act["U"], np.tile([f_hover, 0, 0, 0], (N, 1)).T)
                    s = o.solve(); Xg = s.value(act["X"]); Ug = s.value(act["U"]); u0 = Ug[:, 0]
                    if act["D"] is not None:
                        slack_max = max(slack_max, float(np.max(s.value(act["D"]))))
                except RuntimeError:
                    nmpc_fail += 1
        solve_ms.append((time.time() - tic) * 1e3)
        Xg = np.roll(Xg, -1, axis=1); Xg[:, -1] = Xg[:, -2]; Ug = np.roll(Ug, -1, axis=1)

    if y19 is None:
        xx = ca.DM(x)
        for _ in range(2):
            xx = rk4_plant(xx, ca.DM(u0), DT / 2)
        x = np.array(xx).flatten(); x[6:10] /= np.linalg.norm(x[6:10])
    else:
        omg = y19[10:13]
        tau_cur = P_plant.J @ (args.kw * (u0[1:4] - omg)) + np.cross(omg, P_plant.J @ omg)
        y19, s_new = plant_step(y19, u0[0], tau_cur, s_true, DT, P_plant, nss=2)
        if s_new != s_true:
            mode_sw += 1
            print("[bench] t=%.2f MODE: %s" % (t, "taut->SLACK" if s_new == 0
                  else "slack->TAUT (impact reset)"), flush=True)
        s_true = s_new
        slack_ticks += (s_true == 0)
        x = np.concatenate([y19[0:3], y19[3:6], y19[6:10], y19[13:16], y19[16:19]])
    if args.kick and abs(t - args.t_kick) < DT / 2:
        x[13] += args.kick
        if y19 is not None:
            y19[16] += args.kick
        print("[bench] t=%.1f KICK: payload vx += %.1f m/s" % (t, args.kick), flush=True)
    if args.kick_up and abs(t - args.t_kick) < DT / 2:
        x[15] += args.kick_up
        if y19 is not None:
            y19[18] += args.kick_up
        print("[bench] t=%.1f KICK-UP: payload vz += %.1f m/s" % (t, args.kick_up), flush=True)
    if args.step_force and args.t_step <= t < args.t_step + args.step_dur:
        # external step force on the payload (paper VI-B protocol): F/mL each tick
        dv = args.step_force / P_plant.mL * DT
        i = 13 if args.step_dir == "x" else 15
        x[i] += dv
        if y19 is not None:
            y19[16 + (0 if args.step_dir == "x" else 2)] += dv

    err = float(np.linalg.norm(x[10:13] - (pva(t)[0] - l * e3)))
    t_dist = args.t_step if args.step_force else args.t_kick
    if (args.kick or args.kick_up or args.step_force) and t_dist <= t <= t_dist + 3.0:
        kick_maxerr = max(kick_maxerr, err)
    if k % LOG_EVERY == 0:
        pr, vr, ar = pva(t)
        ts.append(t); errs.append(err)
        Vs.append(float(clf_log(x, u0, pr - l * e3, vr, ar)[0]))
        hs.append(float(h_fov_ellipse_3d(x, TU_CAM, TV_CAM)))

ts = np.array(ts); errs = np.array(errs); Vs = np.array(Vs); hs = np.array(hs)
m = ts >= t0 + 2.0                                   # post-settle, same as the co-sim
rmse = float(np.sqrt(np.mean(errs[m] ** 2)))
rate = np.nan
if args.kick or args.kick_up or args.step_force:     # empirical V decay after the disturbance
    t_d = (args.t_step + args.step_dur) if args.step_force else args.t_kick
    w = (ts >= t_d + 0.2) & (ts <= t_d + 2.0) & (Vs > 1e-8)
    if w.sum() > 5:
        rate = -float(np.polyfit(ts[w], np.log(Vs[w]), 1)[0])
vref_max = float(max(np.linalg.norm(pva(s)[1]) for s in np.arange(t0, args.seconds, 0.02)))

tag = args.tag or ("%s%s%s%s%s%s%s%s%s%s" % (
    "clf" if not args.no_clf else ("sw%g" % args.swing_damp if args.swing_damp else "plain"),
    ("_hardcbf" if args.hard_cbf else "_cbf") if args.cbf else "",
    "_softfov%g" % args.soft_fov if args.soft_fov else "",
    "_r%g" % args.rate if args.rate != 1.0 else "",
    "_kick%g" % args.kick if args.kick else "",
    "_kup%g" % args.kick_up if args.kick_up else "",
    "_sf%g%s" % (args.step_force, args.step_dir) if args.step_force else "",
    "_mls%g" % args.mls if args.mls != 1.0 else "",
    "_mqs%g" % args.mqs if args.mqs != 1.0 else "",
    "_acados" if args.solver == "acados" else ""))
print("[bench] %-26s rmse=%.3f m | dist max err=%.3f m | min h=%+.3f | "
      "CLF slack max=%.2e | fails %d/%d | V decay %.2f/s | vref max=%.2f m/s | solve %.0f ms"
      % (tag, rmse, kick_maxerr, float(hs.min()), slack_max,
         nmpc_fail, nmpc_tot, rate, vref_max, np.mean(solve_ms)), flush=True)
if args.plant == "hybrid19":
    print("[bench] %-22s hybrid plant: %d mode switches | %.2f s slack"
          % (tag, mode_sw, slack_ticks * DT), flush=True)

if args.plot:
    import os
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 3, figsize=(14, 3.8))
    ax[0].plot(ts, errs * 100, color="#1CA7A0"); ax[0].set_title("tracking err [cm]")
    ax[1].semilogy(ts, np.maximum(Vs, 1e-6), color="#6A4C93"); ax[1].set_title("V (ES-CLF)")
    ax[2].plot(ts, hs, color="#13293D"); ax[2].axhline(0, ls="--", c="k", lw=1)
    ax[2].set_title("h, true camera ellipse")
    for a in ax:
        a.grid(alpha=.3); a.set_xlabel("t [s]")
        if args.kick:
            a.axvline(args.t_kick, ls=":", c="k")
    fig.suptitle(tag); fig.tight_layout()
    out = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                       "figures", "clf_bench_%s.png" % tag)
    os.makedirs(os.path.dirname(out), exist_ok=True)
    fig.savefig(out, dpi=130)
    print("[bench] fig -> %s" % out, flush=True)
