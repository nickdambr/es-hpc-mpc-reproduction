"""acados-vs-IPOPT parity bench for the ES-CLF co-sim NMPC (container-only, no ROS).

Truth-feedback closed loop on the 16-state taut plant with the co-sim trajectory and
timing (20 Hz solves, 200 Hz plant). The loop is DRIVEN by one backend (--drive); at
every solve the other backend solves the SAME problem from the same warm start, and we
record the u0 disagreement and the acados status. This isolates the solver: any gap is
numerics, not estimation or plant.

    docker run --rm -v ~/es_hpc_vio:/src -v ~/es_hpc_vio/src:/pkg esvio:phase3b \
        python3 /src/sim/acados_parity.py [--hess exact|gn] [--rti] [--cbf] [--kick 1.8]
"""
import sys
import time
import argparse
import numpy as np
import casadi as ca

sys.path.insert(0, "/pkg")
sys.path.insert(0, "/src/sim")
from cosim_traj import make_traj
from nmpc_ipopt import build_nmpc
from nmpc_acados import AcadosNMPC
from es_hpc_mpc import DEFAULT as P

ap = argparse.ArgumentParser()
ap.add_argument("--seconds", type=float, default=30.0)
ap.add_argument("--handoff", type=float, default=14.0)
ap.add_argument("--hover", type=float, default=4.0)
ap.add_argument("--kick", type=float, default=0.0)
ap.add_argument("--t-kick", type=float, default=24.0)
ap.add_argument("--cbf", action="store_true")
ap.add_argument("--hard-cbf", action="store_true")
ap.add_argument("--no-clf", action="store_true")
ap.add_argument("--gamma", type=float, default=0.8)
ap.add_argument("--rho", type=float, default=2e3)
ap.add_argument("--hess", choices=("exact", "gn"), default="gn")
ap.add_argument("--rti", action="store_true")
ap.add_argument("--lax-tol", type=float, default=1e-2,
                help="accept max-iter iterates with KKT residuals below this (inf = always)")
ap.add_argument("--max-iter", type=int, default=0, help="override SQP max iterations")
ap.add_argument("--est-noise", type=float, default=0.0,
                help="feed BOTH solvers x_hat = x + OU-correlated noise at this scale "
                     "(1.0 ~ live VIO: 5 cm pos/vel, ~1 deg att, 2 cm payload)")
ap.add_argument("--drive", choices=("ipopt", "acados"), default="ipopt",
                help="which backend closes the loop (the other one shadows)")
args = ap.parse_args()

g, l = P.g, P.l
f_hover = P.f_hover
DT = 1.0 / 200.0
CTRL_EVERY = int(round(0.05 / DT))
e3 = np.array([0.0, 0.0, 1.0])

traj = make_traj(hover=args.hover, flat=False)
pva, quat_ref = traj["pva"], traj["quat_ref"]

nmpc = build_nmpc(use_cbf=args.cbf, use_clf=not args.no_clf,
                  gamma=args.gamma, rho=args.rho, hard_cbf=args.hard_cbf)
anm = AcadosNMPC(use_cbf=args.cbf, use_clf=not args.no_clf,
                 gamma=args.gamma, rho=args.rho, hard_cbf=args.hard_cbf,
                 hess=args.hess, rti=args.rti, lax_tol=args.lax_tol, max_iter=args.max_iter)
f_dyn, rk4, N, dtc = nmpc["f_dyn"], nmpc["rk4"], nmpc["N"], nmpc["dt"]

# OU-correlated estimation noise (the live-VIO stressor; same x_hat for BOTH solvers)
rng = np.random.default_rng(11)
ou = np.zeros(12)                       # [dpQ, dvQ, dth(3), dpL-rel]
OU_SIG = np.array([0.05] * 3 + [0.05] * 3 + [0.02] * 3 + [0.02] * 3) * args.est_noise


def perturb(x):
    global ou
    if args.est_noise <= 0:
        return x
    ou = 0.9 * ou + 0.436 * rng.normal(size=12) * OU_SIG   # stationary std = OU_SIG
    xh = x.copy()
    xh[0:3] += ou[0:3]; xh[3:6] += ou[3:6]
    a = ou[6:9]; n = np.linalg.norm(a)
    if n > 1e-12:
        dq = np.concatenate([[np.cos(n / 2)], a / n * np.sin(n / 2)])
        q = xh[6:10]
        xh[6:10] = np.array([
            dq[0] * q[0] - dq[1] * q[1] - dq[2] * q[2] - dq[3] * q[3],
            dq[0] * q[1] + dq[1] * q[0] + dq[2] * q[3] - dq[3] * q[2],
            dq[0] * q[2] - dq[1] * q[3] + dq[2] * q[0] + dq[3] * q[1],
            dq[0] * q[3] + dq[1] * q[2] - dq[2] * q[1] + dq[3] * q[0]])
    xh[10:13] += ou[0:3] + ou[9:12]     # payload = quad est + relative est
    xh[13:16] += ou[3:6]
    return xh

t0 = args.handoff
pQ0, vQ0, _ = pva(t0)
x = np.concatenate([pQ0, vQ0, quat_ref(t0), pQ0 - l * e3, vQ0])
u0 = np.array([f_hover, 0, 0, 0])
Xg = np.tile(x.reshape(-1, 1), N + 1); Ug = np.tile([f_hover, 0, 0, 0], (N, 1)).T

du, errs = [], []
ip_fail = ac_fail = tot = 0
ac_status = {}
t_ip, t_ac = [], []

steps = int(round((args.seconds - t0) / DT))
for k in range(steps):
    t = t0 + k * DT
    if k % CTRL_EVERY == 0:
        tw = t + np.arange(N + 1) * dtc
        pvas = [pva(s) for s in tw]
        PRv = np.array([pp[0] - l * e3 for pp in pvas]).T
        VRv = np.array([pp[1] for pp in pvas]).T
        ARv = np.array([pp[2] for pp in pvas[:N]]).T
        tot += 1
        xh = perturb(x)                              # both solvers see the SAME estimate

        # ---- IPOPT (reference), warm + cold retry, same as the co-sim node
        o = nmpc["opti"]
        o.set_value(nmpc["x0p"], xh); o.set_value(nmpc["PR"], PRv); o.set_value(nmpc["VR"], VRv)
        o.set_value(nmpc["AR"], ARv)
        o.set_initial(nmpc["X"], Xg); o.set_initial(nmpc["U"], Ug)
        u_ip = None; tic = time.time()
        try:
            s = o.solve(); Xi = s.value(nmpc["X"]); Ui = s.value(nmpc["U"]); u_ip = Ui[:, 0]
        except RuntimeError:
            try:
                o.set_initial(nmpc["X"], np.tile(xh.reshape(-1, 1), N + 1))
                o.set_initial(nmpc["U"], np.tile([f_hover, 0, 0, 0], (N, 1)).T)
                s = o.solve(); Xi = s.value(nmpc["X"]); Ui = s.value(nmpc["U"]); u_ip = Ui[:, 0]
            except RuntimeError:
                ip_fail += 1; Xi, Ui = Xg, Ug
        t_ip.append((time.time() - tic) * 1e3)

        # ---- acados (under test), same warm start; record the raw status
        sa = anm.solver
        sa.set(0, "lbx", xh); sa.set(0, "ubx", xh)
        yr = np.zeros(anm._ny); yr[anm._ny - 4] = f_hover
        for j in range(N):
            yr[0:3] = PRv[:, j]; yr[3:6] = VRv[:, j]
            sa.set(j, "yref", yr)
            sa.set(j, "p", np.concatenate([PRv[:, j], VRv[:, j], ARv[:, j]]))
        sa.set(N, "yref", np.asarray(PRv[:, N]))
        sa.set(N, "p", np.concatenate([PRv[:, N], VRv[:, N], ARv[:, -1]]))
        anm._warm(Xg, Ug)
        tic = time.time()
        st = sa.solve()
        if not anm._ok(st):                          # cold rollout retry (the node's path)
            anm._warm(anm._rollout(xh), np.tile([f_hover, 0, 0, 0], (N, 1)).T)
            st = sa.solve()
        t_ac.append((time.time() - tic) * 1e3)
        ac_status[st] = ac_status.get(st, 0) + 1
        u_ac = None
        if anm._ok(st):                              # converged, or near-stationary max-iter
            u_ac = sa.get(0, "u")
            Xa = np.column_stack([sa.get(j, "x") for j in range(N + 1)])
            Ua = np.column_stack([sa.get(j, "u") for j in range(N)])
        else:
            ac_fail += 1

        if u_ip is not None and u_ac is not None:
            du.append(float(np.max(np.abs(u_ip - u_ac))))

        # ---- drive the plant
        if args.drive == "acados" and u_ac is not None:
            Xg, Ug, u0 = Xa, Ua, u_ac
        elif u_ip is not None:
            Xg, Ug, u0 = Xi, Ui, u_ip
        Xg = np.roll(Xg, -1, axis=1); Xg[:, -1] = Xg[:, -2]; Ug = np.roll(Ug, -1, axis=1)

    xx = ca.DM(x)
    for _ in range(2):
        xx = rk4(xx, ca.DM(u0), DT / 2)
    x = np.array(xx).flatten(); x[6:10] /= np.linalg.norm(x[6:10])
    if args.kick and abs(t - args.t_kick) < DT / 2:
        x[13] += args.kick
        print("[parity] t=%.1f KICK %.1f m/s" % (t, args.kick), flush=True)
    errs.append(float(np.linalg.norm(x[10:13] - (pva(t)[0] - l * e3))))

du = np.array(du); errs = np.array(errs)
rmse = float(np.sqrt(np.mean(errs[int(2.0 / DT):] ** 2)))
print("[parity] drive=%s hess=%s rti=%s cbf=%s%s kick=%g noise=%g lax=%g maxit=%d | solves=%d" %
      (args.drive, args.hess, args.rti, args.cbf, "(hard)" if args.hard_cbf else "",
       args.kick, args.est_noise, args.lax_tol, args.max_iter, tot), flush=True)
print("[parity] acados fails %d/%d | status counts %s | ipopt fails %d/%d" %
      (ac_fail, tot, ac_status, ip_fail, tot), flush=True)
if len(du):
    print("[parity] |u0_ipopt - u0_acados|: max %.2e | p95 %.2e | median %.2e  (n=%d)" %
          (du.max(), np.percentile(du, 95), np.median(du), len(du)), flush=True)
print("[parity] closed-loop RMSE (drive=%s): %.3f m | solve ms: ipopt %.0f | acados %.2f" %
      (args.drive, rmse, np.mean(t_ip), np.mean(t_ac)), flush=True)
