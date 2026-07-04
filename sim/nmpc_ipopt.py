"""The co-sim NMPC (IPOPT backend), ROS-free: importable by closed_loop_node.py
(inside the container, /pkg on sys.path) and by the standalone Windows bench.

M14 NMPC: 16-state taut payload tracking, [f, omega] input, N=12 @ 50 ms, with

- the ES-CLF enforced CLF-QP style per stage (the paper's formulation):
      Vdot(x_k, u_k) <= -gamma V(x_k) + d_k,   d_k >= 0,   + rho d_k^2 in the cost,
  V = the 3D composite payload CLF + tilt (es_hpc_mpc.control.esclf.clf_terms_3d),
  Vdot exact for the moving reference (needs the reference acceleration AR);
- optionally (legacy, the 3C.3 extension) a swing-damping cost term
  swing_w |vL - vQ|^2 instead of / on top of the CLF;
- optionally the elliptical FoV CBF (M9) on the (estimated) payload direction,
  camera ellipse tan(43) x tan(35), enforced at tu=0.85, tv=0.65 (detection-safe,
  3C.1): HARD (the paper's constraint) or soft one-sided with slack cost 1e4 s^2
  (the documented relaxation for deeply infeasible post-kick states).
"""
import casadi as ca

from es_hpc_mpc import DEFAULT as P
from es_hpc_mpc.integrators import rk4_io
from es_hpc_mpc.dynamics.spatial import dynamics_omega, dynamics_omega_slack
from es_hpc_mpc.geometry import R_of_ca
from es_hpc_mpc.perception import h_fov_ellipse_3d_ca
from es_hpc_mpc.control.cbf import discrete_cbf_lb
from es_hpc_mpc.control.esclf import clf_terms_3d, clf_terms_3d_quad

TU, TV, ALPHA = 0.85, 0.65, 0.3         # FoV CBF knobs (3C.1 detection-safe)


def build_nmpc(use_cbf=False, use_clf=True, swing_w=0.0, gamma=0.8, rho=2e3,
               hard_cbf=False, tu=TU, tv=TV, soft_fov_w=0.0):
    f_hover = P.f_hover; f_max = 2 * f_hover; wmax = 3.0
    f_dyn = dynamics_omega(P)
    rk4 = lambda x, u, dt: rk4_io(f_dyn, x, u, dt)
    N = 12; dt = 0.05; opti = ca.Opti()
    X = opti.variable(16, N + 1); U = opti.variable(4, N)
    x0p = opti.parameter(16); PR = opti.parameter(3, N + 1); VR = opti.parameter(3, N + 1)
    AR = opti.parameter(3, N)
    J = 0; opti.subject_to(X[:, 0] == x0p)
    ez = ca.DM([0, 0, 1])
    clf = clf_terms_3d(f_dyn) if use_clf else None
    S = opti.variable(N) if (use_cbf and not hard_cbf) else None
    D = opti.variable(N) if use_clf else None
    for k in range(N):
        opti.subject_to(X[:, k + 1] == rk4(X[:, k], U[:, k], dt))
        ep = X[10:13, k] - PR[:, k]; ev = X[13:16, k] - VR[:, k]
        J += 40 * ca.dot(ep, ep) + 4 * ca.dot(ev, ev)
        if swing_w:
            vrel = X[13:16, k] - X[3:6, k]
            J += swing_w * ca.dot(vrel, vrel)
        J += 2.0 * (1 - ca.dot(R_of_ca(X[6:10, k]) @ ez, ez))
        J += 0.02 * (U[0, k] - f_hover)**2 + 0.2 * ca.dot(U[1:4, k], U[1:4, k])
        opti.subject_to(opti.bounded(0, U[0, k], f_max))
        for j in range(1, 4):
            opti.subject_to(opti.bounded(-wmax, U[j, k], wmax))
        if use_clf:
            Vk, Vdk = clf(X[:, k], U[:, k], PR[:, k], VR[:, k], AR[:, k])
            opti.subject_to(Vdk <= -gamma * Vk + D[k])
            opti.subject_to(D[k] >= 0); J += rho * D[k]**2
        if use_cbf:
            hk = h_fov_ellipse_3d_ca(X[:, k], tu, tv)
            hk1 = h_fov_ellipse_3d_ca(X[:, k + 1], tu, tv)
            if hard_cbf:                    # the paper's constraint, no relaxation
                opti.subject_to(hk1 >= discrete_cbf_lb(hk, ALPHA))
            else:
                opti.subject_to(hk1 >= discrete_cbf_lb(hk, ALPHA) - S[k])
                opti.subject_to(S[k] >= 0); J += 1e4 * S[k]**2
        if soft_fov_w:                      # HPA-MPC-style baseline: FoV as a soft
            J += soft_fov_w * (1 - h_fov_ellipse_3d_ca(X[:, k], tu, tv))   # cost, no guarantee
    J += 200 * ca.dot(X[10:13, N] - PR[:, N], X[10:13, N] - PR[:, N]); opti.minimize(J)
    opti.solver("ipopt", {"print_time": False}, {"print_level": 0, "max_iter": 120, "tol": 1e-4})
    return dict(opti=opti, X=X, U=U, x0p=x0p, PR=PR, VR=VR, AR=AR, N=N, dt=dt,
                f_dyn=f_dyn, rk4=rk4, clf=clf, D=D, S=S,
                use_clf=use_clf, use_cbf=use_cbf, hard_cbf=hard_cbf,
                gamma=gamma, rho=rho, swing_w=swing_w, soft_fov_w=soft_fov_w)


def build_nmpc_slack(use_clf=True, gamma=0.8, rho=2e3):
    """SLACK-mode NMPC of the mode-scheduled hybrid controller (M15, paper Sec. on the
    s-gated CLF): the payload is ballistic, so its tracking terms and the FoV CBF are
    gated off; the quad is regulated one cable length ABOVE the payload reference
    (pref + l e3, the catch position), with the V_qa CLF enforced CLF-QP style."""
    f_hover = P.f_hover; f_max = 2 * f_hover; wmax = 3.0
    f_dyn = dynamics_omega_slack(P)
    rk4 = lambda x, u, dt: rk4_io(f_dyn, x, u, dt)
    N = 12; dt = 0.05; opti = ca.Opti()
    X = opti.variable(16, N + 1); U = opti.variable(4, N)
    x0p = opti.parameter(16); PR = opti.parameter(3, N + 1); VR = opti.parameter(3, N + 1)
    AR = opti.parameter(3, N)
    J = 0; opti.subject_to(X[:, 0] == x0p)
    ez = ca.DM([0, 0, 1]); le3 = ca.DM([0, 0, P.l])
    clf = clf_terms_3d_quad(f_dyn, l=P.l) if use_clf else None
    D = opti.variable(N) if use_clf else None
    for k in range(N):
        opti.subject_to(X[:, k + 1] == rk4(X[:, k], U[:, k], dt))
        ep = X[0:3, k] - (PR[:, k] + le3); ev = X[3:6, k] - VR[:, k]
        J += 40 * ca.dot(ep, ep) + 4 * ca.dot(ev, ev)
        J += 2.0 * (1 - ca.dot(R_of_ca(X[6:10, k]) @ ez, ez))
        J += 0.02 * (U[0, k] - f_hover)**2 + 0.2 * ca.dot(U[1:4, k], U[1:4, k])
        opti.subject_to(opti.bounded(0, U[0, k], f_max))
        for j in range(1, 4):
            opti.subject_to(opti.bounded(-wmax, U[j, k], wmax))
        if use_clf:
            Vk, Vdk = clf(X[:, k], U[:, k], PR[:, k], VR[:, k], AR[:, k])
            opti.subject_to(Vdk <= -gamma * Vk + D[k])
            opti.subject_to(D[k] >= 0); J += rho * D[k]**2
    eN = X[0:3, N] - (PR[:, N] + le3)
    J += 200 * ca.dot(eN, eN); opti.minimize(J)
    opti.solver("ipopt", {"print_time": False}, {"print_level": 0, "max_iter": 120, "tol": 1e-4})
    return dict(opti=opti, X=X, U=U, x0p=x0p, PR=PR, VR=VR, AR=AR, N=N, dt=dt,
                f_dyn=f_dyn, rk4=rk4, clf=clf, D=D, S=None,
                use_clf=use_clf, use_cbf=False, hard_cbf=False,
                gamma=gamma, rho=rho, swing_w=0.0)
