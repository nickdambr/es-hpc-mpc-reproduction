"""acados backend for the co-sim NMPC (closed_loop_node.py --solver acados).

The SAME formulation as nmpc_ipopt.build_nmpc (16-state taut payload tracking,
[f, omega] input, N=12 @ 50 ms, tilt + control regularisation, bounds), with

- the ES-CLF enforced per stage (the paper's CLF-QP form, default): the soft
  one-sided h-constraint -(Vdot(x_k,u_k) + gamma V(x_k)) >= -d_k with slack cost
  rho d_k^2; the stage references (pr, vr, ar) enter as acados parameters;
- optionally the legacy swing-damping LS rows (swing_w |vL - vQ|^2, 3C.3);
- the optional elliptical FoV CBF per stage as the one-step condition
  h(F(x_k,u_k)) >= (1-alpha) h(x_k) [- s_k], hard or soft (slack cost 1e4 s^2)

-- exactly the IPOPT version, so the two solvers are interchangeable answers to
the same OCP (validated: nominal + kick+CBF co-sims, legacy AND ES-CLF builds).

Solver: SQP + partial-condensing HPIPM, ERK(4) shooting, Gauss-Newton Hessian on
the nonlinear-LS cost (the tilt term is exactly LS: R_of_ca normalises q, so
2(1 - e3'R e3) = |[2qx, 2qy]|^2/|q|^2), tol 1e-4.

ES-CLF numerics (measured, sim/acados_parity.py 2026-06-11): the CLF decrease
constraint is ACTIVE in nominal tracking; GN+funnel converges on ~95-99% of solves
and stops at max-iter NEAR-STATIONARY on the rest -- those iterates are ACCEPTED
when the KKT residuals are < 1e-2 (_ok), because discarding them (hold-previous-u0)
is what cascaded the live loop into divergence. The exact-Hessian+CONVEXIFY variant
(hess="exact") is strictly worse self-driven (QP failures from degraded warm
starts) and is kept only as an experiment knob. u0 agreement with IPOPT on the CLF
build: median ~1e-3, p95 ~1e-2 (occasional ~0.7 jumps where the nonconvex OCP has
distinct near-optimal solutions; the closed loop is indifferent -- bench RMSE
matches IPOPT to the millimetre).

The generated/compiled solver is cached on the mounted volume
(/src/.acados_cache/<name>_<formulation-hash>): the first acados run pays the
codegen+gcc once (~20 s), later container runs just reload the shared lib.
Container-only module (needs acados_template + /pkg); never imported on Windows.
"""
import os
import sys
import shutil
import hashlib

import numpy as np
import casadi as ca

sys.path.insert(0, "/pkg")
from es_hpc_mpc import DEFAULT as P
from es_hpc_mpc.integrators import rk4_io
from es_hpc_mpc.dynamics.spatial import dynamics_omega, dynamics_omega_slack
from es_hpc_mpc.perception import h_fov_ellipse_3d_ca
from es_hpc_mpc.control.cbf import discrete_cbf_lb
from es_hpc_mpc.control.esclf import clf_terms_3d, clf_terms_3d_quad

FORMULATION_REV = 8                     # bump on any change below to invalidate caches
TU, TV, ALPHA = 0.85, 0.65, 0.3         # FoV CBF knobs (3C.1 detection-safe)


def _cache_key(use_cbf, use_clf, swing_w, gamma, rho, hard_cbf, N, dt, hess, rti,
               max_iter=0, mode="taut"):
    try:
        from importlib.metadata import version
        av = version("acados_template")
    except Exception:
        av = "unknown"
    knobs = (FORMULATION_REV, av, use_cbf, use_clf, swing_w, gamma, rho, hard_cbf, N, dt,
             hess, rti, max_iter, mode, P.mQ, P.mL, P.l, P.g, P.zeta, P.wn, P.Minv,
             P.f_hover, 40, 4, 2.0, 0.02, 0.2, 200, TU, TV, ALPHA, 2e4)
    return hashlib.md5(repr(knobs).encode()).hexdigest()[:10]


def _build_ocp(use_cbf, N, dt, use_clf=True, swing_w=0.0, gamma=0.8, rho=2e3,
               hard_cbf=False, hess="gn", rti=False, max_iter=0, mode="taut"):
    from acados_template import AcadosOcp, AcadosModel
    try:
        from acados_template import ACADOS_INFTY
    except ImportError:
        from acados_template.utils import ACADOS_INFTY
    f_hover = P.f_hover; f_max = 2 * f_hover; wmax = 3.0
    x = ca.SX.sym("x", 16); u = ca.SX.sym("u", 4)
    if mode == "slack":                         # ballistic payload: no cable coupling,
        f_dyn = dynamics_omega_slack(P)         # no payload terms, no CBF (build_nmpc_slack)
        use_cbf = False; swing_w = 0.0
    else:
        f_dyn = dynamics_omega(P)

    model = AcadosModel()
    model.name = "es_hpc_cosim" + ("_slk" if mode == "slack" else "") \
        + ("_clf" if use_clf else "") \
        + ("_hcbf" if (use_cbf and hard_cbf) else "_cbf" if use_cbf else "") \
        + ("_sw" if swing_w else "") + ("_eh" if hess == "exact" else "") \
        + ("_rti" if rti else "")
    model.x, model.u = x, u
    model.f_expl_expr = f_dyn(x, u)
    # stage reference (pr, vr, ar) as parameters: the ES-CLF constraint needs them
    # (the LS cost keeps using yref; both are set per stage in step())
    pp = ca.SX.sym("pp", 9)
    model.p = pp

    # the IPOPT cost, written as nonlinear least squares (0.5|y-yref|^2_W) so
    # Gauss-Newton applies: c*(e)^2 -> W=2c. The tilt term is exact for ANY q:
    # R_of_ca normalises, so 2(1 - e3'R e3) = |[2qx, 2qy]|^2 / |q|^2.
    qn = ca.norm_2(x[6:10])
    if mode == "slack":                         # quad to the catch point pr + l e3
        rows = [x[0:3],                         # quad position      (ref pr_k + l e3, W 80)
                x[3:6]]                         # quad velocity      (ref vr_k, W 8)
        y_e = x[0:3]                            # terminal: 200|pQ - (pr_N + l e3)|^2
    else:
        rows = [x[10:13],                       # payload position   (ref pr_k, W 80)
                x[13:16]]                       # payload velocity   (ref vr_k, W 8)
        y_e = x[10:13]                          # terminal: 200|pL - pr_N|^2 -> W 400
    wts = [80.0] * 3 + [8.0] * 3
    if swing_w:
        rows.append(x[13:16] - x[3:6])          # swing damping vrel (ref 0, W 2*swing_w)
        wts += [2.0 * swing_w] * 3
    rows += [2 * x[7] / qn, 2 * x[8] / qn,      # tilt residuals     (ref 0,    W 2)
             u[0],                              # thrust             (ref f_hover, W .04)
             u[1:4]]                            # body rates         (ref 0,    W .4)
    wts += [2.0] * 2 + [0.04] + [0.4] * 3
    y = ca.vertcat(*rows)
    W = np.diag(wts)
    ny = len(wts)
    yref = np.zeros(ny); yref[ny - 4] = f_hover

    ocp = AcadosOcp()
    ocp.model = model
    ocp.cost.cost_type_0 = "NONLINEAR_LS"
    ocp.cost.cost_type = "NONLINEAR_LS"
    ocp.cost.cost_type_e = "NONLINEAR_LS"
    model.cost_y_expr_0 = y; model.cost_y_expr = y; model.cost_y_expr_e = y_e
    ocp.cost.W_0 = W; ocp.cost.W = W; ocp.cost.W_e = 400.0 * np.eye(3)
    ocp.cost.yref_0 = yref.copy(); ocp.cost.yref = yref.copy()
    ocp.cost.yref_e = np.zeros(3)
    ocp.constraints.idxbu = np.arange(4)
    ocp.constraints.lbu = np.array([0.0, -wmax, -wmax, -wmax])
    ocp.constraints.ubu = np.array([f_max, wmax, wmax, wmax])
    x0 = np.zeros(16); x0[6] = 1.0; x0[2] = 1.5; x0[10:13] = [0, 0, 1.5 - P.l]
    ocp.constraints.x0 = x0             # placeholder; overwritten every solve
    ocp.parameter_values = np.zeros(9)

    # nonlinear stage constraints (k = 0..N-1, i.e. acados stage 0 + path 1..N-1):
    # [CBF (hard or soft)] + [ES-CLF (soft)], both one-sided lower bounds
    cons = []; soft_idx = []; soft_Z = []
    if use_cbf:
        hk = h_fov_ellipse_3d_ca(x, TU, TV)
        hk1 = h_fov_ellipse_3d_ca(rk4_io(f_dyn, x, u, dt), TU, TV)
        cons.append(hk1 - discrete_cbf_lb(hk, ALPHA))
        if not hard_cbf:                # acados slack 0.5*Z*s^2 -> Z=2e4 = IPOPT 1e4 S^2
            soft_idx.append(0); soft_Z.append(2e4)
    if use_clf:
        clf = clf_terms_3d_quad(f_dyn, l=P.l) if mode == "slack" else clf_terms_3d(f_dyn)
        Vk, Vdk = clf(x, u, pp[0:3], pp[3:6], pp[6:9])
        cons.append(-(Vdk + gamma * Vk))
        soft_idx.append(len(cons) - 1); soft_Z.append(2 * rho)
    if cons:
        nh = len(cons)
        ch = ca.vertcat(*cons)
        model.con_h_expr_0 = ch; model.con_h_expr = ch
        ocp.constraints.lh_0 = np.zeros(nh); ocp.constraints.lh = np.zeros(nh)
        ocp.constraints.uh_0 = np.full(nh, ACADOS_INFTY)
        ocp.constraints.uh = np.full(nh, ACADOS_INFTY)  # one-sided: no upper slack
        if soft_idx:
            si = np.array(soft_idx); sz = np.array(soft_Z)
            ocp.constraints.idxsh_0 = si; ocp.constraints.idxsh = si
            ocp.cost.Zl_0 = sz; ocp.cost.Zu_0 = sz
            ocp.cost.zl_0 = np.zeros(len(si)); ocp.cost.zu_0 = np.zeros(len(si))
            ocp.cost.Zl = sz; ocp.cost.Zu = sz
            ocp.cost.zl = np.zeros(len(si)); ocp.cost.zu = np.zeros(len(si))

    so = ocp.solver_options
    so.N_horizon = N; so.tf = N * dt
    so.cost_scaling = np.ones(N + 1)    # raw sum over stages, as the IPOPT version
    so.integrator_type = "ERK"
    so.sim_method_num_stages = 4; so.sim_method_num_steps = 1   # = the IPOPT rk4 shooting
    hard_regime = use_cbf or use_clf
    so.qp_solver = "PARTIAL_CONDENSING_HPIPM"
    if hess == "exact":
        # the ES-CLF decrease constraint is ACTIVE in nominal tracking and highly
        # nonlinear: Gauss-Newton (cost-only curvature) oscillates; the exact
        # Lagrangian Hessian + convexification is the principled treatment
        so.hessian_approx = "EXACT"
        so.regularize_method = "CONVEXIFY"
        so.exact_hess_dyn = 1; so.exact_hess_cost = 1; so.exact_hess_constr = 1
    else:
        so.hessian_approx = "GAUSS_NEWTON"
    if rti:
        so.nlp_solver_type = "SQP_RTI"
    else:
        so.nlp_solver_type = "SQP"
        so.nlp_solver_max_iter = max_iter or (200 if hard_regime else 50)
        # plain full steps for tracking; with the CBF/CLF the post-kick state is
        # violently infeasible and full steps oscillate: funnel line search for the
        # violent-transient regime
        so.globalization = "FUNNEL_L1PEN_LINESEARCH" if hard_regime else "FIXED_STEP"
    if hard_regime and hess != "exact":
        so.levenberg_marquardt = 1e-2   # LM damping compensates the missing curvature
    so.nlp_solver_tol_stat = 1e-4; so.nlp_solver_tol_eq = 1e-4
    so.nlp_solver_tol_ineq = 1e-4; so.nlp_solver_tol_comp = 1e-4
    return ocp


class AcadosNMPC:
    """Drop-in for the IPOPT control block: step() = warm solve + cold retry (M15)."""

    def __init__(self, use_cbf=False, use_clf=True, swing_w=0.0, gamma=0.8, rho=2e3,
                 hard_cbf=False, hess=None, rti=False, lax_tol=np.inf, max_iter=0,
                 mode="taut", N=12, dt=0.05, cache_root="/src/.acados_cache"):
        # lax_tol=inf: ACCEPT every max-iter iterate -- the funnel line search keeps
        # iterates merit-monotone, so a stalled solve is still >= its warm start,
        # while DISCARDING it (hold-previous-u0) is what cascaded the live ES-CLF
        # runs into divergence (noisy-kick matrix, acados_parity.py: 0/320 failures
        # at lax=inf vs the live 164/480 hold-cascade; closed-loop RMSE unchanged)
        from acados_template import AcadosOcpSolver
        self.lax_tol = lax_tol
        if hess is None:
            # GN everywhere: measured (acados_parity.py, 2026-06-11) — the exact-Hessian
            # + CONVEXIFY build collapses when acados DRIVES the loop (300/320 QP
            # failures from degraded warm starts); GN converges 304-316/320 with the
            # remaining solves stopping at max-iter near-stationary (accepted below)
            hess = "gn"
        self.N, self.dt = N, dt
        self.f_hover = P.f_hover
        # mode-consistent dynamics for the cold rollout
        self._f_dyn = dynamics_omega_slack(P) if mode == "slack" else dynamics_omega(P)
        ocp = _build_ocp(use_cbf, N, dt, use_clf=use_clf, swing_w=swing_w,
                         gamma=gamma, rho=rho, hard_cbf=hard_cbf, hess=hess, rti=rti,
                         max_iter=max_iter, mode=mode)
        self._ny = int(ocp.cost.yref.size)
        # slack mode: the LS reference is the QUAD catch point pr + l e3 (the CLF
        # parameters stay the raw payload reference; clf_terms_3d_quad adds l e3)
        self._ref_ofs = np.array([0.0, 0.0, P.l]) if mode == "slack" else np.zeros(3)
        cdir = os.path.join(cache_root, "%s_%s" % (ocp.model.name,
                            _cache_key(use_cbf, use_clf, swing_w, gamma, rho, hard_cbf,
                                       N, dt, hess, rti, max_iter, mode)))
        jf = os.path.join(cdir, "ocp.json")
        ocp.code_export_directory = os.path.join(cdir, "c_generated_code")
        os.makedirs(cdir, exist_ok=True)
        cached = os.path.exists(jf)
        try:
            self.solver = AcadosOcpSolver(ocp, json_file=jf, generate=not cached, build=not cached)
            print("[acados] solver %s (%s)" % (ocp.model.name,
                  "cached" if cached else "generated+compiled"), flush=True)
        except Exception:
            if not cached:
                raise
            shutil.rmtree(cdir, ignore_errors=True)   # stale cache: regenerate once
            os.makedirs(cdir, exist_ok=True)
            self.solver = AcadosOcpSolver(ocp, json_file=jf, generate=True, build=True)
            print("[acados] stale cache rebuilt: %s" % ocp.model.name, flush=True)

    def _warm(self, Xg, Ug):
        for k in range(self.N + 1):
            self.solver.set(k, "x", np.asarray(Xg[:, k]))
            if k < self.N:
                self.solver.set(k, "u", np.asarray(Ug[:, k]))

    def _rollout(self, x0):
        """Hover-input rollout: a dynamically CONSISTENT cold start (the M15 tiled
        restart violates the shooting constraints hugely after a kick; SQP cares)."""
        u = ca.DM([self.f_hover, 0, 0, 0])
        X = np.empty((16, self.N + 1)); X[:, 0] = x0
        for k in range(self.N):
            xn = np.array(rk4_io(self._f_dyn, ca.DM(X[:, k]), u, self.dt)).flatten()
            xn[6:10] /= np.linalg.norm(xn[6:10])
            X[:, k + 1] = xn
        return X

    def _ok(self, status):
        """Accept a solve: converged, OR stopped at max-iter on a near-stationary
        iterate (KKT residuals < lax_tol; inf = accept any max-iter iterate, which
        the funnel keeps merit-decreasing). A 20 Hz loop is better served by a
        slightly suboptimal fresh control than by holding the previous one: the
        discarded-iterate path is what cascaded the live ES-CLF runs (measured)."""
        if status == 0:
            return True
        if status == 2:
            if np.isinf(self.lax_tol):
                return True
            try:
                return bool(np.max(self.solver.get_residuals()) < self.lax_tol)
            except Exception:
                return False
        return False

    def step(self, x_hat, PRv, VRv, ARv, Xg, Ug):
        """One control solve. Returns (X, U, ok); on failure X/U pass through."""
        s = self.solver
        s.set(0, "lbx", x_hat); s.set(0, "ubx", x_hat)
        yr = np.zeros(self._ny); yr[self._ny - 4] = self.f_hover
        for k in range(self.N):
            yr[0:3] = PRv[:, k] + self._ref_ofs; yr[3:6] = VRv[:, k]
            s.set(k, "yref", yr)
            s.set(k, "p", np.concatenate([PRv[:, k], VRv[:, k], ARv[:, k]]))
        s.set(self.N, "yref", np.asarray(PRv[:, self.N] + self._ref_ofs))
        s.set(self.N, "p", np.concatenate([PRv[:, self.N], VRv[:, self.N], ARv[:, -1]]))
        self._warm(Xg, Ug)
        if not self._ok(s.solve()):
            self._warm(self._rollout(x_hat),
                       np.tile([self.f_hover, 0, 0, 0], (self.N, 1)).T)
            if not self._ok(s.solve()):
                return Xg, Ug, False
        X = np.column_stack([s.get(k, "x") for k in range(self.N + 1)])
        U = np.column_stack([s.get(k, "u") for k in range(self.N)])
        return X, U, True
