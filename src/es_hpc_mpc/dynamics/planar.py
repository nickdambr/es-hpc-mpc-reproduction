"""2D planar quad + cable + point-payload dynamics (maximal coordinates).

State ``y = [xQ, zQ, vxQ, vzQ, th, om, xL, zL, vxL, vzL]`` (10). The rigid cable is a
constraint force (tension) ``fc``, Baumgarte-stabilised so ``d -> l``; ``fc`` may go
negative, which is the guard that switches TAUT -> SLACK. Lifted verbatim from the
reference scripts (``python_ref/m1_dynamics_2d.py``, ``m3_nmpc_2d.py``,
``m7_estimation_2d.py``, ``m9b_experiment2_2d.py``) so the package is numerically
identical; per-experiment optional wind/drag terms are parametrised.

Two flavours are provided:
- **NumPy** primitives (``kin``, ``tension``, ``taut_rhs``, ``slack_rhs``, ``reset``,
  ``energy``) plus hybrid simulation drivers (``simulate_hybrid_ivp``, ``hybrid_step``)
  for the true plant.
- **CasADi** factories (``taut_dynamics``, ``taut_dynamics_drag``) returning a
  ``ca.Function(x, u) -> xdot`` for the NMPC prediction model.
"""
from __future__ import annotations

import numpy as np
import casadi as ca

from ..params import SystemParams, DEFAULT

__all__ = [
    "kin", "tension", "taut_rhs", "slack_rhs", "reset", "energy",
    "simulate_hybrid_ivp", "hybrid_step",
    "taut_dynamics", "taut_dynamics_drag", "slack_dynamics",
]


# ----------------------------- NumPy primitives -----------------------------
def kin(y):
    """Cable kinematics: returns (pQ, vQ, pL, vL, r, d, n, u)."""
    pQ = y[0:2]; vQ = y[2:4]; pL = y[6:8]; vL = y[8:10]
    r = pL - pQ
    d = np.linalg.norm(r)
    n = r / d if d > 1e-9 else np.array([0.0, -1.0])
    u = vL - vQ
    return pQ, vQ, pL, vL, r, d, n, u


def tension(y, f, p: SystemParams = DEFAULT):
    """Constraint tension fc for the taut mode (can be negative -> goes slack)."""
    pQ, vQ, pL, vL, r, d, n, u = kin(y)
    th = y[4]
    b3 = np.array([-np.sin(th), np.cos(th)])
    aQf = (f / p.mQ) * b3 - np.array([0, p.g])
    aLf = -np.array([0, p.g])
    ddot = n @ u
    dbar = -2 * p.zeta * p.wn * ddot - p.wn**2 * (d - p.l)
    fc = (n @ (aLf - aQf) + (u @ u - ddot**2) / d - dbar) / p.Minv
    return fc, n


def taut_rhs(y, f, tau, p: SystemParams = DEFAULT, Fw=0.0):
    """Taut-mode state derivative. ``Fw`` is an optional lateral wind force on the
    payload (x-direction), as used by the M7 estimation scenario."""
    pQ, vQ, pL, vL, r, d, n, u = kin(y)
    th = y[4]; om = y[5]
    b3 = np.array([-np.sin(th), np.cos(th)])
    ge = np.array([0, p.g])
    aQf = (f / p.mQ) * b3 - ge
    aLf = -ge + np.array([Fw / p.mL, 0.0])
    ddot = n @ u
    dbar = -2 * p.zeta * p.wn * ddot - p.wn**2 * (d - p.l)
    fc = (n @ (aLf - aQf) + (u @ u - ddot**2) / d - dbar) / p.Minv
    return np.concatenate([vQ, aQf + (fc / p.mQ) * n, [om, tau / p.Iyy], vL, aLf - (fc / p.mL) * n])


def slack_rhs(y, f, tau, p: SystemParams = DEFAULT):
    """Slack-mode state derivative: payload free-falls, decoupled from the quad."""
    th = y[4]
    b3 = np.array([-np.sin(th), np.cos(th)])
    ge = np.array([0, p.g])
    aQ = (f / p.mQ) * b3 - ge
    aL = -ge
    return np.concatenate([y[2:4], aQ, [y[5], tau / p.Iyy], y[8:10], aL])


def reset(y, p: SystemParams = DEFAULT):
    """Inelastic slack->taut reset map (removes radial relative velocity)."""
    pQ, vQ, pL, vL, r, d, n, u = kin(y)
    J = (n @ u) / p.Minv
    vQ2 = vQ + (J / p.mQ) * n
    vL2 = vL - (J / p.mL) * n
    pL2 = pQ + p.l * n
    return np.concatenate([pQ, vQ2, y[4:6], pL2, vL2])


def energy(y, p: SystemParams = DEFAULT):
    """Mechanical energy (rigid cable: no spring PE)."""
    pQ, vQ, pL, vL, r, d, n, u = kin(y)
    ke = 0.5 * p.mQ * vQ @ vQ + 0.5 * p.mL * vL @ vL + 0.5 * p.Iyy * y[5]**2
    pe = p.mQ * p.g * pQ[1] + p.mL * p.g * pL[1]
    return ke + pe


# ----------------------------- Hybrid simulation -----------------------------
def simulate_hybrid_ivp(y0, control, s0, T, p: SystemParams = DEFAULT, dt=2e-3):
    """Event-based hybrid simulation (SciPy ``solve_ivp`` with terminal events),
    matching ``python_ref/m1_dynamics_2d.py``. ``control`` is ``f(t, y) -> (f, tau)``.
    Returns ``(t, y, s)`` with ``y`` shaped (10, n)."""
    from scipy.integrate import solve_ivp

    def rhs(t, y, s):
        f, tau = control(t, y)
        return taut_rhs(y, f, tau, p) if s == 1 else slack_rhs(y, f, tau, p)

    t0 = 0.0
    y = y0.copy()
    s = s0
    ts, ys, ss = [], [], []
    while t0 < T - 1e-9:
        if s == 1:
            def ev(t, yy, *a):
                f, _ = control(t, yy)
                return tension(yy, f, p)[0]
            ev.terminal = True; ev.direction = -1
        else:
            def ev(t, yy, *a):
                return np.linalg.norm(yy[6:8] - yy[0:2]) - p.l
            ev.terminal = True; ev.direction = +1
        sol = solve_ivp(rhs, [t0, T], y, args=(s,), events=ev,
                        max_step=dt, rtol=1e-9, atol=1e-10)
        ts.append(sol.t); ys.append(sol.y); ss.append(np.full(sol.t.shape, s))
        if sol.status == 1 and sol.t_events[0].size > 0:
            y = sol.y[:, -1].copy(); t0 = sol.t[-1]
            if s == 0:
                _, _, _, _, _, d, n, u = kin(y)
                if n @ u > 0:
                    y = reset(y, p)
                s = 1
            else:
                s = 0
        else:
            break
    return np.concatenate(ts), np.concatenate(ys, axis=1), np.concatenate(ss)


def hybrid_step(y, s, f, tau, dt, p: SystemParams = DEFAULT, nss=6):
    """Sub-stepped fixed-dt hybrid plant step (taut/slack switch + reset), matching
    ``python_ref/m9b_experiment2_2d.py``. Returns ``(y, s)``."""
    h = dt / nss
    for _ in range(nss):
        if s == 1:
            fc, _ = tension(y, f, p)
            if fc < 0:
                s = 0
        if s == 1:
            k1 = taut_rhs(y, f, tau, p); k2 = taut_rhs(y + h / 2 * k1, f, tau, p)
            k3 = taut_rhs(y + h / 2 * k2, f, tau, p); k4 = taut_rhs(y + h * k3, f, tau, p)
            y = y + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
        else:
            k1 = slack_rhs(y, f, tau, p); k2 = slack_rhs(y + h / 2 * k1, f, tau, p)
            k3 = slack_rhs(y + h / 2 * k2, f, tau, p); k4 = slack_rhs(y + h * k3, f, tau, p)
            y = y + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
            r = y[6:8] - y[0:2]; d = np.linalg.norm(r); n = r / d
            if d >= p.l and n @ (y[8:10] - y[2:4]) > 0:
                y = reset(y, p); s = 1
    return y, s


# ----------------------------- CasADi factories -----------------------------
def _taut_xdot_ca(x, u, p: SystemParams, adrag=None):
    pQ = x[0:2]; vQ = x[2:4]; th = x[4]; om = x[5]; pL = x[6:8]; vL = x[8:10]
    f = u[0]; tau = u[1]
    r = pL - pQ
    d = ca.sqrt(r[0]**2 + r[1]**2)
    n = r / d
    urel = vL - vQ
    ddot = ca.dot(n, urel)
    b3 = ca.vertcat(-ca.sin(th), ca.cos(th))
    ge = ca.vertcat(0, p.g)
    aQf = (f / p.mQ) * b3 - ge
    aLf = -ge if adrag is None else -ge + adrag
    dbar = -2 * p.zeta * p.wn * ddot - p.wn**2 * (d - p.l)
    fc = (ca.dot(n, aLf - aQf) + (ca.dot(urel, urel) - ddot**2) / d - dbar) / p.Minv
    return ca.vertcat(vQ, aQf + (fc / p.mQ) * n, om, tau / p.Iyy, vL, aLf - (fc / p.mL) * n)


def taut_dynamics(p: SystemParams = DEFAULT):
    """CasADi ``Function(x[10], u[2]) -> xdot[10]`` for the taut prediction model."""
    x = ca.SX.sym("x", 10); u = ca.SX.sym("u", 2)
    return ca.Function("f", [x, u], [_taut_xdot_ca(x, u, p)])


def taut_dynamics_drag(p: SystemParams = DEFAULT):
    """CasADi ``Function(x[10], u[2], kd, vwind[2]) -> xdot[10]`` with quadratic
    payload drag ``a_drag = -(kd/mL)|vL - vwind|(vL - vwind)`` (M10 extension)."""
    x = ca.SX.sym("x", 10); u = ca.SX.sym("u", 2)
    kd = ca.SX.sym("kd"); vw = ca.SX.sym("vw", 2)
    vrel = x[8:10] - vw
    sp = ca.sqrt(vrel[0]**2 + vrel[1]**2 + 1e-6)
    adrag = -(kd / p.mL) * sp * vrel
    return ca.Function("f", [x, u, kd, vw], [_taut_xdot_ca(x, u, p, adrag=adrag)])


def slack_dynamics(p: SystemParams = DEFAULT):
    """CasADi ``Function(x[10], u[2]) -> xdot[10]`` for the SLACK prediction model:
    the payload free-falls (no tension), decoupled from the quad. Used by the
    hybrid-aware NMPC while the cable is slack."""
    x = ca.SX.sym("x", 10); u = ca.SX.sym("u", 2)
    vQ = x[2:4]; th = x[4]; om = x[5]; vL = x[8:10]
    f = u[0]; tau = u[1]
    b3 = ca.vertcat(-ca.sin(th), ca.cos(th))
    ge = ca.vertcat(0, p.g)
    aQ = (f / p.mQ) * b3 - ge
    aL = -ge
    xdot = ca.vertcat(vQ, aQ, om, tau / p.Iyy, vL, aL)
    return ca.Function("f", [x, u], [xdot])
