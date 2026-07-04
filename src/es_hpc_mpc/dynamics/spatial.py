"""3D quad + cable + point-payload dynamics (SO(3) attitude via quaternion).

Two models, matching the reference scripts:

- **Control model (16 states)** ``x = [pQ(3), vQ(3), q(4 wxyz), pL(3), vL(3)]`` with
  the ``u = [f, wx, wy, wz]`` interface (collective thrust + body rates feeding a
  body-rate loop). CasADi factory ``dynamics_omega`` — from
  ``python_ref/m3_nmpc_3d.py`` / ``m9_yawtrick_guided_3d.py``.
- **Plant model (19 states)** ``y = [pQ(3), vQ(3), q(4), w(3 body), pL(3), vL(3)]``
  with the ``u = [f, tau(3)]`` interface and full rigid-body attitude (inertia ``J``).
  NumPy hybrid plant (``tension``, ``rhs``, ``reset``, ``step``, ``energy``) — from
  ``python_ref/m1_dynamics_3d.py``.
"""
from __future__ import annotations

import numpy as np
import casadi as ca

from ..params import SystemParams, DEFAULT
from ..geometry import qmul, R_of, qmul_ca, R_of_ca

__all__ = [
    "split", "tension", "rhs", "reset", "step", "energy", "dynamics_omega", "dynamics_omega_slack",
]

_E3 = np.array([0, 0, 1.0])


# ----------------------- NumPy 19-state hybrid plant -----------------------
def split(y):
    """Split the 19-state vector into (pQ, vQ, q, w, pL, vL)."""
    return y[0:3], y[3:6], y[6:10], y[10:13], y[13:16], y[16:19]


def tension(y, f, p: SystemParams = DEFAULT):
    """Constraint tension fc for the 3D taut mode. Returns (fc, n, d)."""
    pQ, vQ, q, w, pL, vL = split(y)
    r = pL - pQ; d = np.linalg.norm(r); n = r / d; urel = vL - vQ; dd = n @ urel
    aQf = (f / p.mQ) * (R_of(q) @ _E3) - p.g * _E3
    aLf = -p.g * _E3
    dbar = -2 * p.zeta * p.wn * dd - p.wn**2 * (d - p.l)
    fc = (n @ (aLf - aQf) + (urel @ urel - dd**2) / d - dbar) / p.Minv
    return fc, n, d


def rhs(y, f, tau, s, p: SystemParams = DEFAULT):
    """19-state derivative; ``s=1`` taut, ``s=0`` slack. ``tau`` is the body torque."""
    pQ, vQ, q, w, pL, vL = split(y)
    Rm = R_of(q)
    aQf = (f / p.mQ) * (Rm @ _E3) - p.g * _E3
    aLf = -p.g * _E3
    if s == 1:
        fc, n, _ = tension(y, f, p)
        aQ = aQf + (fc / p.mQ) * n
        aL = aLf - (fc / p.mL) * n
    else:
        aQ = aQf
        aL = aLf
    J = p.J
    qd = 0.5 * qmul(q, np.array([0, *w]))
    wd = np.linalg.inv(J) @ (tau - np.cross(w, J @ w))
    return np.concatenate([vQ, aQ, qd, wd, vL, aL])


def reset(y, p: SystemParams = DEFAULT):
    """Inelastic slack->taut reset map (3D)."""
    pQ, vQ, q, w, pL, vL = split(y)
    r = pL - pQ; d = np.linalg.norm(r); n = r / d
    Jimp = (n @ (vL - vQ)) / p.Minv
    vQ2 = vQ + (Jimp / p.mQ) * n
    vL2 = vL - (Jimp / p.mL) * n
    pL2 = pQ + p.l * n
    return np.concatenate([pQ, vQ2, q, w, pL2, vL2])


def step(y, f, tau, s, dt, p: SystemParams = DEFAULT, nss=8):
    """Sub-stepped hybrid plant step (taut/slack switch + reset). Returns (y, s)."""
    h = dt / nss
    for _ in range(nss):
        if s == 1:
            fc, _, _ = tension(y, f, p)
            if fc < 0:
                s = 0
        k1 = rhs(y, f, tau, s, p); k2 = rhs(y + h / 2 * k1, f, tau, s, p)
        k3 = rhs(y + h / 2 * k2, f, tau, s, p); k4 = rhs(y + h * k3, f, tau, s, p)
        y = y + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
        y[6:10] /= np.linalg.norm(y[6:10])
        if s == 0:
            pQ, vQ, q, w, pL, vL = split(y)
            r = pL - pQ; d = np.linalg.norm(r); n = r / d
            if d >= p.l and n @ (vL - vQ) > 0:
                y = reset(y, p); s = 1
    return y, s


def energy(y, p: SystemParams = DEFAULT):
    """Mechanical energy of the 19-state system."""
    pQ, vQ, q, w, pL, vL = split(y)
    J = p.J
    return (0.5 * p.mQ * vQ @ vQ + 0.5 * p.mL * vL @ vL + 0.5 * w @ (J @ w)
            + p.mQ * p.g * pQ[2] + p.mL * p.g * pL[2])


# ----------------------- CasADi 16-state control models -----------------------
def dynamics_omega_slack(p: SystemParams = DEFAULT):
    """CasADi ``Function(x[16], u[4]) -> xdot[16]`` for the ``[f, omega]`` SLACK model:
    no cable coupling — the quad flies free, the payload is ballistic."""
    e3 = ca.DM([0, 0, 1])
    x = ca.SX.sym("x", 16); u = ca.SX.sym("u", 4)
    vQ = x[3:6]; q = x[6:10]; vL = x[13:16]
    f = u[0]; w = u[1:4]
    ge = p.g * e3
    qd = 0.5 * qmul_ca(q, ca.vertcat(0, w[0], w[1], w[2]))
    xdot = ca.vertcat(vQ, (f / p.mQ) * (R_of_ca(q) @ e3) - ge, qd, vL, -ge)
    return ca.Function("f_slack", [x, u], [xdot])


def dynamics_omega(p: SystemParams = DEFAULT):
    """CasADi ``Function(x[16], u[4]) -> xdot[16]`` for the ``[f, omega]`` taut model."""
    e3 = ca.DM([0, 0, 1])
    x = ca.SX.sym("x", 16); u = ca.SX.sym("u", 4)
    pQ = x[0:3]; vQ = x[3:6]; q = x[6:10]; pL = x[10:13]; vL = x[13:16]
    f = u[0]; w = u[1:4]
    r = pL - pQ; d = ca.norm_2(r); n = r / d; urel = vL - vQ; dd = ca.dot(n, urel)
    ge = p.g * e3
    aQf = (f / p.mQ) * (R_of_ca(q) @ e3) - ge
    aLf = -ge
    dbar = -2 * p.zeta * p.wn * dd - p.wn**2 * (d - p.l)
    fc = (ca.dot(n, aLf - aQf) + (ca.dot(urel, urel) - dd**2) / d - dbar) / p.Minv
    qd = 0.5 * qmul_ca(q, ca.vertcat(0, w[0], w[1], w[2]))
    xdot = ca.vertcat(vQ, aQf + (fc / p.mQ) * n, qd, vL, aLf - (fc / p.mL) * n)
    return ca.Function("f", [x, u], [xdot])
