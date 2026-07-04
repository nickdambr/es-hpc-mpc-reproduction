"""Baseline taut tracking NMPC (M3) as a reusable CasADi ``Opti`` factory.

Multiple-shooting, RK4 dynamics, payload tracking + input/attitude regularisation,
re-solved every step with warm start. Weights default to the validated M3 values;
experiments needing ES-CLF / CBF constraints (M4/M5/M6/M9/M10) assemble their own
``Opti`` using :mod:`es_hpc_mpc.dynamics`, :mod:`es_hpc_mpc.perception` and
:mod:`es_hpc_mpc.control.esclf`.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import casadi as ca

from ..params import SystemParams, DEFAULT
from ..integrators import rk4_io
from ..dynamics.planar import taut_dynamics

__all__ = ["TrackingWeights", "build_taut_tracking_nmpc"]


@dataclass
class TrackingWeights:
    Qp: tuple = (200.0, 200.0)   # payload position
    Qv: tuple = (10.0, 10.0)     # payload velocity
    R: tuple = (0.01, 0.15)      # input deviation from hover
    wth: float = 1.5             # attitude angle
    wom: float = 0.05            # attitude rate
    term: float = 10.0           # terminal position multiplier


def build_taut_tracking_nmpc(p: SystemParams = DEFAULT, N=30, dt=0.05,
                             weights: TrackingWeights = None,
                             tau_max=2.0, f_max=None):
    """Build the M3 tracking NMPC. Returns ``(opti, X, U, x0p, Pref, Vref)``.

    The caller sets ``x0p`` (current state) and the reference matrices ``Pref``/``Vref``
    (shape (2, N+1)) each step, warm-starts ``X``/``U``, and solves.
    """
    if weights is None:
        weights = TrackingWeights()
    if f_max is None:
        f_max = 2.0 * p.f_hover

    f_dyn = taut_dynamics(p)
    opti = ca.Opti()
    X = opti.variable(10, N + 1)
    U = opti.variable(2, N)
    x0p = opti.parameter(10)
    Pref = opti.parameter(2, N + 1)
    Vref = opti.parameter(2, N + 1)

    Qp = ca.diag(weights.Qp)
    Qv = ca.diag(weights.Qv)
    R = ca.diag(weights.R)
    J = 0
    opti.subject_to(X[:, 0] == x0p)
    for k in range(N):
        opti.subject_to(X[:, k + 1] == rk4_io(f_dyn, X[:, k], U[:, k], dt))
        ep = X[6:8, k] - Pref[:, k]
        ev = X[8:10, k] - Vref[:, k]
        J += ca.mtimes([ep.T, Qp, ep]) + ca.mtimes([ev.T, Qv, ev])
        J += weights.wth * X[4, k]**2 + weights.wom * X[5, k]**2
        du = U[:, k] - ca.vertcat(p.f_hover, 0)
        J += ca.mtimes([du.T, R, du])
        opti.subject_to(opti.bounded(0, U[0, k], f_max))
        opti.subject_to(opti.bounded(-tau_max, U[1, k], tau_max))
    epN = X[6:8, N] - Pref[:, N]
    J += weights.term * ca.mtimes([epN.T, Qp, epN])
    opti.minimize(J)
    opti.solver("ipopt", {"print_time": False}, {"print_level": 0, "max_iter": 200, "tol": 1e-6})
    return opti, X, U, x0p, Pref, Vref
