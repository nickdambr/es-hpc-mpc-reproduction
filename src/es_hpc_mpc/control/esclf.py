"""Exponentially-Stabilising Control Lyapunov Function (ES-CLF) pieces.

Composite CLF ``V = V_payload + V_attitude`` with cross terms that make each 2x2 block
positive-definite and give exponential decay. The reference experiments use slightly
different forms (setpoint regulation in M4, moving reference in M9, an s-gated
composite for logging in M9b); these helpers cover all three. Gains default to the
validated values; ``Vdot_analytic`` matches the hand-written derivative in M9/M9b,
while M4 differentiates ``V_expr`` with CasADi autodiff.
"""
from __future__ import annotations

from dataclasses import dataclass
import numpy as np
import casadi as ca

__all__ = ["ESCLFGains", "V_expr", "Vdot_analytic", "V_composite_np", "V_composite_ca",
           "V_expr_3d", "clf_terms_3d", "clf_terms_3d_quad"]


@dataclass(frozen=True)
class ESCLFGains:
    kp: float = 6.0    # payload position
    mv: float = 1.0    # payload velocity
    c1: float = 0.8    # payload cross term
    kth: float = 0.5   # attitude angle
    mom: float = 0.05  # attitude rate
    c2: float = 0.05   # attitude cross term


def V_expr(x, pref, vref, gains: ESCLFGains = ESCLFGains()):
    """CasADi ES-CLF value ``V(x)`` tracking ``(pref, vref)`` (setpoint: ``vref=0``).

    ``x`` is the 10-state planar vector; ``eP = pL - pref``, ``eV = vL - vref``.
    """
    g = gains
    eP = x[6:8] - pref
    eV = x[8:10] - vref
    th = x[4]; om = x[5]
    return (0.5 * g.kp * ca.dot(eP, eP) + 0.5 * g.mv * ca.dot(eV, eV) + g.c1 * ca.dot(eP, eV)
            + 0.5 * g.kth * th**2 + 0.5 * g.mom * om**2 + g.c2 * th * om)


def Vdot_analytic(x, u, pref, vref, aref, f_dyn, gains: ESCLFGains = ESCLFGains()):
    """Analytic time-derivative ``Vdot(x, u)`` along the dynamics ``f_dyn`` (CasADi),
    matching ``python_ref/m9_integrated_2d.py`` / ``m9b_experiment2_2d.py``."""
    g = gains
    eP = x[6:8] - pref
    eV = x[8:10] - vref
    th = x[4]; om = x[5]
    xd = f_dyn(x, u)
    aL = xd[8:10]; thdd = xd[5]
    Vt = g.kp * ca.dot(eP, eV) + g.mv * ca.dot(eV, aL - aref) + g.c1 * (ca.dot(eV, eV) + ca.dot(eP, aL - aref))
    Vr = g.kth * th * om + g.mom * om * thdd + g.c2 * (om**2 + th * thdd)
    return Vt + Vr


def V_expr_3d(x, pref, vref, gains: ESCLFGains = ESCLFGains()):
    """CasADi ES-CLF value ``V(x)`` on the 16-state spatial taut model tracking
    ``(pref, vref)``: the planar composite payload block taken to R^3 plus the tilt
    1-cos form ``kth (1 - e3'R(q)e3)`` (= ``kth th^2/2`` to second order, matching the
    planar ``0.5 kth th^2``). The planar rate/cross attitude terms (``mom``, ``c2``)
    have no counterpart here: omega is an INPUT of the [f, omega] model, not a state,
    so the attitude part has relative degree 1 through the body rates.
    """
    g = gains
    eP = x[10:13] - pref
    eV = x[13:16] - vref
    tilt = 2 * (x[7]**2 + x[8]**2) / ca.dot(x[6:10], x[6:10])  # 1 - e3'R(q)e3, any |q|
    return (0.5 * g.kp * ca.dot(eP, eP) + 0.5 * g.mv * ca.dot(eV, eV)
            + g.c1 * ca.dot(eP, eV) + g.kth * tilt)


def clf_terms_3d(f_dyn, gains: ESCLFGains = ESCLFGains()):
    """``ca.Function (x, u, pref, vref, aref) -> (V, Vdot)`` for the 16-state model.

    ``Vdot`` is the total derivative along ``f_dyn`` with a MOVING reference:
    autodiff for the state part plus the explicit reference-rate terms
    ``dV/dpref . vref + dV/dvref . aref`` (the M9 convention, exact, no small-angle).
    """
    g = gains
    x = ca.SX.sym("x", 16); u = ca.SX.sym("u", 4)
    pr = ca.SX.sym("pr", 3); vr = ca.SX.sym("vr", 3); ar = ca.SX.sym("ar", 3)
    V = V_expr_3d(x, pr, vr, g)
    eP = x[10:13] - pr; eV = x[13:16] - vr
    Vdot = (ca.jtimes(V, x, f_dyn(x, u))
            - ca.dot(g.kp * eP + g.c1 * eV, vr)
            - ca.dot(g.mv * eV + g.c1 * eP, ar))
    return ca.Function("clf3d", [x, u, pr, vr, ar], [V, Vdot])


def clf_terms_3d_quad(f_dyn, gains: ESCLFGains = ESCLFGains(), l=0.5,
                      kq=6.0, mvq=1.0, cq=0.8):
    """``ca.Function (x, u, pref, vref, aref) -> (V, Vdot)``: the quad+attitude part
    ``V_qa`` of the paper's s-gated composite CLF, in 3D, for the SLACK mode — the
    payload is ballistic (uncontrollable, its CLF gated off) and the quad is regulated
    one cable length ABOVE the payload reference (``pref + l e3``) so the cable
    re-tautens cleanly for the catch. ``f_dyn`` is the slack-mode dynamics.
    """
    g = gains
    x = ca.SX.sym("x", 16); u = ca.SX.sym("u", 4)
    pr = ca.SX.sym("pr", 3); vr = ca.SX.sym("vr", 3); ar = ca.SX.sym("ar", 3)
    eP = x[0:3] - (pr + ca.DM([0, 0, l]))
    eV = x[3:6] - vr
    tilt = 2 * (x[7]**2 + x[8]**2) / ca.dot(x[6:10], x[6:10])
    V = (0.5 * kq * ca.dot(eP, eP) + 0.5 * mvq * ca.dot(eV, eV)
         + cq * ca.dot(eP, eV) + g.kth * tilt)
    Vdot = (ca.jtimes(V, x, f_dyn(x, u))
            - ca.dot(kq * eP + cq * eV, vr)
            - ca.dot(mvq * eV + cq * eP, ar))
    return ca.Function("clf3d_qa", [x, u, pr, vr, ar], [V, Vdot])


def V_composite_ca(x, sp, l=0.5, gains: ESCLFGains = ESCLFGains(),
                   kq=6.0, mvq=1.0, cq=0.8):
    """CasADi (Vqa, Vpay): quad+attitude CLF and payload CLF, for the s-gated hybrid
    ES-CLF ``V = Vqa + s*Vpay`` of the hybrid-aware NMPC. ``x`` is the 10-state vector,
    ``sp`` the 2D payload setpoint (the quad regulates to ``sp + [0, l]``)."""
    import casadi as ca
    g = gains
    e_pL = x[6:8] - sp
    e_vL = x[8:10]
    Vpay = 0.5 * g.kp * ca.dot(e_pL, e_pL) + 0.5 * g.mv * ca.dot(e_vL, e_vL) + g.c1 * ca.dot(e_pL, e_vL)
    e_pQ = x[0:2] - (sp + ca.vertcat(0, l))
    e_vQ = x[2:4]
    Vqa = (0.5 * kq * ca.dot(e_pQ, e_pQ) + 0.5 * mvq * ca.dot(e_vQ, e_vQ) + cq * ca.dot(e_pQ, e_vQ)
           + 0.5 * g.kth * x[4]**2 + 0.5 * g.mom * x[5]**2 + g.c2 * x[4] * x[5])
    return Vqa, Vpay


def V_composite_np(y, sp, s, l=0.5, gains: ESCLFGains = ESCLFGains(),
                   kq=6.0, mvq=1.0, cq=0.8):
    """NumPy composite CLF with the paper's s-gating ``V = V_quad+att + s V_payload``
    (for logging across the hybrid switch, M9b). Returns ``(V, V_quad_att, V_payload)``."""
    g = gains
    e_pL = y[6:8] - sp
    e_vL = y[8:10]
    Vpay = 0.5 * g.kp * e_pL @ e_pL + 0.5 * g.mv * e_vL @ e_vL + g.c1 * e_pL @ e_vL
    e_pQ = y[0:2] - (sp + np.array([0, l]))
    e_vQ = y[2:4]
    Vqa = (0.5 * kq * e_pQ @ e_pQ + 0.5 * mvq * e_vQ @ e_vQ + cq * e_pQ @ e_vQ
           + 0.5 * g.kth * y[4]**2 + 0.5 * g.mom * y[5]**2 + g.c2 * y[4] * y[5])
    return Vqa + s * Vpay, Vqa, Vpay
