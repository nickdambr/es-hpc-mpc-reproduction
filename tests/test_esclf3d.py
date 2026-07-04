"""3D ES-CLF (V_expr_3d / clf_terms_3d): value identities + finite-diff derivative."""
import numpy as np
import casadi as ca
import pytest

from es_hpc_mpc import DEFAULT as P
from es_hpc_mpc.control.esclf import ESCLFGains, V_expr_3d, clf_terms_3d
from es_hpc_mpc.dynamics.spatial import dynamics_omega
from es_hpc_mpc.integrators import rk4_io

G = ESCLFGains()


def _V(x, pr, vr):
    return float(ca.evalf(V_expr_3d(ca.DM(x), ca.DM(pr), ca.DM(vr))))


def _state(pQ, vQ, q, pL, vL):
    return np.concatenate([pQ, vQ, q, pL, vL])


def test_zero_at_equilibrium():
    pL = np.array([0.3, -0.2, 1.0])
    x = _state(pL + P.l * np.array([0, 0, 1]), np.zeros(3), [1, 0, 0, 0], pL, np.zeros(3))
    assert _V(x, pL, np.zeros(3)) == pytest.approx(0.0, abs=1e-12)


def test_positive_definite_blocks_and_samples():
    # 2x2 payload block PD (c1^2 < kp mv) and positive on random nonzero errors
    assert G.c1 ** 2 < G.kp * G.mv
    rng = np.random.default_rng(0)
    for _ in range(50):
        eP, eV = rng.normal(size=3), rng.normal(size=3)
        q = rng.normal(size=4); q /= np.linalg.norm(q)
        if np.linalg.norm(eP) + np.linalg.norm(eV) < 1e-9:
            continue
        pr, vr = rng.normal(size=3), rng.normal(size=3)
        x = _state(pr + 1.0, vr, q, pr + eP, vr + eV)
        assert _V(x, pr, vr) > 0


def test_tilt_term_is_one_minus_cos():
    # zero payload error, quad rolled by a: V = kth (1 - cos a), for ANY |q|
    pr = np.array([0.0, 0.0, 1.0])
    for a in (0.1, 0.7, 1.4):
        q = np.array([np.cos(a / 2), np.sin(a / 2), 0, 0]) * 2.7   # non-unit on purpose
        x = _state(pr + np.array([0, 0, P.l]), np.zeros(3), q, pr, np.zeros(3))
        assert _V(x, pr, np.zeros(3)) == pytest.approx(G.kth * (1 - np.cos(a)), rel=1e-10)


def test_vdot_matches_finite_difference():
    # Vdot along the taut dynamics with a MOVING quadratic reference, vs central diff
    f_dyn = dynamics_omega(P)
    clf = clf_terms_3d(f_dyn)
    rng = np.random.default_rng(3)
    p0, v0, a0 = rng.normal(size=3), 0.5 * rng.normal(size=3), 0.3 * rng.normal(size=3)

    def ref(t):
        return p0 + v0 * t + 0.5 * a0 * t**2, v0 + a0 * t, a0

    pQ = np.array([0.1, -0.2, 1.6]); vQ = np.array([0.4, 0.1, -0.2])
    q = np.array([np.cos(0.1), 0.05, -0.08, np.sin(0.1)]); q /= np.linalg.norm(q)
    n = np.array([0.25, -0.1, -0.96]); n /= np.linalg.norm(n)
    x = _state(pQ, vQ, q, pQ + P.l * n, vQ + np.array([0.3, -0.2, 0.05]))
    u = np.array([1.1 * P.f_hover, 0.2, -0.3, 0.1])

    h = 1e-5
    xp = np.array(rk4_io(f_dyn, ca.DM(x), ca.DM(u), h)).flatten()
    xm = np.array(rk4_io(f_dyn, ca.DM(x), ca.DM(u), -h)).flatten()
    Vp = _V(xp, *ref(h)[:2]); Vm = _V(xm, *ref(-h)[:2])
    fd = (Vp - Vm) / (2 * h)
    pr, vr, ar = ref(0.0)
    Vd = float(clf(ca.DM(x), ca.DM(u), ca.DM(pr), ca.DM(vr), ca.DM(ar))[1])
    assert Vd == pytest.approx(fd, rel=2e-5, abs=1e-7)
