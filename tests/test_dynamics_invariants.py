"""Physical invariants of the hybrid dynamics: the rigid cable constraint holds to
machine precision, energy is (near) conserved, and CasADi matches NumPy."""
import numpy as np
import casadi as ca

from es_hpc_mpc import DEFAULT as P
from es_hpc_mpc.dynamics import planar, spatial


def test_planar_taut_constraint_and_energy():
    phi0 = np.deg2rad(25); pQ0 = np.array([0., 1.5])
    pL0 = pQ0 + P.l * np.array([np.sin(phi0), -np.cos(phi0)])
    y0 = np.array([*pQ0, 0, 0, 0., 0., *pL0, 0, 0])
    ctrl = lambda t, y: (P.f_hover, 0.0)
    t, y, s = planar.simulate_hybrid_ivp(y0, ctrl, 1, 1.0, P)
    d = np.linalg.norm(y[6:8] - y[0:2], axis=0)
    assert np.abs(d - P.l).max() < 1e-9
    E = np.array([planar.energy(y[:, i], P) for i in range(y.shape[1])])
    assert (E.max() - E.min()) / abs(E.mean()) < 1e-2


def test_planar_casadi_numpy_parity():
    f_dyn = planar.taut_dynamics(P)
    x = np.array([0.1, 1.5, 0.2, -0.1, 0.05, 0.3, 0.1, 1.0, 0.2, -0.1])
    u = np.array([9.0, 0.2])
    xd_ca = np.array(f_dyn(x, u)).flatten()
    xd_np = planar.taut_rhs(x, u[0], u[1], P)
    assert np.allclose(xd_ca, xd_np, atol=1e-12)


def test_planar_slack_casadi_numpy_parity():
    f_slack = planar.slack_dynamics(P)
    x = np.array([0.1, 1.5, 0.2, -0.1, 0.05, 0.3, 0.1, 1.0, 0.2, -0.1])
    u = np.array([9.0, 0.2])
    xd_ca = np.array(f_slack(x, u)).flatten()
    xd_np = planar.slack_rhs(x, u[0], u[1], P)
    assert np.allclose(xd_ca, xd_np, atol=1e-12)


def test_spatial_taut_constraint():
    q0 = np.array([1.0, 0, 0, 0])
    phi = np.deg2rad(25); pQ0 = np.array([0, 0, 1.5]); n0 = np.array([np.sin(phi), 0, -np.cos(phi)])
    pL0 = pQ0 + P.l * n0
    y = np.concatenate([pQ0, [0, 0, 0], q0, [0, 0, 0], pL0, [0, 0.9, 0]])
    s = 1; dmax = 0.0
    for _ in range(1000):
        d = np.linalg.norm(y[13:16] - y[0:3]); dmax = max(dmax, abs(d - P.l))
        y, s = spatial.step(y, P.f_hover, np.zeros(3), s, 0.001, P)
    assert dmax < 1e-9
