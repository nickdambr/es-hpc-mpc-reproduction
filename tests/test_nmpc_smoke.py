"""Smoke test: the tracking NMPC builds and solves one step within input bounds."""
import numpy as np

from es_hpc_mpc import DEFAULT as P
from es_hpc_mpc.control.nmpc import build_taut_tracking_nmpc


def test_nmpc_one_solve():
    N = 8
    opti, X, U, x0p, Pref, Vref = build_taut_tracking_nmpc(P, N=N, dt=0.05, tau_max=2.0)
    x = np.array([0, 2.0, 0, 0, 0, 0, 0, 1.5, 0, 0], dtype=float)
    opti.set_value(x0p, x)
    opti.set_value(Pref, np.tile([[0.0], [1.5]], (1, N + 1)))
    opti.set_value(Vref, np.zeros((2, N + 1)))
    # warm-start with a feasible guess (avoids d = |pL-pQ| = 0 -> NaN at the all-zero default)
    opti.set_initial(X, np.tile(x.reshape(-1, 1), N + 1))
    opti.set_initial(U, np.tile([[P.f_hover], [0.0]], (1, N)))
    sol = opti.solve()
    u0 = sol.value(U)[:, 0]
    f_max = 2.0 * P.f_hover
    assert 0 - 1e-6 <= u0[0] <= f_max + 1e-6
    assert abs(u0[1]) <= 2.0 + 1e-6
