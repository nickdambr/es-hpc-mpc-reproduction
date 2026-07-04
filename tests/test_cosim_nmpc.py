"""Smoke tests for the co-sim NMPC builders (sim/nmpc_ipopt.py): the taut NMPC with
the ES-CLF (+ soft CBF) and the slack-mode NMPC each build and solve one step from a
hover-consistent state, with the input in bounds and the CLF slack ~inactive."""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "sim"))

from es_hpc_mpc import DEFAULT as P
from nmpc_ipopt import build_nmpc, build_nmpc_slack


def _hover_state(pL=np.array([0.0, 0.0, 1.0])):
    pQ = pL + np.array([0, 0, P.l])
    return np.concatenate([pQ, np.zeros(3), [1, 0, 0, 0], pL, np.zeros(3)])


def _refs(nmpc, pL):
    N = nmpc["N"]
    return (np.tile(pL.reshape(-1, 1), N + 1), np.zeros((3, N + 1)), np.zeros((3, N)))


def _solve(nmpc, x):
    o = nmpc["opti"]
    PRv, VRv, ARv = _refs(nmpc, x[10:13])
    o.set_value(nmpc["x0p"], x); o.set_value(nmpc["PR"], PRv)
    o.set_value(nmpc["VR"], VRv); o.set_value(nmpc["AR"], ARv)
    o.set_initial(nmpc["X"], np.tile(x.reshape(-1, 1), nmpc["N"] + 1))
    o.set_initial(nmpc["U"], np.tile([P.f_hover, 0, 0, 0], (nmpc["N"], 1)).T)
    return o.solve()


def test_taut_clf_cbf_one_solve():
    nmpc = build_nmpc(use_cbf=True, use_clf=True)
    x = _hover_state()
    s = _solve(nmpc, x)
    u0 = s.value(nmpc["U"])[:, 0]
    assert 0 <= u0[0] <= 2 * P.f_hover + 1e-6
    assert np.all(np.abs(u0[1:]) <= 3.0 + 1e-6)
    assert float(np.max(s.value(nmpc["D"]))) < 1e-3   # CLF slack inactive at hover
    assert float(np.max(s.value(nmpc["S"]))) < 1e-3   # CBF slack inactive (h ~ 1)


def test_slack_mode_one_solve():
    nmpc = build_nmpc_slack(use_clf=True)
    x = _hover_state()
    x[10:13] = x[0:3] - np.array([0, 0, 0.6 * P.l])   # slack: payload above the taut sphere
    x[13:16] = [0.1, 0.0, 0.4]                        # ballistic, rising
    s = _solve(nmpc, x)
    u0 = s.value(nmpc["U"])[:, 0]
    assert 0 <= u0[0] <= 2 * P.f_hover + 1e-6
    assert np.all(np.abs(u0[1:]) <= 3.0 + 1e-6)
