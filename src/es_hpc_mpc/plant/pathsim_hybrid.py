"""Hybrid taut/slack plant as a PathSim block diagram (Simulink-style engine).

One ``ODE`` block (the dynamics) + two ``ZeroCrossing`` events implementing the
taut/slack switch with the inelastic reset. The physics primitives are reused from
:mod:`es_hpc_mpc.dynamics.planar` so this matches the SciPy reference exactly.
Mirrors ``python_ref/plant_pathsim_2d.py``.

  ZeroCrossingDown on  fc(x)      : taut -> slack  (cable would push)
  ZeroCrossingUp   on  |pL-pQ|-l  : slack -> taut  (catch) -> reset map
"""
from __future__ import annotations

import numpy as np

from ..params import SystemParams, DEFAULT
from ..dynamics.planar import taut_rhs, slack_rhs, tension, reset

__all__ = ["run_pathsim", "run_scipy_reference"]


def run_pathsim(x0, s0, T, p: SystemParams = DEFAULT, ctrl=None, dtlog=0.002, dt=5e-4):
    """Simulate the hybrid plant with PathSim. ``ctrl = (f, tau)`` is a fixed
    open-loop input (defaults to hover). Returns ``(t, x, s)`` with ``x`` shape (n, 10).
    """
    from pathsim import Simulation
    from pathsim.blocks import ODE
    from pathsim.events import ZeroCrossingDown, ZeroCrossingUp

    if ctrl is None:
        ctrl = (p.f_hover, 0.0)
    f, tau = ctrl
    mode = [s0]

    def rhs(x, u, t):
        return taut_rhs(x, f, tau, p) if mode[0] == 1 else slack_rhs(x, f, tau, p)

    plant = ODE(rhs, np.array(x0, dtype=float))

    def evt_t2s(t):
        return tension(plant.engine.state, f, p)[0] if mode[0] == 1 else 1.0

    def act_t2s(t):
        mode[0] = 0

    def evt_s2t(t):
        x = plant.engine.state
        return (np.linalg.norm(x[6:8] - x[0:2]) - p.l) if mode[0] == 0 else -1.0

    def act_s2t(t):
        x = np.array(plant.engine.state, dtype=float).copy()
        plant.engine.state = reset(x, p)
        mode[0] = 1

    E1 = ZeroCrossingDown(func_evt=evt_t2s, func_act=act_t2s)
    E2 = ZeroCrossingUp(func_evt=evt_s2t, func_act=act_s2t)
    sim = Simulation([plant], [], events=[E1, E2], dt=dt, log=False)

    ts, xs, ss = [], [], []
    n = int(T / dtlog)
    for k in range(n):
        ts.append(k * dtlog)
        xs.append(np.array(plant.engine.state, dtype=float).copy())
        ss.append(mode[0])
        sim.run(dtlog)
    return np.array(ts), np.array(xs), np.array(ss)


def run_scipy_reference(x0, s0, T, p: SystemParams = DEFAULT, ctrl=None):
    """SciPy ``solve_ivp`` event-based reference simulation of the same plant, for
    validating the PathSim engine. Returns ``(t, x, s)`` with ``x`` shape (10, n)."""
    from scipy.integrate import solve_ivp

    if ctrl is None:
        ctrl = (p.f_hover, 0.0)
    f, tau = ctrl
    t0 = 0.0
    y = np.array(x0, dtype=float)
    s = s0
    ts, xs, ss = [], [], []
    while t0 < T - 1e-9:
        if s == 1:
            ev = lambda t, yy, *a: tension(yy, f, p)[0]
            ev.terminal = True; ev.direction = -1
            rhs = lambda t, yy: taut_rhs(yy, f, tau, p)
        else:
            ev = lambda t, yy, *a: np.linalg.norm(yy[6:8] - yy[0:2]) - p.l
            ev.terminal = True; ev.direction = 1
            rhs = lambda t, yy: slack_rhs(yy, f, tau, p)
        sol = solve_ivp(rhs, [t0, T], y, events=ev, max_step=2e-3, rtol=1e-9, atol=1e-10)
        ts.append(sol.t); xs.append(sol.y); ss.append(np.full(sol.t.shape, s))
        if sol.status == 1 and sol.t_events[0].size > 0:
            y = sol.y[:, -1].copy(); t0 = sol.t[-1]
            if s == 0:
                y = reset(y, p); s = 1
            else:
                s = 0
        else:
            break
    return np.concatenate(ts), np.concatenate(xs, axis=1), np.concatenate(ss)
