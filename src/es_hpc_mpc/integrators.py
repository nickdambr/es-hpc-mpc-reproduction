"""Fixed-step RK4 integrators (the identical 4-stage form used across the scripts).

``rk4`` works for a plain ``f(x)`` right-hand side (close over inputs/params), which
covers both the NumPy and CasADi reference usages. ``rk4_io`` is the CasADi
convenience form ``F(x, u)`` used by the NMPC shooting constraints.
"""
from __future__ import annotations

__all__ = ["rk4", "rk4_io"]


def rk4(f, x, dt):
    """One RK4 step of ``xdot = f(x)``."""
    k1 = f(x)
    k2 = f(x + dt / 2 * k1)
    k3 = f(x + dt / 2 * k2)
    k4 = f(x + dt * k3)
    return x + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)


def rk4_io(F, x, u, dt):
    """One RK4 step of ``xdot = F(x, u)`` (constant ``u`` over the step)."""
    k1 = F(x, u)
    k2 = F(x + dt / 2 * k1, u)
    k3 = F(x + dt / 2 * k2, u)
    k4 = F(x + dt * k3, u)
    return x + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
