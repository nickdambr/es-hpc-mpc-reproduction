"""Payload reference trajectories and the differential-flatness feasibility map.

The 2D quad + cable-suspended load is differentially flat with the payload position
as flat output. ``lissajou_*`` give the analytic figure-8 used by the tracking
experiments (amplitudes/frequency are parameters because each experiment uses its
own); ``quintic``/``line``/``aggressive`` and ``feasibility`` reproduce
``python_ref/m2_trajectories_2d.py``.
"""
from __future__ import annotations

import numpy as np

from .params import G

__all__ = [
    "lissajou_pos", "lissajou_vel", "lissajou_acc",
    "lissajou3d_pos", "lissajou3d_vel",
    "quintic", "line", "aggressive", "feasibility",
]


# ------------------------------ Lissajou (2D) ------------------------------
def lissajou_pos(t, Ax=1.0, Az=0.5, w=1.6, z0=1.5):
    """Payload figure-8 position [x, z] at time ``t``."""
    return np.array([Ax * np.sin(w * t), z0 + Az * np.sin(2 * w * t)])


def lissajou_vel(t, Ax=1.0, Az=0.5, w=1.6, z0=1.5):
    """Analytic payload velocity of the Lissajou reference."""
    return np.array([Ax * w * np.cos(w * t), Az * 2 * w * np.cos(2 * w * t)])


def lissajou_acc(t, Ax=1.0, Az=0.5, w=1.6, z0=1.5):
    """Analytic payload acceleration of the Lissajou reference."""
    return np.array([-Ax * w**2 * np.sin(w * t), -Az * 4 * w**2 * np.sin(2 * w * t)])


# ------------------------------ Lissajou (3D) ------------------------------
def lissajou3d_pos(t, Ax=0.9, Ay=0.6, w=1.3, z0=1.5):
    """Horizontal figure-8 payload position [x, y, z] at height ``z0`` (3D)."""
    return np.array([Ax * np.sin(w * t), Ay * np.sin(2 * w * t), z0])


def lissajou3d_vel(t, Ax=0.9, Ay=0.6, w=1.3, z0=1.5):
    """Analytic payload velocity of the 3D Lissajou reference."""
    return np.array([Ax * w * np.cos(w * t), Ay * 2 * w * np.cos(2 * w * t), 0.0])


# ------------------------------ Point-to-point ------------------------------
def quintic(t, p0, p1, T):
    """Minimum-jerk quintic from ``p0`` to ``p1`` over ``[0, T]`` (vectorised in t)."""
    p0 = np.array(p0)[:, None]
    p1 = np.array(p1)[:, None]
    tau = np.clip(t / T, 0, 1)
    s = 10 * tau**3 - 15 * tau**4 + 6 * tau**5
    return p0 + (p1 - p0) * s[None, :]


def line(t):
    """Lateral line reference (1.5 m sweep over 3 s) — M2."""
    return quintic(t, [-0.75, 1.5], [0.75, 1.5], T=3.0)


def aggressive(t):
    """Aggressive dash (1.5 m in 0.5 s) — M2, deliberately infeasible."""
    return quintic(t, [0.0, 1.5], [1.5, 1.5], T=0.5)


# ----------------------- Flatness feasibility map (2D) -----------------------
def feasibility(pL, t, mQ=0.8, mL=0.1, l=0.5, f_max=None, th_max=np.deg2rad(45), g=G):
    """Differential-flatness feasibility of a payload path ``pL`` (shape (2, n)).

    Returns a dict with the required quad pose/thrust/tilt and a boolean ``feasible``
    mask (``f <= f_max`` and ``|theta| <= th_max``). Mirrors
    ``python_ref/m2_trajectories_2d.py``.
    """
    if f_max is None:
        f_max = 2.0 * (mQ + mL) * g

    def d_dt(arr):
        return np.gradient(arr, t, axis=1)

    ge = np.array([0.0, g])[:, None]
    aL = d_dt(d_dt(pL))
    a_tot = aL + ge
    nrm = np.linalg.norm(a_tot, axis=0)
    fc = mL * nrm
    u = a_tot / nrm
    pQ = pL + l * u
    xi = -u
    aQ = d_dt(d_dt(pQ))
    Tvec = mQ * (aQ + ge) - fc * xi
    f = np.linalg.norm(Tvec, axis=0)
    theta = np.arctan2(-Tvec[0], Tvec[1])
    feasible = (f <= f_max) & (np.abs(theta) <= th_max)
    return dict(pQ=pQ, fc=fc, f=f, theta=theta, feasible=feasible)
