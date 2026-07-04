"""Camera perception model: bearing / pinhole projection and the FoV barrier ``h``.

No images are rendered — the payload is a point, projected geometrically. Two models,
matching the reference scripts:

- **2D cone** (``python_ref/m5_cbf_2d.py``, ``m6``, ``m9``): camera optical axis is
  body-down ``[sin th, -cos th]``; ``h = n . camaxis - cos(fov) >= 0`` keeps the
  bearing within the half-angle ``fov``.
- **3D ellipse** (``python_ref/m9_yawtrick_guided_3d.py``): pinhole projection of the
  payload into normalised image coords ``(u, v)`` (optical axis body ``-z``);
  ``h = 1 - (u/tu)^2 - (v/tv)^2 >= 0`` with ``tu = tan(fov_wide) > tv = tan(fov_narrow)``.
"""
from __future__ import annotations

import numpy as np
import casadi as ca

from ..geometry import R_of, R_of_ca

__all__ = [
    "cam_axis_2d", "h_fov_2d", "h_fov_2d_ca", "bearing_deg_2d",
    "image_point_3d", "h_fov_ellipse_3d", "h_fov_ellipse_3d_ca",
]


# ------------------------------- 2D cone -------------------------------
def cam_axis_2d(th):
    """Camera optical axis (body-down) for pitch ``th`` (NumPy)."""
    return np.array([np.sin(th), -np.cos(th)])


def bearing_deg_2d(x):
    """Bearing angle [deg] between the 2D camera axis and the payload."""
    r = x[6:8] - x[0:2]
    n = r / np.linalg.norm(r)
    cam = cam_axis_2d(x[4])
    return np.rad2deg(np.arccos(np.clip(n @ cam, -1, 1)))


def h_fov_2d(x, cfov):
    """FoV barrier ``h = n . camaxis - cos(fov)`` (NumPy). ``cfov = cos(fov)``."""
    r = x[6:8] - x[0:2]
    n = r / np.linalg.norm(r)
    return float(n @ cam_axis_2d(x[4]) - cfov)


def h_fov_2d_ca(x, cfov):
    """CasADi expression of the 2D FoV barrier ``h(x)``. ``cfov = cos(fov)``."""
    pQ = x[0:2]; th = x[4]; pL = x[6:8]
    r = pL - pQ
    d = ca.sqrt(r[0]**2 + r[1]**2)
    n = r / d
    camaxis = ca.vertcat(ca.sin(th), -ca.cos(th))
    return ca.dot(n, camaxis) - cfov


# ------------------------------ 3D ellipse ------------------------------
def image_point_3d(x):
    """Normalised image coordinates (u, v) of the payload (NumPy). Optical axis is
    body ``-z``; returns the pinhole projection ``(b0/-b2, b1/-b2)``."""
    r = x[10:13] - x[0:3]
    n = r / np.linalg.norm(r)
    b = R_of(x[6:10]).T @ n
    bz = -b[2]
    bz = bz if abs(bz) > 1e-3 else 1e-3
    return np.array([b[0] / bz, b[1] / bz])


def h_fov_ellipse_3d(x, tu, tv):
    """3D elliptical FoV barrier ``h = 1 - (u/tu)^2 - (v/tv)^2`` (NumPy)."""
    u, v = image_point_3d(x)
    return float(1 - (u / tu)**2 - (v / tv)**2)


def h_fov_ellipse_3d_ca(x, tu, tv):
    """CasADi expression of the 3D elliptical FoV barrier ``h(x)``."""
    pQ = x[0:3]; q = x[6:10]; pL = x[10:13]
    r = pL - pQ
    n = r / ca.norm_2(r)
    b = R_of_ca(q).T @ n
    u = b[0] / (-b[2])
    v = b[1] / (-b[2])
    return 1 - (u / tu)**2 - (v / tv)**2
