"""Quaternion / rotation utilities, in both NumPy and CasADi flavours.

Lifted verbatim from the reference scripts so the package is numerically identical:
NumPy versions from ``python_ref/m1_dynamics_3d.py`` and the CasADi versions from
``python_ref/m3_nmpc_3d.py``. Quaternions are ``[w, x, y, z]`` (Hamilton convention).
"""
from __future__ import annotations

import numpy as np
import casadi as ca

__all__ = ["qmul", "R_of", "yaw_of", "qmul_ca", "R_of_ca", "yaw_of_ca"]


# --------------------------- NumPy ---------------------------
def qmul(a, b):
    """Hamilton quaternion product a (x) b, quaternions as [w,x,y,z]."""
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array([
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ])


def R_of(q):
    """Rotation matrix (body->world) of a (normalised) quaternion [w,x,y,z]."""
    w, x, y, z = np.asarray(q) / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def yaw_of(q):
    """Yaw angle [rad] from quaternion [w,x,y,z]."""
    w, x, y, z = q
    return np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


# --------------------------- CasADi ---------------------------
def qmul_ca(a, b):
    """CasADi Hamilton quaternion product."""
    return ca.vertcat(
        a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
        a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
        a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
        a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
    )


def R_of_ca(q):
    """CasADi rotation matrix (body->world) of a quaternion [w,x,y,z]."""
    q = q / ca.norm_2(q)
    w, x, y, z = q[0], q[1], q[2], q[3]
    return ca.vertcat(
        ca.horzcat(1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
        ca.horzcat(2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
        ca.horzcat(2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)),
    )


def yaw_of_ca(q):
    """CasADi yaw angle [rad] from quaternion [w,x,y,z]."""
    return ca.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))
