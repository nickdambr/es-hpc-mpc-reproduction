"""Payload-bearing EKF (M7): estimate cable angle state [phi, phidot] from a noisy
camera bearing. Process model is a simple pendulum (no wind); a measurement exists
only while the payload is inside the FoV. Mirrors ``python_ref/m7_estimation_2d.py``.
"""
from __future__ import annotations

import numpy as np

from ..params import G

__all__ = ["PayloadBearingEKF"]


class PayloadBearingEKF:
    """Extended Kalman filter for the cable angle of a suspended payload.

    State ``x = [phi, phidot]``; pendulum process ``phidot' = -(g/l) sin(phi)``;
    scalar bearing measurement ``z = phi`` (radians) available only in view.
    """

    def __init__(self, l=0.5, g=G, Q=None, R_meas=np.deg2rad(2.0) ** 2,
                 x0=(0.0, 0.0), P0=None):
        self.l = l
        self.g = g
        self.Q = np.diag([1e-6, 0.25]) if Q is None else np.asarray(Q)
        self.R = R_meas
        self.x = np.array(x0, dtype=float)
        self.P = np.diag([0.5, 2.0]) if P0 is None else np.asarray(P0)

    def _f(self, x):
        return np.array([x[1], -(self.g / self.l) * np.sin(x[0])])

    def _F(self, x):
        return np.array([[0.0, 1.0], [-(self.g / self.l) * np.cos(x[0]), 0.0]])

    def predict(self, dt):
        """Propagate the state and covariance by ``dt`` (Euler, as in M7)."""
        F = np.eye(2) + self._F(self.x) * dt
        self.x = self.x + self._f(self.x) * dt
        self.P = F @ self.P @ F.T + self.Q * dt
        return self.x

    def update(self, z):
        """Correct with a bearing measurement ``z`` [rad]."""
        H = np.array([[1.0, 0.0]])
        S = H @ self.P @ H.T + self.R
        K = (self.P @ H.T / S).flatten()
        self.x = self.x + K * (z - self.x[0])
        self.P = (np.eye(2) - np.outer(K, H)) @ self.P
        return self.x

    @property
    def std(self):
        """Current 1-sigma standard deviations of the state estimate."""
        return np.sqrt(np.diag(self.P))
