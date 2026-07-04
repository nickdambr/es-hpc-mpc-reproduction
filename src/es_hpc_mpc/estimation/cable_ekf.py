"""Cable-direction EKF — the paper's payload estimator (eq. 32-34).

State ``x = [xi(3), xid(3)]``: unit vector from quad to payload in the world frame
and its rate. Process model = the taut cable dynamics, paper eq. (33) (equivalently
the tangential projection of the relative dynamics of the 19-state plant — the
tension term is radial and folds into the centripetal term):

  xidd = xi x (xi x R(q) e3 f/(mQ l)) - ||xid||^2 xi
       = -(I - xi xi^T) R(q) e3 f/(mQ l) - ||xid||^2 xi

driven by the commanded thrust ``f`` (controller) and the estimated attitude ``q``
(VIO), per the paper. Measurement model = paper eq. (34), payload position (and
optionally velocity, numerically differenced upstream) in the quad frame:

  y = [ R(q)^T l xi ;  l (R(q)^T xid - w_m x R(q)^T xi) ]

which is LINEAR in ``[xi, xid]`` given ``(q, w_m)`` -> exact KF update. After every
predict/update the S^2 manifold invariants are restored: ``xi`` renormalised,
``xid`` projected onto the tangent plane. The process model is taut-only; in slack
the caller gates the filter (inflate + re-init at slack->taut), mirroring the
mode-scheduled NMPC.
"""
from __future__ import annotations

import numpy as np

from ..params import SystemParams, DEFAULT
from ..geometry import R_of
from .vio_ekf import skew

__all__ = ["CableDirEKF"]

_E3 = np.array([0.0, 0.0, 1.0])


class CableDirEKF:
    """EKF on the cable direction ``[xi, xid]`` (paper eq. 32-34)."""

    def __init__(self, p: SystemParams = DEFAULT, xi0=None, xid0=None,
                 P0_diag=None, Q_diag=None, sig_p=None, sig_v=0.2):
        self.p = p
        self.xi = -_E3.copy() if xi0 is None else np.asarray(xi0, float) / np.linalg.norm(xi0)
        self.xid = np.zeros(3) if xid0 is None else np.asarray(xid0, float)
        self.P = np.diag([1e-3] * 3 + [1e-2] * 3 if P0_diag is None
                         else np.asarray(P0_diag, float))
        self.Q = np.diag([1e-5] * 3 + [0.2] * 3 if Q_diag is None
                         else np.asarray(Q_diag, float))
        self.sig_p = 0.01 * p.l if sig_p is None else sig_p   # [m] on x_L^Q
        self.sig_v = sig_v                                    # [m/s] on xd_L^Q
        self._renorm()

    def _renorm(self):
        self.xi = self.xi / np.linalg.norm(self.xi)
        self.xid = self.xid - (self.xi @ self.xid) * self.xi

    # ------------------------------ prediction ------------------------------
    def predict(self, f, q_hat, dt):
        """Propagate by ``dt`` with commanded thrust ``f`` and attitude ``q_hat``
        (Euler at the 200 Hz tick, as the other repo EKFs)."""
        b = (f / (self.p.mQ * self.p.l)) * (R_of(q_hat) @ _E3)
        xi, xid = self.xi, self.xid
        xidd = np.cross(xi, np.cross(xi, b)) - (xid @ xid) * xi

        # Jacobian of xidd = xi (xi.b) - b - ||xid||^2 xi
        dxidd_dxi = np.outer(xi, b) + (xi @ b - xid @ xid) * np.eye(3)
        dxidd_dxid = -2.0 * np.outer(xi, xid)
        F = np.eye(6)
        F[0:3, 3:6] = np.eye(3) * dt
        F[3:6, 0:3] = dxidd_dxi * dt
        F[3:6, 3:6] += dxidd_dxid * dt

        self.xi = xi + xid * dt
        self.xid = xid + xidd * dt
        self.P = F @ self.P @ F.T + self.Q * dt
        self._renorm()

    # ------------------------------- update --------------------------------
    def update(self, y, q_hat, w_m=None):
        """Correct with ``y = x_L^Q`` (len 3) or ``y = [x_L^Q, xd_L^Q]`` (len 6,
        needs the measured body rate ``w_m`` for the velocity rows of eq. 34)."""
        y = np.asarray(y, float)
        Rt = R_of(q_hat).T                    # world -> body
        l = self.p.l
        if y.size == 3:
            H = np.zeros((3, 6)); H[:, 0:3] = l * Rt
            Rm = np.eye(3) * self.sig_p ** 2
        else:
            H = np.zeros((6, 6))
            H[0:3, 0:3] = l * Rt
            H[3:6, 0:3] = -l * skew(w_m) @ Rt
            H[3:6, 3:6] = l * Rt
            Rm = np.diag([self.sig_p ** 2] * 3 + [self.sig_v ** 2] * 3)
        x = np.concatenate([self.xi, self.xid])
        S = H @ self.P @ H.T + Rm
        Kg = self.P @ H.T @ np.linalg.inv(S)
        x = x + Kg @ (y - H @ x)
        I_KH = np.eye(6) - Kg @ H
        self.P = I_KH @ self.P @ I_KH.T + Kg @ Rm @ Kg.T
        self.xi, self.xid = x[0:3], x[3:6]
        self._renorm()

    # ----------------------------- mode gating ------------------------------
    def inflate(self, factor=4.0):
        """Covariance inflation while slack (process model invalid)."""
        self.P = self.P * factor

    def reinit(self, xi, xid, P0_diag=(1e-2,) * 3 + (5e-2,) * 3):
        """Re-initialise at slack->taut from an external (e.g. CV-KF) estimate."""
        self.xi = np.asarray(xi, float)
        self.xid = np.asarray(xid, float)
        self.P = np.diag(np.asarray(P0_diag, float))
        self._renorm()

    # ------------------------------- output --------------------------------
    def payload_state(self, pQ, vQ):
        """Taut payload state via eq. (4): ``x_L = x_Q + l xi``, ``xd_L = xd_Q + l xid``."""
        return pQ + self.p.l * self.xi, vQ + self.p.l * self.xid

    @property
    def state(self):
        return self.xi.copy(), self.xid.copy()
