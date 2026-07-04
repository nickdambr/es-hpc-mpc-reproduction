"""Quadrotor state UKF — the paper's quad estimator (Section V.1): an unscented
Kalman filter that integrates VIO odometry with IMU accelerometer/gyroscope data,
providing state prediction updates between (and beyond) the ~30 Hz VIO frames.

  nominal state x = [p(3), v(3), q(4, body->world), b_a(3), b_g(3)]   (16)
  error state  dx = [dp, dv, dtheta, db_a, db_g]                      (15)

Prediction (200 Hz IMU): 2n+1 = 31 sigma points drawn on the error state, injected
into the nominal (quaternion via the exponential of the local angle error), each
propagated through the same strap-down model as the M13 ESKF
(``vio_ekf.VIOErrorStateEKF.predict``); the mean quaternion is recovered by
averaging the rotation-vector errors about the propagated central point. Additive
IMU process noise as per-step impulse variances.

Update (~30 Hz): the ALIGNED OpenVINS odometry as a direct measurement
``z = [p_W, v_W, q]``. The measurement is the identity on the error state, so the
sigma-point transform reduces exactly to the linear KF correction (the
unscentedness lives in the nonlinear propagation); innovation attitude as the
rotation vector of ``q_hat^-1 (x) q_meas``. Treating the VIO output as a white
measurement is what the paper's UKF does (paper Section V.1) — documented caveat:
it is filter output with time-correlated noise.
"""
from __future__ import annotations

import numpy as np

from ..params import G
from ..geometry import qmul
from ..sensors.imu import IMUParams, ADIS16448

__all__ = ["QuadStateUKF"]

_E3 = np.array([0.0, 0.0, 1.0])
_N = 15


def _qinv(q):
    return np.array([q[0], -q[1], -q[2], -q[3]])


def _q_of_rotvec(th):
    a = np.linalg.norm(th)
    if a < 1e-12:
        return np.array([1.0, *(0.5 * th)]) / np.linalg.norm([1.0, *(0.5 * th)])
    return np.concatenate([[np.cos(a / 2)], np.sin(a / 2) * th / a])


def _rotvec_of_q(q):
    if q[0] < 0:                              # short rotation (double cover)
        q = -q
    s = np.linalg.norm(q[1:4])
    if s < 1e-12:
        return 2.0 * q[1:4]
    return 2.0 * np.arctan2(s, q[0]) * q[1:4] / s


# --- vectorised quaternion helpers over sigma-point columns (4, m) ---
def _qmul_cols(a, b):
    aw, av = a[0], a[1:4]; bw, bv = b[0], b[1:4]
    w = aw * bw - np.einsum("im,im->m", av, bv)
    v = aw * bv + bw * av + np.cross(av.T, bv.T).T
    return np.vstack([w, v])


def _q_of_rotvec_cols(th):
    a = np.linalg.norm(th, axis=0)
    half = 0.5 * a
    k = np.where(a < 1e-12, 0.5, np.sin(half) / np.where(a < 1e-12, 1.0, a))
    q = np.vstack([np.cos(half), k * th])
    return q / np.linalg.norm(q, axis=0)


def _rotvec_of_q_cols(q):
    q = q * np.where(q[0] < 0, -1.0, 1.0)[None, :]
    s = np.linalg.norm(q[1:4], axis=0)
    ang = 2.0 * np.arctan2(s, q[0])
    k = np.where(s < 1e-12, 2.0, ang / np.where(s < 1e-12, 1.0, s))
    return k * q[1:4]


def _rot_apply_cols(q, u):
    """Rotate column vectors ``u`` (3, m) by quaternions ``q`` (4, m)."""
    qv = q[1:4]
    t = 2.0 * np.cross(qv.T, u.T).T
    return u + q[0] * t + np.cross(qv.T, t.T).T


class QuadStateUKF:
    """UKF fusing IMU strap-down propagation with VIO odometry measurements."""

    def __init__(self, imu: IMUParams = ADIS16448, g=G, p0=None, v0=None, q0=None,
                 P0_diag=None, alpha=0.5, beta=2.0, kappa=0.0,
                 sig_zp=0.02, sig_zv=0.05, sig_zth=np.deg2rad(1.0)):
        self.imu = imu
        self.g = g
        self.p = np.zeros(3) if p0 is None else np.array(p0, float)
        self.v = np.zeros(3) if v0 is None else np.array(v0, float)
        self.q = np.array([1.0, 0, 0, 0]) if q0 is None else np.array(q0, float)
        self.b_a = np.zeros(3)
        self.b_g = np.zeros(3)
        if P0_diag is None:
            P0_diag = [1e-4] * 3 + [1e-3] * 3 + [1e-4] * 3 + [1e-4] * 3 + [1e-6] * 3
        self.P = np.diag(np.asarray(P0_diag, float))
        # odometry measurement noise (position, world velocity, attitude angle)
        self.Rz = np.diag([sig_zp ** 2] * 3 + [sig_zv ** 2] * 3 + [sig_zth ** 2] * 3)
        lam = alpha ** 2 * (_N + kappa) - _N
        self._gamma = np.sqrt(_N + lam)
        self.wm = np.full(2 * _N + 1, 0.5 / (_N + lam)); self.wm[0] = lam / (_N + lam)
        self.wc = self.wm.copy(); self.wc[0] += 1.0 - alpha ** 2 + beta

    # ------------------------------ prediction ------------------------------
    def predict(self, a_m, w_m, dt):
        """Sigma-point propagation of the strap-down model by one IMU step."""
        # sigma points on the error state: 0, +gamma*L_i, -gamma*L_i
        L = np.linalg.cholesky(self.P + 1e-15 * np.eye(_N))
        dX = np.hstack([np.zeros((_N, 1)), self._gamma * L, -self._gamma * L])  # (15, 31)
        m = dX.shape[1]

        # inject into the nominal and propagate (vectorised over sigma points)
        Ps = self.p[:, None] + dX[0:3]
        Vs = self.v[:, None] + dX[3:6]
        Ba = self.b_a[:, None] + dX[9:12]
        Bg = self.b_g[:, None] + dX[12:15]
        Qs = _qmul_cols(np.repeat(self.q[:, None], m, axis=1), _q_of_rotvec_cols(dX[6:9]))
        a_w = _rot_apply_cols(Qs, a_m[:, None] - Ba) - self.g * _E3[:, None]
        Ps += Vs * dt + 0.5 * a_w * dt ** 2
        Vs += a_w * dt
        Qs = _qmul_cols(Qs, _q_of_rotvec_cols((w_m[:, None] - Bg) * dt))
        Qs /= np.linalg.norm(Qs, axis=0)

        # mean: linear parts weighted; quaternion about the central sigma point
        p_m = Ps @ self.wm; v_m = Vs @ self.wm
        q0i = _qinv(Qs[:, 0])
        Th = _rotvec_of_q_cols(_qmul_cols(np.repeat(q0i[:, None], m, axis=1), Qs))
        th_m = Th @ self.wm
        q_m = qmul(Qs[:, 0], _q_of_rotvec(th_m)); q_m /= np.linalg.norm(q_m)

        # covariance from the deviations (attitude rows relative to the mean)
        dXp = np.vstack([Ps - p_m[:, None], Vs - v_m[:, None], Th - th_m[:, None],
                         Ba - self.b_a[:, None], Bg - self.b_g[:, None]])
        self.P = (dXp * self.wc) @ dXp.T

        # additive IMU noise (impulse variances, as the M13 ESKF)
        Qd = np.zeros((_N, _N))
        Qd[3:6, 3:6] = np.eye(3) * (self.imu.acc_noise_density ** 2 * dt)
        Qd[6:9, 6:9] = np.eye(3) * (self.imu.gyro_noise_density ** 2 * dt)
        Qd[9:12, 9:12] = np.eye(3) * (self.imu.acc_random_walk ** 2 * dt)
        Qd[12:15, 12:15] = np.eye(3) * (self.imu.gyro_random_walk ** 2 * dt)
        self.P = 0.5 * (self.P + self.P.T) + Qd
        self.p, self.v, self.q = p_m, v_m, q_m

    # ------------------------------- update --------------------------------
    def update(self, p_meas, v_meas, q_meas):
        """Aligned-odometry update ``z = [p_W, v_W, q]``. Identity measurement on
        the error state -> the sigma transform reduces to the linear correction."""
        y = np.concatenate([p_meas - self.p, v_meas - self.v,
                            _rotvec_of_q(qmul(_qinv(self.q), np.asarray(q_meas, float)))])
        H = np.zeros((9, _N)); H[0:9, 0:9] = np.eye(9)
        S = H @ self.P @ H.T + self.Rz
        Kg = self.P @ H.T @ np.linalg.inv(S)
        dx = Kg @ y
        self.p = self.p + dx[0:3]
        self.v = self.v + dx[3:6]
        self.q = qmul(self.q, _q_of_rotvec(dx[6:9])); self.q /= np.linalg.norm(self.q)
        self.b_a = self.b_a + dx[9:12]
        self.b_g = self.b_g + dx[12:15]
        I_KH = np.eye(_N) - Kg @ H
        self.P = I_KH @ self.P @ I_KH.T + Kg @ self.Rz @ Kg.T

    @property
    def state(self):
        return self.p.copy(), self.v.copy(), self.q.copy(), self.b_a.copy(), self.b_g.copy()
