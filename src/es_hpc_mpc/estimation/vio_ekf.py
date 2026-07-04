"""Map-based visual-inertial error-state EKF (M13).

Fuses the synthetic IMU (M11) and the landmark camera (M12) to estimate the quad's
pose against a KNOWN landmark map (map-based localization; unknown-landmark VIO /
MSCKF is the later extension). Standard error-state Kalman filter (Sola, "Quaternion
kinematics for the ESKF"):

  nominal state x = [p(3), v(3), q(4, body->world), b_a(3), b_g(3)]
  error state  dx = [dp, dv, dtheta, db_a, db_g]   (15)

Propagation (IMU, body-frame accel/gyro), with gravity ``g e3 = [0,0,g]`` and the M11
convention ``a_world = R(q)(a_m - b_a) - g e3``:
  p += v dt + 1/2 a_w dt^2 ;  v += a_w dt ;  q = q (x) dq(omega dt) ;  biases ~ random walk.
Update (camera): predicted pixel = pinhole projection of each known landmark from the
nominal pose; innovation = measured - predicted; measurement Jacobian wrt (dp, dtheta).
"""
from __future__ import annotations

import numpy as np

from ..params import G
from ..geometry import R_of, qmul
from ..sensors.imu import IMUParams, ADIS16448

__all__ = ["VIOErrorStateEKF", "skew"]

_E3 = np.array([0.0, 0.0, 1.0])


def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


class VIOErrorStateEKF:
    """Error-state EKF for visual-inertial localization against a known map."""

    def __init__(self, camera, imu: IMUParams = ADIS16448, g=G,
                 p0=None, v0=None, q0=None, P0_diag=None):
        self.cam = camera
        self.imu = imu
        self.g = g
        self.p = np.zeros(3) if p0 is None else np.array(p0, float)
        self.v = np.zeros(3) if v0 is None else np.array(v0, float)
        self.q = np.array([1.0, 0, 0, 0]) if q0 is None else np.array(q0, float)
        self.b_a = np.zeros(3)
        self.b_g = np.zeros(3)
        if P0_diag is None:
            P0_diag = [1e-4] * 3 + [1e-4] * 3 + [1e-4] * 3 + [1e-4] * 3 + [1e-6] * 3
        self.P = np.diag(np.asarray(P0_diag, float))

    # ------------------------------ prediction ------------------------------
    def predict(self, a_m, w_m, dt):
        R = R_of(self.q)                      # body->world
        a_corr = a_m - self.b_a
        w_corr = w_m - self.b_g
        a_w = R @ a_corr - self.g * _E3       # world linear acceleration

        # nominal state
        self.p = self.p + self.v * dt + 0.5 * a_w * dt ** 2
        self.v = self.v + a_w * dt
        dq = np.concatenate([[1.0], 0.5 * w_corr * dt])
        self.q = qmul(self.q, dq); self.q /= np.linalg.norm(self.q)

        # error-state transition F (15x15), local (body) attitude error
        F = np.eye(15)
        F[0:3, 3:6] = np.eye(3) * dt
        F[3:6, 6:9] = -R @ skew(a_corr) * dt
        F[3:6, 9:12] = -R * dt
        F[6:9, 6:9] = np.eye(3) - skew(w_corr) * dt
        F[6:9, 12:15] = -np.eye(3) * dt

        # process noise (continuous densities -> per-step impulse variances)
        Qd = np.zeros((15, 15))
        Qd[3:6, 3:6] = np.eye(3) * (self.imu.acc_noise_density ** 2 * dt)
        Qd[6:9, 6:9] = np.eye(3) * (self.imu.gyro_noise_density ** 2 * dt)
        Qd[9:12, 9:12] = np.eye(3) * (self.imu.acc_random_walk ** 2 * dt)
        Qd[12:15, 12:15] = np.eye(3) * (self.imu.gyro_random_walk ** 2 * dt)

        self.P = F @ self.P @ F.T + Qd

    # ------------------------------- update --------------------------------
    def update(self, ids, uv, landmarks):
        """Camera update from landmark observations ``uv`` (M,2) of map points
        ``landmarks[ids]``. Builds the stacked measurement model and applies the EKF
        correction, then injects the error into the nominal state."""
        if len(ids) == 0:
            return
        R = R_of(self.q)
        Rcw = self.cam.R_BC.T @ R.T           # world->camera
        K = self.cam.K
        rows_H = []
        resid = []
        for j, lid in enumerate(ids):
            l = landmarks[lid]
            w = R.T @ (l - self.p)            # landmark in body frame
            pc = self.cam.R_BC.T @ w          # in camera frame
            X, Y, Z = pc
            if Z <= self.cam.min_depth:
                continue
            u_pred = K.fx * X / Z + K.cx
            v_pred = K.fy * Y / Z + K.cy
            # projection Jacobian d(pixel)/d(p_cam)
            Jp = np.array([[K.fx / Z, 0, -K.fx * X / Z ** 2],
                           [0, K.fy / Z, -K.fy * Y / Z ** 2]])
            dpc_dp = -self.cam.R_BC.T @ R.T            # d p_cam / d(dp)
            dpc_dth = self.cam.R_BC.T @ skew(w)        # d p_cam / d(dtheta)
            H = np.zeros((2, 15))
            H[:, 0:3] = Jp @ dpc_dp
            H[:, 6:9] = Jp @ dpc_dth
            rows_H.append(H)
            resid.append(uv[j] - np.array([u_pred, v_pred]))
        if not rows_H:
            return
        H = np.vstack(rows_H)
        y = np.concatenate(resid)
        Rm = np.eye(len(y)) * (K.pixel_noise ** 2)
        S = H @ self.P @ H.T + Rm
        Kg = self.P @ H.T @ np.linalg.inv(S)
        dx = Kg @ y
        # inject error into nominal state
        self.p = self.p + dx[0:3]
        self.v = self.v + dx[3:6]
        dq = np.concatenate([[1.0], 0.5 * dx[6:9]])
        self.q = qmul(self.q, dq); self.q /= np.linalg.norm(self.q)
        self.b_a = self.b_a + dx[9:12]
        self.b_g = self.b_g + dx[12:15]
        # covariance update (Joseph form for numerical stability)
        I_KH = np.eye(15) - Kg @ H
        self.P = I_KH @ self.P @ I_KH.T + Kg @ Rm @ Kg.T

    @property
    def state(self):
        return self.p.copy(), self.v.copy(), self.q.copy(), self.b_a.copy(), self.b_g.copy()
