"""VIO error-state EKF: fusing IMU + landmark camera tracks truth far better than
IMU-only dead-reckoning."""
import numpy as np

from es_hpc_mpc import DEFAULT as P
from es_hpc_mpc.geometry import R_of
from es_hpc_mpc.sensors import IMUModel, ADIS16448, LandmarkCamera, SNAPDRAGON_UZHFPV, make_room_landmarks
from es_hpc_mpc.estimation import VIOErrorStateEKF

g = P.g


def _q_yaw(psi):
    return np.array([np.cos(psi / 2), 0.0, 0.0, np.sin(psi / 2)])


def test_ekf_tracks_and_beats_deadreckoning():
    imu = IMUModel(ADIS16448, g=g, seed=0)
    cam = LandmarkCamera(SNAPDRAGON_UZHFPV, seed=1)
    lm = make_room_landmarks(n=400, seed=1)
    Rc, z0, w = 3.0, 1.5, 2 * np.pi / 20.0
    p = lambda t: np.array([Rc * np.cos(w * t), Rc * np.sin(w * t), z0])
    v = lambda t: np.array([-Rc * w * np.sin(w * t), Rc * w * np.cos(w * t), 0.0])
    a = lambda t: np.array([-Rc * w * w * np.cos(w * t), -Rc * w * w * np.sin(w * t), 0.0])
    q = lambda t: _q_yaw(w * t + np.pi / 2)
    wb = np.array([0.0, 0.0, w])

    dt = ADIS16448.dt
    ekf = VIOErrorStateEKF(cam, ADIS16448, g=g, p0=p(0), v0=v(0), q0=q(0))
    dead = VIOErrorStateEKF(cam, ADIS16448, g=g, p0=p(0), v0=v(0), q0=q(0))
    cam_every = int(round((1.0 / SNAPDRAGON_UZHFPV.rate) / dt))
    for k in range(int(4.0 / dt)):
        t = k * dt
        a_m, w_m = imu.measure(a(t), R_of(q(t)), wb, dt)
        ekf.predict(a_m, w_m, dt)
        dead.predict(a_m, w_m, dt)
        if k % cam_every == 0:
            ids, uv = cam.project(p(t), q(t), lm)
            ekf.update(ids, uv, lm)

    tend = 4.0 - dt
    ekf_err = np.linalg.norm(ekf.p - p(tend))
    dead_err = np.linalg.norm(dead.p - p(tend))
    assert ekf_err < 0.05               # EKF stays within 5 cm of truth
    assert ekf_err < 0.2 * dead_err     # and is far better than IMU-only drift
