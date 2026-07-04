"""Quad-state UKF (paper Section V.1): sigma-point strap-down propagation +
VIO-odometry fusion beats holding the last odometry sample (the live ZOH)."""
import numpy as np

from es_hpc_mpc import DEFAULT as P
from es_hpc_mpc.geometry import R_of
from es_hpc_mpc.sensors import IMUModel, ADIS16448
from es_hpc_mpc.estimation import QuadStateUKF

g = P.g
DT = ADIS16448.dt                  # 1/200 s
ODO_EVERY = 7                      # ~30 Hz odometry, as OpenVINS in the co-sim


def _q_yaw(psi):
    return np.array([np.cos(psi / 2), 0.0, 0.0, np.sin(psi / 2)])


def _circle(t, Rc=3.0, z0=1.5, w=2 * np.pi / 20.0):
    p = np.array([Rc * np.cos(w * t), Rc * np.sin(w * t), z0])
    v = np.array([-Rc * w * np.sin(w * t), Rc * w * np.cos(w * t), 0.0])
    a = np.array([-Rc * w * w * np.cos(w * t), -Rc * w * w * np.sin(w * t), 0.0])
    return p, v, a, _q_yaw(w * t + np.pi / 2), np.array([0.0, 0.0, w])


def test_predict_only_tracks_short_horizon():
    """Noise-free IMU, no odometry: the sigma propagation follows truth closely."""
    ukf = QuadStateUKF(ADIS16448, g=g, p0=_circle(0)[0], v0=_circle(0)[1], q0=_circle(0)[3])
    for k in range(int(0.5 / DT)):
        _, _, a, q, wb = _circle(k * DT)
        a_b = R_of(q).T @ (a + g * np.array([0, 0, 1.0]))   # ideal specific force
        ukf.predict(a_b, wb, DT)
    p_true = _circle(0.5)[0]
    assert np.linalg.norm(ukf.p - p_true) < 0.01


def test_fusion_beats_zoh_odometry():
    """Noisy IMU + noisy 30 Hz odometry: at the ticks between odometry samples the
    UKF state is closer to truth than the held last odometry (what the live loop
    feeds the NMPC today)."""
    rng = np.random.default_rng(0)
    imu = IMUModel(ADIS16448, g=g, seed=0)
    sig_p, sig_v = 0.02, 0.05
    p0, v0, _, q0, _ = _circle(0)
    ukf = QuadStateUKF(ADIS16448, g=g, p0=p0, v0=v0, q0=q0,
                       sig_zp=sig_p, sig_zv=sig_v)
    zoh = (p0.copy(), v0.copy())
    e_ukf, e_zoh = [], []
    for k in range(int(6.0 / DT)):
        t = k * DT
        p, v, a, q, wb = _circle(t)
        a_m, w_m = imu.measure(a, R_of(q), wb, DT)
        ukf.predict(a_m, w_m, DT)
        if k % ODO_EVERY == 0:
            pm = p + rng.normal(0, sig_p, 3)
            vm = v + rng.normal(0, sig_v, 3)
            ukf.update(pm, vm, q)
            zoh = (pm, vm)
        elif t > 1.0:                       # score only between odometry samples
            e_ukf.append(np.linalg.norm(ukf.p - p) + 0.1 * np.linalg.norm(ukf.v - v))
            e_zoh.append(np.linalg.norm(zoh[0] - p) + 0.1 * np.linalg.norm(zoh[1] - v))
    assert np.mean(e_ukf) < 0.8 * np.mean(e_zoh)


def test_accel_bias_converges():
    """A constant accelerometer bias is absorbed by the bias state, not the pose."""
    rng = np.random.default_rng(1)
    b_true = np.array([0.05, -0.03, 0.02])
    ukf = QuadStateUKF(ADIS16448, g=g, p0=np.zeros(3), q0=np.array([1.0, 0, 0, 0]),
                       P0_diag=[1e-4] * 3 + [1e-3] * 3 + [1e-4] * 3 + [1e-2] * 3 + [1e-6] * 3)
    qI = np.array([1.0, 0, 0, 0])
    for k in range(int(6.0 / DT)):
        a_m = np.array([0, 0, g]) + b_true + rng.normal(0, 0.01, 3)   # hover
        ukf.predict(a_m, rng.normal(0, 0.001, 3), DT)
        if k % ODO_EVERY == 0:
            ukf.update(rng.normal(0, 0.005, 3), rng.normal(0, 0.01, 3), qI)
    assert np.linalg.norm(ukf.b_a - b_true) < 0.4 * np.linalg.norm(b_true)
    assert np.linalg.norm(ukf.p) < 0.05
