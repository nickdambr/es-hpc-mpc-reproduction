"""Cable-direction EKF (paper eq. 32-34): manifold invariants, consistency of the
process model with the 19-state taut plant, and convergence under measurements."""
import numpy as np

from es_hpc_mpc import DEFAULT as P
from es_hpc_mpc.geometry import R_of
from es_hpc_mpc.dynamics import spatial
from es_hpc_mpc.estimation import CableDirEKF

DT = 1.0 / 200.0
Q_ID = np.array([1.0, 0.0, 0.0, 0.0])


def _swing_y0(ang=np.deg2rad(20.0)):
    """19-state taut plant initial condition: level hover, payload swung by ``ang``."""
    pQ = np.array([0.0, 0.0, 1.0])
    xi0 = np.array([0.0, np.sin(ang), -np.cos(ang)])
    return np.concatenate([pQ, np.zeros(3), Q_ID, np.zeros(3), pQ + P.l * xi0, np.zeros(3)]), xi0


def _angle_deg(a, b):
    return np.degrees(np.arccos(np.clip(a @ b, -1.0, 1.0)))


def test_manifold_invariants():
    rng = np.random.default_rng(0)
    ekf = CableDirEKF(P, xi0=[0.1, 0.2, -1.0], xid0=[0.3, -0.1, 0.05])
    assert abs(np.linalg.norm(ekf.xi) - 1.0) < 1e-12
    assert abs(ekf.xi @ ekf.xid) < 1e-12
    for k in range(200):
        ekf.predict(P.f_hover, Q_ID, DT)
        if k % 7 == 0:
            y = P.l * np.array([0.0, 0.0, -1.0]) + rng.normal(0, 0.01, 3)
            ekf.update(y, Q_ID)
    assert abs(np.linalg.norm(ekf.xi) - 1.0) < 1e-12
    assert abs(ekf.xi @ ekf.xid) < 1e-12


def test_process_model_matches_taut_plant():
    """Predict-only EKF from the true initial state tracks the plant's cable
    direction (eq. 33 == tangential projection of the plant's relative dynamics)."""
    y, xi0 = _swing_y0()
    ekf = CableDirEKF(P, xi0=xi0, xid0=np.zeros(3))
    f, tau, s = P.f_hover, np.zeros(3), 1
    for _ in range(int(1.0 / DT)):
        ekf.predict(f, y[6:10], DT)
        y, s = spatial.step(y, f, tau, s, DT, P)
    n_true = (y[13:16] - y[0:3]) / np.linalg.norm(y[13:16] - y[0:3])
    assert _angle_deg(ekf.xi, n_true) < 1.0


def test_converges_from_initial_error():
    """20 deg initial direction error, noiseless pos+vel measurements at 30 Hz."""
    y, xi0 = _swing_y0()
    ekf = CableDirEKF(P, xi0=[0.0, -np.sin(0.15), -np.cos(0.15)])
    f, tau, s = P.f_hover, np.zeros(3), 1
    for k in range(int(2.0 / DT)):
        q = y[6:10]
        ekf.predict(f, q, DT)
        if k % 7 == 0:
            Rt = R_of(q).T
            n = (y[13:16] - y[0:3]) / np.linalg.norm(y[13:16] - y[0:3])
            xid = (y[16:19] - y[3:6]) / P.l
            ymeas = np.concatenate([Rt @ (P.l * n),
                                    P.l * (Rt @ xid - np.cross(y[10:13], Rt @ n))])
            ekf.update(ymeas, q, w_m=y[10:13])
        y, s = spatial.step(y, f, tau, s, DT, P)
    n_true = (y[13:16] - y[0:3]) / np.linalg.norm(y[13:16] - y[0:3])
    assert _angle_deg(ekf.xi, n_true) < 1.0


def test_linear_update_snaps_with_tight_noise():
    """The eq.-34 measurement is linear in [xi, xid]: with near-zero measurement
    noise a single 6-dim update recovers the true direction from 10 deg off."""
    ekf = CableDirEKF(P, xi0=[np.sin(0.17), 0.0, -np.cos(0.17)],
                      P0_diag=[1.0] * 6, sig_p=1e-6, sig_v=1e-6)
    xi = np.array([0.0, 0.0, -1.0]); xid = np.array([0.2, 0.0, 0.0]); w = np.zeros(3)
    ymeas = np.concatenate([P.l * xi, P.l * xid])
    ekf.update(ymeas, Q_ID, w_m=w)
    assert _angle_deg(ekf.xi, xi) < 0.1
    assert np.linalg.norm(ekf.xid - xid) < 1e-3
