"""IMU model: specific-force convention and noise-free recovery."""
import numpy as np

from es_hpc_mpc import DEFAULT as P
from es_hpc_mpc.geometry import R_of
from es_hpc_mpc.sensors import IMUModel, IMUParams, ADIS16448, specific_force

g = P.g


def test_specific_force_level_hover():
    # level attitude, zero world accel -> accelerometer reads +g along body z
    R = R_of([1, 0, 0, 0])
    f = specific_force(np.zeros(3), R, g)
    assert np.allclose(f, [0, 0, g], atol=1e-12)


def test_specific_force_recovery():
    # R @ f_true - g e3 must return the true world acceleration, any attitude
    q = np.array([0.2, 0.1, -0.3, 0.5]); q = q / np.linalg.norm(q)
    R = R_of(q)
    acc = np.array([0.7, -1.2, 0.4])
    f = specific_force(acc, R, g)
    assert np.allclose(R @ f - np.array([0, 0, g]), acc, atol=1e-12)


def test_noise_free_imu_is_exact():
    # zero noise densities -> measurement equals the true specific force / rate
    clean = IMUParams(rate=200.0, acc_noise_density=0.0, acc_random_walk=0.0,
                      gyro_noise_density=0.0, gyro_random_walk=0.0)
    imu = IMUModel(clean, g=g, seed=1)
    q = np.array([1, 0, 0, 0.05]); q = q / np.linalg.norm(q); R = R_of(q)
    acc = np.array([0.3, 0.2, -0.5]); w = np.array([0.1, -0.2, 0.4])
    a_m, w_m = imu.measure(acc, R, w)
    assert np.allclose(a_m, specific_force(acc, R, g), atol=1e-12)
    assert np.allclose(w_m, w, atol=1e-12)


def test_bias_random_walk_grows():
    imu = IMUModel(ADIS16448, g=g, seed=0)
    R = R_of([1, 0, 0, 0])
    for _ in range(2000):
        imu.measure(np.zeros(3), R, np.zeros(3))
    assert np.linalg.norm(imu.b_g) > 0  # biases have drifted
