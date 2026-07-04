"""Synthetic strap-down IMU model (M11) for the estimation-in-the-loop track.

Given the true body motion, the IMU returns a noisy specific force and angular rate:

    a_m = R_wb^T (a_world + g e3) + b_a + n_a      (accelerometer, body frame)
    w_m = w_body                + b_g + n_g        (rate gyro, body frame)

with the gravity vector ``g_world = -g e3`` (z up), so at level hover the
accelerometer reads ``+g`` along body-z (proper acceleration). The biases follow
random walks. Continuous-time noise densities are converted to per-sample standard
deviations for the chosen rate:

    white noise std        sigma / sqrt(dt)
    bias random-walk step  sigma_bias * sqrt(dt)

Default parameters are the well-documented **ADIS16448** values from the EuRoC
calibration (used as the realistic reference). The primary validation dataset for the
roadmap is UZH-FPV; slot its calibration densities into an :class:`IMUParams` when
available (the model is fully parametrised).
"""
from __future__ import annotations

from dataclasses import dataclass
import numpy as np

from ..params import G

__all__ = ["IMUParams", "ADIS16448", "specific_force", "IMUModel"]

_E3 = np.array([0.0, 0.0, 1.0])


@dataclass(frozen=True)
class IMUParams:
    """IMU rate and continuous-time noise densities."""
    rate: float = 200.0                  # [Hz]
    acc_noise_density: float = 2.0e-3    # [m/s^2/sqrt(Hz)]
    acc_random_walk: float = 3.0e-3      # [m/s^3/sqrt(Hz)]
    gyro_noise_density: float = 1.6968e-4  # [rad/s/sqrt(Hz)]
    gyro_random_walk: float = 1.9393e-5    # [rad/s^2/sqrt(Hz)]
    name: str = "ADIS16448 (EuRoC)"

    @property
    def dt(self) -> float:
        return 1.0 / self.rate


#: Default realistic preset (EuRoC's ADIS16448 sensor.yaml).
ADIS16448 = IMUParams()


def specific_force(acc_world, R_wb, g=G):
    """True specific force in the body frame: ``R_wb^T (a_world + g e3)``."""
    return R_wb.T @ (np.asarray(acc_world) + g * _E3)


class IMUModel:
    """Strap-down IMU with bias random-walk and additive white noise.

    Call :meth:`measure` once per sample (at ``params.rate``) with the true world
    linear acceleration, body->world rotation and true body rate.
    """

    def __init__(self, params: IMUParams = ADIS16448, g=G, seed=0,
                 b_a0=None, b_g0=None):
        self.p = params
        self.g = g
        self.rng = np.random.default_rng(seed)
        self.b_a = np.zeros(3) if b_a0 is None else np.array(b_a0, dtype=float)
        self.b_g = np.zeros(3) if b_g0 is None else np.array(b_g0, dtype=float)

    def measure(self, acc_world, R_wb, omega_body, dt=None):
        """Return ``(a_m, w_m)`` and advance the biases by one random-walk step."""
        if dt is None:
            dt = self.p.dt
        f_true = specific_force(acc_world, R_wb, self.g)
        a_m = f_true + self.b_a + self.rng.normal(0, self.p.acc_noise_density / np.sqrt(dt), 3)
        w_m = np.asarray(omega_body) + self.b_g + self.rng.normal(0, self.p.gyro_noise_density / np.sqrt(dt), 3)
        # bias random walk
        self.b_a = self.b_a + self.rng.normal(0, self.p.acc_random_walk * np.sqrt(dt), 3)
        self.b_g = self.b_g + self.rng.normal(0, self.p.gyro_random_walk * np.sqrt(dt), 3)
        return a_m, w_m
