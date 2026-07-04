"""Reference trajectory consistency: analytic velocity matches finite differences."""
import numpy as np

from es_hpc_mpc.trajectories import lissajou_pos, lissajou_vel, lissajou3d_pos, lissajou3d_vel


def test_lissajou_vel_matches_fd():
    t = 0.7; h = 1e-6
    fd = (lissajou_pos(t + h) - lissajou_pos(t - h)) / (2 * h)
    assert np.allclose(fd, lissajou_vel(t), atol=1e-5)


def test_lissajou3d_vel_matches_fd():
    t = 0.4; h = 1e-6
    fd = (lissajou3d_pos(t + h) - lissajou3d_pos(t - h)) / (2 * h)
    assert np.allclose(fd, lissajou3d_vel(t), atol=1e-5)
