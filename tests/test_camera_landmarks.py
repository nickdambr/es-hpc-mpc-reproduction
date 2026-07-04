"""Landmark camera: projection conventions and FoV gating."""
import numpy as np

from es_hpc_mpc.geometry import R_of
from es_hpc_mpc.sensors import LandmarkCamera, SNAPDRAGON_UZHFPV, make_room_landmarks

K = SNAPDRAGON_UZHFPV


def _q_yaw(psi):
    return np.array([np.cos(psi / 2), 0.0, 0.0, np.sin(psi / 2)])


def test_landmark_ahead_projects_to_center():
    cam = LandmarkCamera(K, seed=0)
    p = np.array([0.0, 0.0, 1.5]); q = _q_yaw(0.0)
    ahead = p + R_of(q) @ np.array([5.0, 0.0, 0.0])   # 5 m straight ahead (body +x)
    ids, uv = cam.project(p, q, ahead[None, :], noisy=False)
    assert len(ids) == 1
    assert np.allclose(uv[0], [K.cx, K.cy], atol=1e-6)


def test_behind_camera_not_visible():
    cam = LandmarkCamera(K, seed=0)
    p = np.array([0.0, 0.0, 1.5]); q = _q_yaw(0.0)
    behind = p + R_of(q) @ np.array([-5.0, 0.0, 0.0])  # behind the forward camera
    ids, uv = cam.project(p, q, behind[None, :], noisy=False)
    assert len(ids) == 0


def test_pixels_within_image_bounds():
    cam = LandmarkCamera(K, seed=0)
    lm = make_room_landmarks(n=600, seed=1)
    p = np.array([0.0, 0.0, 1.5]); q = _q_yaw(0.3)
    ids, uv = cam.project(p, q, lm)
    assert len(ids) > 0
    assert np.all((uv[:, 0] >= -5) & (uv[:, 0] <= K.width + 5))   # +-noise margin
    assert np.all((uv[:, 1] >= -5) & (uv[:, 1] <= K.height + 5))


def test_up_projects_above_center():
    # a landmark forward and slightly up (body +z) appears above the centre (v < cy)
    cam = LandmarkCamera(K, seed=0)
    p = np.array([0.0, 0.0, 1.5]); q = _q_yaw(0.0)
    fwd_up = p + R_of(q) @ np.array([5.0, 0.0, 1.0])
    ids, uv = cam.project(p, q, fwd_up[None, :], noisy=False)
    assert len(ids) == 1 and uv[0, 1] < K.cy
