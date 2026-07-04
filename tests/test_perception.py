"""FoV barrier sign checks (payload on/off the optical axis)."""
import numpy as np

from es_hpc_mpc.perception import h_fov_2d, h_fov_ellipse_3d


def test_h_2d_sign():
    cfov = np.cos(np.deg2rad(30))
    # payload straight below the quad, camera level (th=0) -> on axis -> h>0
    on = np.array([0, 1.5, 0, 0, 0.0, 0, 0, 1.0, 0, 0])
    assert h_fov_2d(on, cfov) > 0
    # payload far to the side -> bearing > 30 deg -> h<0
    off = np.array([0, 1.5, 0, 0, 0.0, 0, 1.0, 1.0, 0, 0])
    assert h_fov_2d(off, cfov) < 0


def test_h_3d_ellipse_sign():
    tu = np.tan(np.deg2rad(45)); tv = np.tan(np.deg2rad(14))
    q = [1, 0, 0, 0]
    # payload straight below (optical axis body -z) -> centred -> h ~ 1 > 0
    on = np.array([0, 0, 1.5, 0, 0, 0, *q, 0, 0, 1.0, 0, 0, 0])
    assert h_fov_ellipse_3d(on, tu, tv) > 0
    # payload offset along body-y beyond the narrow axis -> h<0
    off = np.array([0, 0, 1.5, 0, 0, 0, *q, 0, 0.6, 1.0, 0, 0, 0])
    assert h_fov_ellipse_3d(off, tu, tv) < 0
