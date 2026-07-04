"""Phase-3C payload detector: find the (orange) payload sphere in the rendered RGB image
and turn its pixel centroid into a unit bearing. The payload is the only coloured object
in the scene (floor/walls/quad are gray), so a chromatic threshold (R>G>B margins, which
survives shading) + centroid is deterministic, fast, and dependency-free.

Frames: OpenCV-style camera frame (z forward = body -z for the nadir camera, x right,
y down in the image), so body = R_BC @ cam with R_BC = diag(1, -1, -1).
"""
import numpy as np

R_BC = np.diag([1.0, -1.0, -1.0])      # CV camera frame -> body frame (nadir camera)


def detect_payload(rgb, min_px=12):
    """Return (u, v, n_px) centroid of the payload blob in an HxWx3 uint8 RGB image,
    or None if not (sufficiently) visible. Chromatic test: distinctly orange pixels
    (R exceeds G and B by shading-robust margins)."""
    r = rgb[:, :, 0].astype(np.int16)
    g = rgb[:, :, 1].astype(np.int16)
    b = rgb[:, :, 2].astype(np.int16)
    mask = (r - b > 35) & (r - g > 15) & (g - b > 5)
    vs, us = np.nonzero(mask)
    if len(us) < min_px:
        return None
    return float(us.mean()), float(vs.mean()), int(len(us))


def bearing_cam(u, v, fx, fy, cx, cy):
    """Unit bearing in the CV camera frame from a pixel (ideal pinhole, no distortion)."""
    n = np.array([(u - cx) / fx, (v - cy) / fy, 1.0])
    return n / np.linalg.norm(n)


def bearing_world(u, v, fx, fy, cx, cy, R_wb):
    """Unit bearing in the world frame: pixel -> camera -> body (R_BC) -> world (R_wb)."""
    return R_wb @ (R_BC @ bearing_cam(u, v, fx, fy, cx, cy))
