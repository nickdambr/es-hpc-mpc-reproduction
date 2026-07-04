"""Landmark camera model (M12) for the feature-level estimation-in-the-loop track.

A forward-facing onboard camera observes a static map of 3D landmarks (an abstracted
"feature world"). Each landmark is projected with a pinhole + intrinsics into pixel
coordinates, gated by the image bounds and an in-front-of-camera check, and corrupted
with pixel noise, at the camera rate. No images are rendered — the landmark is a point,
projected geometrically (this is the "feature-level" choice of the roadmap).

Frames:  world -> body via R(q) (body->world);  body -> camera via the extrinsic R_BC
(camera optical axis +z_C). Default ``R_BC`` is a forward-facing camera (optical axis
along body +x), matching the UZH-FPV setup; intrinsics default to the UZH-FPV
indoor-forward Snapdragon (used as the roadmap's primary dataset).

Pinhole:  p_cam = R_BC^T R(q)^T (p_world - p_quad);
          u = fx x_C/z_C + cx,  v = fy y_C/z_C + cy   (visible iff z_C>0 and in-bounds).
"""
from __future__ import annotations

from dataclasses import dataclass
import numpy as np

from ..geometry import R_of

__all__ = [
    "CameraIntrinsics", "SNAPDRAGON_UZHFPV", "R_BC_FORWARD", "R_BC_DOWN",
    "LandmarkCamera", "make_room_landmarks",
]


@dataclass(frozen=True)
class CameraIntrinsics:
    """Pinhole intrinsics, image size, rate and pixel-noise std."""
    fx: float = 278.66
    fy: float = 278.49
    cx: float = 319.75
    cy: float = 241.97
    width: int = 640
    height: int = 480
    rate: float = 30.0          # [Hz]
    pixel_noise: float = 1.0    # [px] std

    @property
    def dt(self) -> float:
        return 1.0 / self.rate


#: UZH-FPV indoor-forward Snapdragon (intrinsics from the dataset's left camera).
SNAPDRAGON_UZHFPV = CameraIntrinsics()

#: Forward-facing camera: optical axis +z_C along body +x (x_C=-y_body, y_C=-z_body).
R_BC_FORWARD = np.array([[0.0, 0.0, 1.0],
                         [-1.0, 0.0, 0.0],
                         [0.0, -1.0, 0.0]])
#: Down-facing camera: optical axis +z_C along body -z (x_C=+x_body, y_C=-y_body).
R_BC_DOWN = np.array([[1.0, 0.0, 0.0],
                      [0.0, -1.0, 0.0],
                      [0.0, 0.0, -1.0]])


class LandmarkCamera:
    """Projects a static 3D landmark map into pixel observations from a camera rigidly
    mounted on the quad body via the extrinsic ``R_BC`` (body<-camera)."""

    def __init__(self, intrinsics: CameraIntrinsics = SNAPDRAGON_UZHFPV,
                 R_BC=R_BC_FORWARD, min_depth=0.1, seed=0):
        self.K = intrinsics
        self.R_BC = np.asarray(R_BC, dtype=float)
        self.min_depth = min_depth
        self.rng = np.random.default_rng(seed)

    def project(self, p_quad, q, landmarks, noisy=True):
        """Project ``landmarks`` (N,3 world points) seen from quad position ``p_quad``
        and attitude ``q`` (body->world, [w,x,y,z]).

        Returns ``(ids, uv)``: indices of visible landmarks and their pixel coords
        (M,2). With ``noisy`` the pixel noise is added.
        """
        landmarks = np.asarray(landmarks, dtype=float)
        Rwb = R_of(q)                                  # body->world
        Rcw = self.R_BC.T @ Rwb.T                      # world->camera
        pc = (Rcw @ (landmarks - np.asarray(p_quad)).T).T   # (N,3) in camera frame
        z = pc[:, 2]
        in_front = z > self.min_depth
        u = self.K.fx * np.divide(pc[:, 0], z, out=np.full_like(z, np.nan), where=in_front) + self.K.cx
        v = self.K.fy * np.divide(pc[:, 1], z, out=np.full_like(z, np.nan), where=in_front) + self.K.cy
        vis = in_front & (u >= 0) & (u < self.K.width) & (v >= 0) & (v < self.K.height)
        ids = np.where(vis)[0]
        uv = np.stack([u[ids], v[ids]], axis=1)
        if noisy and len(ids):
            uv = uv + self.rng.normal(0, self.K.pixel_noise, uv.shape)
        return ids, uv


def make_room_landmarks(n=400, size=(12.0, 12.0, 3.0), seed=0):
    """Generate a static landmark map on the walls/floor/ceiling of a box room centred
    at the origin (textured surfaces an onboard camera can track). Returns (n,3)."""
    rng = np.random.default_rng(seed)
    Lx, Ly, Lz = size
    pts = []
    per = n // 6
    for _ in range(per):  # four walls + floor + ceiling
        pts.append([-Lx / 2, rng.uniform(-Ly / 2, Ly / 2), rng.uniform(0, Lz)])
        pts.append([Lx / 2, rng.uniform(-Ly / 2, Ly / 2), rng.uniform(0, Lz)])
        pts.append([rng.uniform(-Lx / 2, Lx / 2), -Ly / 2, rng.uniform(0, Lz)])
        pts.append([rng.uniform(-Lx / 2, Lx / 2), Ly / 2, rng.uniform(0, Lz)])
        pts.append([rng.uniform(-Lx / 2, Lx / 2), rng.uniform(-Ly / 2, Ly / 2), 0.0])
        pts.append([rng.uniform(-Lx / 2, Lx / 2), rng.uniform(-Ly / 2, Ly / 2), Lz])
    return np.array(pts)
