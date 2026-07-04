"""The co-sim bootstrap/reference trajectory (camera/IMU-consistent), ROS-free.

Extracted verbatim from closed_loop_node.py so the standalone NMPC bench and the
co-sim node share ONE definition: hover -> sharp vertical pop -> time-warped
Lissajou (velocity ramps from 0 with finite, IMU-visible acceleration) + 1 s
smoothstep yaw blend into the velocity heading (+ wiggle).
"""
import numpy as np


def make_traj(hover=4.0, flat=False, z0=1.5, rate=1.0):
    """Return a dict of trajectory functions {pva, yaw_ref, quat_ref, omega_ref}
    plus the amplitude metadata. ``hover`` = bootstrap hover length [s]; ``flat``
    = constant-altitude flight (paper-faithful profile, needs the 3D scene);
    ``rate`` = time-scaling of the Lissajou (speed multiplier: same path, peak
    speed scales linearly — the paper's 1.5-3.5 m/s sweep axis)."""
    t_hover = hover
    Ax, Ay, wx, wy = 2.6, 1.9, rate * 2 * np.pi / 20.0, rate * 2 * 2 * np.pi / 20.0
    Az, wz = (0.0 if flat else 0.4), rate * 2 * np.pi / 6.0
    A_yaw, w_yaw = 0.5, 2 * np.pi / 3.0
    t_pop, A_pop, s_pop = t_hover + 0.4, 0.15, 0.08

    def _tc(t): return max(0.0, t - t_hover)

    def _moving(t): return t >= t_hover

    def _pop(t):
        e = np.exp(-0.5 * ((t - t_pop) / s_pop)**2)
        return A_pop * e, -A_pop * (t - t_pop) / s_pop**2 * e, \
            A_pop * (((t - t_pop)**2 / s_pop**2 - 1) / s_pop**2) * e

    def pva(t):
        # time-warped Lissajou: velocity ramps from 0 with finite (IMU-visible) acceleration
        if not _moving(t):
            return np.array([0.0, 0.0, z0]), np.zeros(3), np.zeros(3)
        tc = _tc(t); Tw = 1.0
        e = np.exp(-tc / Tw)
        tau = tc - Tw * (1 - e); dtau = 1 - e; ddtau = e / Tw
        pL = np.array([Ax * np.sin(wx * tau), Ay * np.sin(wy * tau), z0 + Az * np.sin(wz * tau)])
        vL = np.array([Ax * wx * np.cos(wx * tau), Ay * wy * np.cos(wy * tau), Az * wz * np.cos(wz * tau)])
        aL = np.array([-Ax * wx**2 * np.sin(wx * tau), -Ay * wy**2 * np.sin(wy * tau), -Az * wz**2 * np.sin(wz * tau)])
        zp, vzp, azp = _pop(t)
        return pL + np.array([0, 0, zp]), vL * dtau + np.array([0, 0, vzp]), \
            aL * dtau**2 + vL * ddtau + np.array([0, 0, azp])

    def yaw_ref(t):
        # continuous: pi/2 at hover, 1 s smoothstep blend into velocity heading (+ wiggle)
        if not _moving(t):
            return np.pi / 2
        tc = _tc(t)
        v = pva(t)[1]
        head = np.arctan2(v[1], v[0]) + A_yaw * np.sin(w_yaw * tc)
        s = min(tc / 1.0, 1.0); s = 3 * s**2 - 2 * s**3
        d = (head - np.pi / 2 + np.pi) % (2 * np.pi) - np.pi
        return np.pi / 2 + s * d

    def quat_ref(t):
        y = yaw_ref(t); return np.array([np.cos(y / 2), 0, 0, np.sin(y / 2)])

    def omega_ref(t):
        if not _moving(t):
            return np.zeros(3)
        h = 1e-4
        d = (yaw_ref(t + h) - yaw_ref(t - h) + np.pi) % (2 * np.pi) - np.pi
        return np.array([0.0, 0.0, d / (2 * h)])

    return dict(pva=pva, yaw_ref=yaw_ref, quat_ref=quat_ref, omega_ref=omega_ref,
                Ax=Ax, Ay=Ay, Az=Az, x_period_s=2 * np.pi / wx, z0=z0, t_hover=t_hover)
