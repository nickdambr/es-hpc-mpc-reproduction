"""Taut/slack mode detector (M8): decide ``s`` from the noisy estimated cable length
``d``. A raw threshold chatters near the boundary; a low-pass filter + hysteresis
fixes it. Mirrors ``python_ref/m8_mode_detector_2d.py``.
"""
from __future__ import annotations

import numpy as np

__all__ = ["raw_threshold", "lpf_hysteresis", "lowpass", "count_switches"]


def lowpass(d_meas, dt, tau_lp=0.03):
    """First-order low-pass of a measured-length signal ``d_meas``."""
    a = dt / (tau_lp + dt)
    d_f = np.zeros_like(d_meas)
    d_f[0] = d_meas[0]
    for k in range(1, d_meas.size):
        d_f[k] = d_f[k - 1] + a * (d_meas[k] - d_f[k - 1])
    return d_f


def raw_threshold(d_meas, l=0.5, eps=0.05):
    """Naive instantaneous detector ``s = (d >= l - eps)`` (chatters on noise)."""
    return (d_meas >= l - eps).astype(int)


def lpf_hysteresis(d_meas, dt, l=0.5, eps=0.05, tau_lp=0.03, band=0.02):
    """Low-pass + hysteresis detector. Returns ``(s, d_filtered)``.

    Switches to slack when filtered ``d`` drops below ``l - eps`` and back to taut
    only once it rises above ``l - eps + band`` (the hysteresis band).
    """
    d_f = lowpass(d_meas, dt, tau_lp)
    lo = l - eps
    hi = l - eps + band
    s_filt = np.ones_like(d_meas, dtype=int)
    s = 1
    for k in range(d_meas.size):
        if s == 1 and d_f[k] < lo:
            s = 0
        elif s == 0 and d_f[k] > hi:
            s = 1
        s_filt[k] = s
    return s_filt, d_f


def count_switches(s):
    """Number of mode transitions in a discrete mode sequence ``s``."""
    return int(np.sum(np.abs(np.diff(s))))
