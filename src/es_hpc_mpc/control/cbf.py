"""Discrete-time Control Barrier Function (CBF) helper.

The FoV barrier ``h`` has relative degree 2, so the experiments enforce the
discrete-time CBF of Zeng et al. along the MPC horizon:

    h(x_{k+1}) >= (1 - alpha) h(x_k) - slack ,   0 < alpha <= 1 ,  slack >= 0

``discrete_cbf_lb`` returns the lower bound ``(1 - alpha) h_k`` so a driver can write
``opti.subject_to(h_next >= discrete_cbf_lb(h_now, alpha) - slack)``.
"""
from __future__ import annotations

__all__ = ["discrete_cbf_lb"]


def discrete_cbf_lb(h_now, alpha):
    """Lower bound for the next-step barrier value: ``(1 - alpha) * h_now``."""
    return (1 - alpha) * h_now
