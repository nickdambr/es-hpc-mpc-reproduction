"""ES-HPC-MPC — Exponentially Stable Hybrid Perception-Constrained MPC for a
quadrotor with a cable-suspended payload (2D/3D reproduction + extensions).

The package owns the validated core shared by the experiment scripts: hybrid
dynamics, camera perception, reference trajectories, NMPC / ES-CLF / CBF controllers,
estimation, and the PathSim plant. See ``experiments/`` for the runnable modules and
``python_ref/`` for the original standalone reference scripts.
"""
from __future__ import annotations

from .params import SystemParams, DEFAULT, DEFAULT_2D, DEFAULT_3D, G
from . import geometry, integrators, trajectories
from . import dynamics, perception, control, estimation, sensors

__version__ = "0.1.0"

__all__ = [
    "SystemParams", "DEFAULT", "DEFAULT_2D", "DEFAULT_3D", "G",
    "geometry", "integrators", "trajectories",
    "dynamics", "perception", "control", "estimation", "sensors",
    "__version__",
]
