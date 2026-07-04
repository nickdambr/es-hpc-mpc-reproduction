"""Canonical system parameters for the quadrotor + cable + point-payload model.

Single source of truth for the constants that the reference scripts in
``python_ref/`` each re-declared by hand (e.g. ``dict(mQ=0.8, mL=0.1, l=0.5,
Iyy=5e-3, wn=25.0, zeta=1.0)``). 2D uses the scalar pitch inertia ``Iyy``; 3D uses
the full inertia matrix ``J``. ``wn``/``zeta`` are the Baumgarte gains that keep the
rigid cable constraint ``d -> l`` stable.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import numpy as np

G = 9.81  # gravitational acceleration [m/s^2]


@dataclass(frozen=True)
class SystemParams:
    """Physical parameters of the quad-cable-payload system."""

    mQ: float = 0.8       # quadrotor mass [kg]
    mL: float = 0.1       # payload mass [kg]
    l: float = 0.5        # cable length [m]
    Iyy: float = 5e-3     # planar (2D) pitch inertia [kg m^2]
    wn: float = 25.0      # Baumgarte natural frequency [rad/s]
    zeta: float = 1.0     # Baumgarte damping ratio [-]
    g: float = G          # gravity [m/s^2]
    # Full 3D inertia diagonal [Ixx, Iyy, Izz]; defaults match python_ref/m1_dynamics_3d.
    J_diag: tuple = (5e-3, 5e-3, 9e-3)

    @property
    def m_total(self) -> float:
        return self.mQ + self.mL

    @property
    def f_hover(self) -> float:
        """Thrust required to hover the combined mass [N]."""
        return self.m_total * self.g

    @property
    def J(self) -> np.ndarray:
        """3D inertia matrix [kg m^2]."""
        return np.diag(self.J_diag)

    @property
    def Minv(self) -> float:
        """Effective inverse mass 1/mL + 1/mQ used in the tension solve."""
        return 1.0 / self.mL + 1.0 / self.mQ


#: Default parameter set shared by every reference experiment.
DEFAULT = SystemParams()
DEFAULT_2D = DEFAULT
DEFAULT_3D = DEFAULT
