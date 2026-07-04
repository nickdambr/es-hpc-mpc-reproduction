"""PathSim block-diagram hybrid plant (ODE block + ZeroCrossing events)."""
from .pathsim_hybrid import run_pathsim, run_scipy_reference

__all__ = ["run_pathsim", "run_scipy_reference"]
