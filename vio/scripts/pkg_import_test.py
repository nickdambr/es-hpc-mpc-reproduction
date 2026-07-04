"""Gate-2 test: the es_hpc_mpc package + its CasADi/MuJoCo deps import in the container."""
import numpy, scipy, casadi, mujoco          # noqa
import es_hpc_mpc
from es_hpc_mpc import DEFAULT
from es_hpc_mpc.dynamics.spatial import dynamics_omega
from es_hpc_mpc.geometry import R_of, qmul
from es_hpc_mpc.sensors import IMUModel, ADIS16448
print("GATE2 OK | casadi", casadi.__version__, "| mujoco", mujoco.__version__,
      "| es_hpc_mpc mQ", DEFAULT.mQ, "| dynamics_omega", type(dynamics_omega(DEFAULT)).__name__)
