"""Quaternion / rotation identities and NumPy<->CasADi parity."""
import numpy as np
import casadi as ca

from es_hpc_mpc.geometry import qmul, R_of, yaw_of, qmul_ca, R_of_ca, yaw_of_ca

Q = np.array([0.3, -0.2, 0.5, 0.1])
Q = Q / np.linalg.norm(Q)


def test_qmul_identity():
    ident = np.array([1.0, 0, 0, 0])
    assert np.allclose(qmul(Q, ident), Q)
    assert np.allclose(qmul(ident, Q), Q)


def test_R_of_orthonormal():
    R = R_of(Q)
    assert np.allclose(R @ R.T, np.eye(3), atol=1e-12)
    assert abs(np.linalg.det(R) - 1.0) < 1e-12


def test_casadi_numpy_parity():
    Rc = np.array(R_of_ca(ca.DM(Q)))
    assert np.allclose(Rc, R_of(Q), atol=1e-12)
    qc = np.array(qmul_ca(ca.DM(Q), ca.DM(Q))).flatten()
    assert np.allclose(qc, qmul(Q, Q), atol=1e-12)
    assert abs(float(yaw_of_ca(ca.DM(Q))) - yaw_of(Q)) < 1e-12
