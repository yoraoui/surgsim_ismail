"""Tests unitaires du modèle géométrique (lancer : colcon test --packages-select surgsim_teleop)."""
import numpy as np
import pytest

from surgsim_teleop.filters import LowPass, deadband, saturate_norm
from surgsim_teleop.kinematics import RcmArm


@pytest.fixture
def arm():
    return RcmArm()


def test_home_is_below_rcm(arm):
    p = arm.wrist_position([0.0, 0.0, 0.1])
    assert np.allclose(p, arm.rcm + [0, 0, -0.1])


@pytest.mark.parametrize('q', [[0.2, -0.3, 0.12], [-0.5, 0.4, 0.2], [0.0, 0.7, 0.05]])
def test_ik_inverts_fk(arm, q):
    q_back = arm.inverse(arm.wrist_position(q))
    assert np.allclose(q_back, q, atol=1e-9)


def test_rcm_constraint(arm):
    """L'axe de l'instrument passe toujours par le RCM (contrainte du trocart)."""
    rng = np.random.default_rng(0)
    for _ in range(50):
        q = rng.uniform([-0.8, -0.8, 0.02], [0.8, 0.8, 0.25])
        w = arm.wrist_position(q)
        d = arm.shaft_direction(q[0], q[1])
        assert np.allclose(np.cross(w - arm.rcm, d), 0.0, atol=1e-12)


def test_clamping_flags_unreachable(arm):
    q, p_ok, sat = arm.inverse_clamped(arm.rcm + [0.0, 0.0, -0.5])
    assert sat and q[2] == pytest.approx(0.25)
    assert np.linalg.norm(p_ok - arm.rcm) == pytest.approx(0.25)


def test_tip_follows_wrist_when_straight(arm):
    q = [0.1, 0.2, 0.15, 0.0, 0.0]
    d = arm.shaft_direction(0.1, 0.2)
    assert np.allclose(arm.tip_position(q), arm.wrist_position(q) + arm.tip_length * d)


def test_filters():
    f = LowPass(5.0)
    y = None
    for _ in range(2000):
        y = f([1.0, 0.0, 0.0], 0.001)
    assert y[0] == pytest.approx(1.0, abs=1e-3)
    assert np.linalg.norm(saturate_norm(np.array([3.0, 4.0, 0.0]), 1.0)) == pytest.approx(1.0)
    assert np.allclose(deadband(np.array([0.01, 0, 0]), 0.05), 0.0)
