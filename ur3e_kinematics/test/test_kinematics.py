"""Unit tests: DH FK agrees with the URDF tree, IK round trip, helper functions."""

from pathlib import Path

import numpy as np

from ur3e_kinematics.kinematics import (HOME, JOINT_NAMES, Q_MAX, Q_MIN, azimuth_seed, fk,
                                        fk_positions_batch, ik, ik_checked, position_error_mm,
                                        rotation_error_deg, within_limits)
from ur3e_kinematics.urdf_fk import UrdfModel

URDF = Path(__file__).resolve().parents[1] / 'data' / 'ur3e_enme480_gazebo.urdf'


def test_fk_matches_urdf():
    model = UrdfModel(URDF)
    rng = np.random.default_rng(1)
    for q in rng.uniform(Q_MIN, Q_MAX, size=(50, 6)):
        T_u = model.transform('base', 'tool0', dict(zip(JOINT_NAMES, q)))
        assert position_error_mm(fk(q), T_u) < 1e-6
        assert rotation_error_deg(fk(q), T_u) < 1e-4


def test_home_pose():
    p = fk(HOME)[:3, 3]
    assert np.allclose(p, [-0.29867, -0.13112, 0.30323], atol=1e-4)
    assert np.allclose(fk(HOME)[:3, 2], [0, 0, -1], atol=1e-3)     # tool points down


def test_batch_matches_single():
    rng = np.random.default_rng(2)
    Q = rng.uniform(Q_MIN, Q_MAX, size=(20, 6))
    P = fk_positions_batch(Q)
    for q, p in zip(Q, P):
        assert np.allclose(fk(q)[:3, 3], p, atol=1e-12)


def test_ik_round_trip_warm_start():
    rng = np.random.default_rng(3)
    q_true = np.radians([20, -80, 70, -90, -90, 10])
    T = fk(q_true)
    q, info = ik(T, q_true + rng.uniform(-0.2, 0.2, 6), return_info=True)
    assert info['converged']
    assert position_error_mm(fk(q), T) < 0.01
    assert rotation_error_deg(fk(q), T) < 0.01


def test_ik_checked_wraps_and_rejects_unreachable():
    T = fk(HOME)
    T[:3, 3] = [-0.75, -0.13, 0.30]                 # beyond reach
    _, ok, info = ik_checked(T, HOME)
    assert not ok and not info['converged']
    T_ok = fk(np.radians([-74, -91, 120, -119, -90, -104]))
    q, ok, _ = ik_checked(T_ok, azimuth_seed(T_ok[:3, 3]))
    assert ok and within_limits(q)


def test_hande_tcp_offset_and_ik():
    from ur3e_kinematics.kinematics import HANDE_TCP_Z, fk_tcp, ik_tcp_checked
    assert abs(HANDE_TCP_Z - 0.1565) < 1e-12
    p_flange = fk(HOME)[:3, 3]
    p_tcp = fk_tcp(HOME)[:3, 3]
    assert np.allclose(p_tcp, p_flange + [0, 0, -HANDE_TCP_Z], atol=1e-3)   # tool points down
    T_goal = fk_tcp(np.radians([-74, -91, 120, -119, -90, -104]))
    q, ok, _ = ik_tcp_checked(T_goal)
    assert ok
    assert position_error_mm(fk_tcp(q), T_goal) < 0.01
    assert rotation_error_deg(fk_tcp(q), T_goal) < 0.01


def test_analytic_jacobian_matches_finite_differences():
    from ur3e_kinematics.kinematics import fk_tcp, geometric_jacobian_tcp, pose_error
    rng = np.random.default_rng(4)
    for q in rng.uniform(-np.pi, np.pi, size=(30, 6)):
        J, N, h = geometric_jacobian_tcp(q), np.zeros((6, 6)), 1e-7
        for j in range(6):
            dq = np.zeros(6)
            dq[j] = h
            N[:, j] = pose_error(fk_tcp(q), fk_tcp(q + dq)) / h
        assert np.abs(J - N).max() < 1e-6


def test_resolved_rate_ik_tracks_a_line():
    from ur3e_kinematics.kinematics import fk_tcp, resolved_rate_ik
    T0 = fk_tcp(HOME)
    v = np.array([0.02, 0.0, -0.01])               # straight line, 2 cm/s in x, 1 cm/s down

    def pose(t):
        T = T0.copy()
        T[:3, 3] += v * t
        return T

    t = np.arange(0.0, 2.0, 0.01)
    Q, _, E, _ = resolved_rate_ik(HOME, pose, lambda t: np.r_[v, 0, 0, 0], t, K=5.0)
    assert position_error_mm(fk_tcp(Q[-1]), pose(t[-1])) < 0.05
    assert np.abs(E[:, 3:]).max() < 1e-5            # orientation held
