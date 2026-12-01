"""Offline tests (no ROS): waypoints are reachable, trajectories are smooth and safe."""

import copy

import numpy as np
import pytest
from ur3e_kinematics.kinematics import HOME, fk_tcp, ik_tcp_checked, position_error_mm

from ur3e_pick_place.gripper import StubGripper
from ur3e_pick_place.grasp_poses import WAYPOINT_NAMES, load_config, normalize_yaw, waypoints
from ur3e_pick_place.planner import (UR_SIM_START, PlanError, joint_segment, plan_pick_place,
                                     quintic)

CFG = load_config()


def with_positions(pick, place):
    cfg = copy.deepcopy(CFG)
    cfg['instrument'].update(x=pick[0], y=pick[1], yaw=pick[2])
    cfg['place'].update(x=place[0], y=place[1], yaw=place[2])
    return cfg


def test_waypoints_point_down_and_ordered():
    wp = waypoints(CFG)
    assert list(wp) == WAYPOINT_NAMES
    for T in wp.values():
        assert np.allclose(T[:3, 2], [0, 0, -1], atol=1e-9)     # tool z straight down
    assert wp['grasp'][2, 3] == pytest.approx(CFG['table_z'] + CFG['grasp_height'])
    assert wp['lift'][2, 3] == pytest.approx(CFG['table_z'] + CFG['transit_height'])


def test_normalize_yaw():
    assert normalize_yaw(90) == -90
    assert normalize_yaw(100) == pytest.approx(-80)
    assert normalize_yaw(-100) == pytest.approx(80)
    assert normalize_yaw(30) == 30


# Grid of instrument positions on the table (base frame), up to 0.42 m from the base axis.
# Top-down poses at transit height 0.20 m reach only ~0.45 m, so stay inside that.
GRID = [(x, y, yaw) for x in (-0.36, -0.28, -0.20) for y in (-0.22, -0.12, 0.15)
        for yaw in (0, 45, -60)]


@pytest.mark.parametrize('pick', GRID)
def test_every_waypoint_reachable(pick):
    cfg = with_positions(pick, (-0.20, 0.22, 30))
    for name, T in waypoints(cfg).items():
        q, ok, info = ik_tcp_checked(T)
        assert ok, f'{name}: {info}'
        assert position_error_mm(fk_tcp(q), T) < 0.01


@pytest.mark.parametrize('pick', GRID[::3])
def test_full_plan_is_smooth(pick):
    cfg = with_positions(pick, (-0.20, 0.22, 30))
    segs = plan_pick_place(cfg, np.array(UR_SIM_START))
    assert [s.gripper_after for s in segs].count('close') == 1
    assert [s.gripper_after for s in segs].count('open') == 1
    for a, b in zip(segs, segs[1:]):
        assert np.allclose(a.q[-1], b.q[0])                        # segments join up
    for s in segs:
        step = np.degrees(np.max(np.abs(np.diff(s.q, axis=0))))
        assert step <= cfg['max_joint_step_deg']
        assert np.abs(s.qd).max() < 1.5                             # rad/s, well under UR limits
        assert np.allclose(s.qd[0], 0) and np.allclose(s.qd[-1], 0)
    assert np.allclose(segs[-1].q[-1], HOME, atol=1e-9)


def test_cartesian_moves_are_vertical_lines():
    segs = {s.name: s for s in plan_pick_place(CFG)}
    for name in ('approach', 'lift', 'lower', 'retreat'):
        p = np.array([fk_tcp(q)[:3, 3] for q in segs[name].q])
        assert np.max(np.abs(p[:, :2] - p[0, :2])) < 1e-4, name   # x, y constant (< 0.1 mm)


def test_transit_stays_above_table():
    for s in plan_pick_place(CFG, np.array(UR_SIM_START)):
        if s.kind == 'joint':
            z = np.array([fk_tcp(q)[2, 3] for q in s.q])
            assert z.min() > CFG['table_z'] + 0.05, s.name


def test_unreachable_target_raises():
    cfg = with_positions((-0.80, 0.0, 0), (-0.20, 0.22, 30))
    with pytest.raises(PlanError):
        plan_pick_place(cfg)


def test_quintic_and_joint_segment():
    t, s, sd = quintic(11, 2.0)
    assert s[0] == 0 and s[-1] == pytest.approx(1) and sd[0] == 0 and sd[-1] == pytest.approx(0)
    seg = joint_segment('x', np.zeros(6), np.full(6, np.pi), 2.0, 5, max_step_deg=5.0)
    assert np.degrees(np.max(np.abs(np.diff(seg.q, axis=0)))) <= 5.0


def test_stub_gripper_records_events():
    g = StubGripper(wait=0.0, log=lambda *_: None)
    assert not g.is_closed()
    g.close()
    assert g.is_closed()
    g.open()
    assert [e for _, e in g.events] == ['closed', 'open']
