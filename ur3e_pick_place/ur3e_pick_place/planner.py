"""Waypoints -> timed joint trajectories (no ROS, NumPy only).

Two kinds of segment:
  joint      transit moves; joint-space interpolation between two IK solutions
  cartesian  approach / depart moves near the instrument; the TCP follows a straight line,
             every point solved with Part A's ik_tcp_checked() seeded from the previous one

Both use quintic time scaling s(t), so velocity and acceleration are zero at both ends of
each segment (the robot stops at every waypoint, where the gripper may act).
"""

from dataclasses import dataclass, field

import numpy as np
from ur3e_kinematics.kinematics import (HOME, azimuth_seed, fk_tcp, ik_tcp_checked,
                                        position_error_mm, rotation_error_deg, tcp_goal_to_flange,
                                        within_limits, wrap)

from .grasp_poses import waypoints


# Joint angles the UR Gazebo sim (ur_simulation_gz) starts in [rad].
UR_SIM_START = [0.0, -1.57, 0.0, -1.57, 0.0, 0.0]


class PlanError(RuntimeError):
    """The task cannot be planned safely (IK failure, joint jump, joint limit)."""


@dataclass
class Segment:
    name: str
    kind: str                      # 'joint' or 'cartesian'
    t: np.ndarray                  # (n,) time from segment start [s], t[0] = 0
    q: np.ndarray                  # (n, 6) joint positions [rad], q[0] = segment start
    qd: np.ndarray                 # (n, 6) joint velocities [rad/s]
    gripper_after: str = None      # 'open' / 'close' / None: gripper action once the arm stops
    goal: np.ndarray = field(default=None, repr=False)   # 4x4 TCP goal of the end point, if any

    @property
    def duration(self):
        return float(self.t[-1])


def quintic(n, duration):
    """Times t, path parameter s(t) in [0, 1] and ds/dt for n points (rest-to-rest)."""
    t = np.linspace(0.0, duration, n)
    tau = t / duration
    s = 10 * tau**3 - 15 * tau**4 + 6 * tau**5
    sd = (30 * tau**2 - 60 * tau**3 + 30 * tau**4) / duration
    return t, s, sd


def unwrap_to(q, q_ref):
    """Same pose as q, but each joint within pi of q_ref (no 2*pi jumps between points)."""
    return q_ref + wrap(np.asarray(q) - q_ref)


def joint_segment(name, q0, q1, duration, n, max_step_deg=None):
    """Joint-space move. With max_step_deg, adds points until no step exceeds half of it."""
    q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
    if max_step_deg:
        # the largest quintic step is 1.875x the average step
        span = np.degrees(np.max(np.abs(q1 - q0)))
        n = max(n, int(np.ceil(1.875 * span / (0.5 * max_step_deg))) + 1)
    t, s, sd = quintic(n, duration)
    q = q0 + np.outer(s, q1 - q0)
    qd = np.outer(sd, q1 - q0)
    return Segment(name, 'joint', t, q, qd)


def _so3_log(R):
    """Rotation vector of R."""
    cos = np.clip((np.trace(R) - 1) / 2, -1.0, 1.0)
    angle = np.arccos(cos)
    if angle < 1e-9:
        return np.zeros(3)
    w = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    return angle * w / (2 * np.sin(angle))


def _so3_exp(v):
    angle = np.linalg.norm(v)
    if angle < 1e-12:
        return np.eye(3)
    k = v / angle
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(angle) * K + (1 - np.cos(angle)) * K @ K


def interpolate_pose(T0, T1, s):
    """Straight line in position, constant-axis rotation, at path parameter s in [0, 1]."""
    T = np.eye(4)
    T[:3, 3] = T0[:3, 3] + s * (T1[:3, 3] - T0[:3, 3])
    T[:3, :3] = T0[:3, :3] @ _so3_exp(s * _so3_log(T0[:3, :3].T @ T1[:3, :3]))
    return T


def solve(T_tcp, q_seed, what):
    """Checked TCP IK, result unwrapped next to q_seed. Raises PlanError on failure."""
    q, ok, info = ik_tcp_checked(T_tcp, q_seed)
    if ok:
        q = unwrap_to(q, q_seed)
        ok = within_limits(q)
    if not ok:
        raise PlanError(f'IK failed for {what} at TCP {np.round(T_tcp[:3, 3], 4)}: {info}')
    return q


def cartesian_segment(name, T0, T1, q_start, duration, n):
    t, s, _ = quintic(n, duration)
    Q = [np.asarray(q_start, float)]
    for k in range(1, n):
        Q.append(solve(interpolate_pose(T0, T1, s[k]), Q[-1], f'{name} point {k}'))
    Q = np.array(Q)
    qd = np.gradient(Q, t, axis=0)
    qd[0] = qd[-1] = 0.0
    return Segment(name, 'cartesian', t, Q, qd, goal=T1)


def check_segment(seg, max_step_deg):
    steps = np.degrees(np.max(np.abs(np.diff(seg.q, axis=0)), axis=1))
    if steps.size and steps.max() > max_step_deg:
        k = int(np.argmax(steps))
        raise PlanError(f'{seg.name}: joint jump of {steps[k]:.2f} deg between points {k} and '
                        f'{k + 1} (limit {max_step_deg} deg)')
    for q in seg.q:
        if not within_limits(q):
            raise PlanError(f'{seg.name}: joint limit exceeded at q = {np.degrees(q).round(1)}')


def plan_pick_place(cfg, q_start=HOME):
    """Full cycle from q_start. Returns a list of Segments, executed in order.

    HOME -> pregrasp -> grasp [close] -> lift -> preplace -> place [open] -> retreat -> HOME.
    """
    dur, pts = cfg['durations'], cfg['points']
    nc = pts['cartesian']
    step = cfg['max_joint_step_deg']

    def jseg(name, q0, q1, duration):
        return joint_segment(name, q0, q1, duration, pts['joint'], step)
    q_start = np.asarray(q_start, float)
    q_home = unwrap_to(HOME, q_start)

    def seed_for(T, q_from):
        """q_from with the base joint turned towards the target (Part A's azimuth_seed)."""
        return azimuth_seed(tcp_goal_to_flange(T)[:3, 3], base=q_from)

    def best_flip(name, q_from, flip_other):
        """The yaw (or yaw + 180) whose IK solution is closest to q_from."""
        best = None
        for flip in (False, True):
            T = waypoints(cfg, flip, flip_other)[name] if name == 'pregrasp' else \
                waypoints(cfg, flip_other, flip)[name]
            try:
                q = solve(T, seed_for(T, q_from), name)
            except PlanError:
                continue
            cost = np.abs(q - q_from).sum()
            if best is None or cost < best[0]:
                best = (cost, flip, q)
        if best is None:
            raise PlanError(f'IK failed for {name} with both finger orientations')
        return best[1], best[2]

    segs = []
    segs.append(jseg('to_home', q_start, q_home, dur['home']))
    flip_pick, q_pre = best_flip('pregrasp', q_home, False)
    wp = waypoints(cfg, flip_pick, False)
    seg = jseg('to_pregrasp', q_home, q_pre, dur['transit'])
    seg.goal = wp['pregrasp']
    segs.append(seg)
    seg = cartesian_segment('approach', wp['pregrasp'], wp['grasp'], q_pre, dur['approach'], nc)
    seg.gripper_after = 'close'
    segs.append(seg)
    segs.append(cartesian_segment('lift', wp['grasp'], wp['lift'], segs[-1].q[-1],
                                  dur['depart'], nc))
    q_lift = segs[-1].q[-1]
    flip_place, q_preplace = best_flip('preplace', q_lift, flip_pick)
    wp = waypoints(cfg, flip_pick, flip_place)
    seg = jseg('transit', q_lift, q_preplace, dur['transit'])
    seg.goal = wp['preplace']
    segs.append(seg)
    seg = cartesian_segment('lower', wp['preplace'], wp['place'], q_preplace, dur['approach'], nc)
    seg.gripper_after = 'open'
    segs.append(seg)
    segs.append(cartesian_segment('retreat', wp['place'], wp['retreat'], segs[-1].q[-1],
                                  dur['depart'], nc))
    segs.append(jseg('return_home', segs[-1].q[-1], unwrap_to(HOME, segs[-1].q[-1]),
                     dur['transit']))

    for seg in segs:
        check_segment(seg, step)
        if seg.goal is not None:
            T = fk_tcp(seg.q[-1])
            if position_error_mm(T, seg.goal) > 0.1 or rotation_error_deg(T, seg.goal) > 0.05:
                raise PlanError(f'{seg.name}: end point misses its goal')
    return segs


def stack(segs):
    """Concatenate segments into one timeline: (t, q, names) for plotting and logging."""
    T, Q, names, t0 = [], [], [], 0.0
    for seg in segs:
        T.append(seg.t + t0)
        Q.append(seg.q)
        names += [seg.name] * len(seg.t)
        t0 += seg.duration
    return np.concatenate(T), np.vstack(Q), names
