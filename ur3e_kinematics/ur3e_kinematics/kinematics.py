"""UR3e kinematics: DH parameters, forward kinematics (FK) and inverse kinematics (IK).

The DH table, fk(), pose_error() and ik() are reused from Rishi Mehta's
ur3e_curve_tracer example (ur3e_curve_tracer/trace_curve.py,
https://github.com/rishimehta17/Project_2_Example_ur3e_curve_tracer), so that the
project validates the same implementation it runs on the robot. Additions here:

* ik() can also return how many iterations it used and whether it converged
  (the algorithm and its constants are unchanged);
* fk_frames() returns every DH frame 0..6 (used for the frame-assignment figure);
* fk_positions_batch() evaluates FK for many configurations at once (workspace study);
* position / rotation error helpers in mm and degrees;
* the Robotiq Hand-E tool offset (T_TOOL0_TCP) with fk_tcp() and ik_tcp_checked().

Frames: the DH chain goes from the ROS-Industrial frame ``base`` to ``tool0``.
ROS also has ``base_link``, which is ``base`` rotated 180 deg about z.
Units: metres and radians.
"""

import numpy as np

JOINT_NAMES = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
               'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']

# Standard (distal) DH parameters of the UR3e, joint 1 first.
D = np.array([0.15185, 0.0, 0.0, 0.13105, 0.08535, 0.0921])          # d_i     [m]
A = np.array([0.0, -0.24355, -0.2132, 0.0, 0.0, 0.0])                # a_i     [m]
ALPHA = np.array([np.pi / 2, 0.0, 0.0, np.pi / 2, -np.pi / 2, 0.0])  # alpha_i [rad]

# Joint limits from the UR3e URDF (ur_description): elbow +-pi, all others +-2*pi.
Q_MIN = np.array([-2 * np.pi, -2 * np.pi, -np.pi, -2 * np.pi, -2 * np.pi, -2 * np.pi])
Q_MAX = -Q_MIN

# Start pose used by the curve tracer: forearm level, tool pointing straight down.
HOME = np.array([0.0, -1.57, 1.57, -1.57, -1.57, 0.0])

# Robotiq Hand-E tool offset, tool0 (flange) -> grasp TCP between the fingertips.
# Pure translation along the tool z-axis, no rotation. Values from the Hand-E ROS 2
# description (AGH-CEAI/robotiq_hande_description, urdf/robotiq_hande_gripper.xacro):
# UR coupling 11.0 mm + gripper body 99.0 mm + fingers to TCP 46.5 mm. Cross-checked
# against the Robotiq Hand-E manual, sect. 6 (body height 100.5 mm without fingertips,
# 0-50 mm stroke, 1.07 kg with coupling). Override if Part B's model differs.
HANDE_COUPLING_Z = 0.011
HANDE_BODY_Z = 0.099
HANDE_FINGER_TCP_Z = 0.0465
HANDE_TCP_Z = HANDE_COUPLING_Z + HANDE_BODY_Z + HANDE_FINGER_TCP_Z   # 0.1565 m
T_TOOL0_TCP = np.eye(4)
T_TOOL0_TCP[2, 3] = HANDE_TCP_Z


def dh_matrix(theta, d, a, alpha):
    """Standard DH transform of one joint: Rot_z(theta) Trans_z(d) Trans_x(a) Rot_x(alpha)."""
    ct, st, ca, sa = np.cos(theta), np.sin(theta), np.cos(alpha), np.sin(alpha)
    return np.array([[ct, -st * ca, st * sa, a * ct],
                     [st, ct * ca, -ct * sa, a * st],
                     [0.0, sa, ca, d],
                     [0.0, 0.0, 0.0, 1.0]])


def fk(q):
    """Forward kinematics: 6 joint angles -> 4x4 pose of tool0 in base (Rishi's fk)."""
    T = np.eye(4)
    for qi, d, a, al in zip(q, D, A, ALPHA):
        T = T @ dh_matrix(qi, d, a, al)
    return T


def fk_frames(q):
    """All DH frames: list [T_0^0, T_0^1, ..., T_0^6] (7 matrices)."""
    frames = [np.eye(4)]
    for qi, d, a, al in zip(q, D, A, ALPHA):
        frames.append(frames[-1] @ dh_matrix(qi, d, a, al))
    return frames


def fk_positions_batch(Q):
    """Tool positions for many configurations at once. Q: (N, 6) -> (N, 3)."""
    Q = np.atleast_2d(Q)
    n = Q.shape[0]
    T = np.tile(np.eye(4), (n, 1, 1))
    for i in range(6):
        ct, st = np.cos(Q[:, i]), np.sin(Q[:, i])
        ca, sa = np.cos(ALPHA[i]), np.sin(ALPHA[i])
        Ti = np.zeros((n, 4, 4))
        Ti[:, 0, 0], Ti[:, 0, 1], Ti[:, 0, 2], Ti[:, 0, 3] = ct, -st * ca, st * sa, A[i] * ct
        Ti[:, 1, 0], Ti[:, 1, 1], Ti[:, 1, 2], Ti[:, 1, 3] = st, ct * ca, -ct * sa, A[i] * st
        Ti[:, 2, 1], Ti[:, 2, 2], Ti[:, 2, 3] = sa, ca, D[i]
        Ti[:, 3, 3] = 1.0
        T = T @ Ti
    return T[:, :3, 3]


def pose_error(T, T_goal):
    """6-vector [dp (3), dr (3)] from pose T towards T_goal (Rishi's error()).

    The rotation part is half the sum of the cross products of matching axes: a small
    rotation vector that turns T towards T_goal (accurate for small errors).
    """
    dp = T_goal[:3, 3] - T[:3, 3]
    dr = 0.5 * sum(np.cross(T[:3, i], T_goal[:3, i]) for i in range(3))
    return np.concatenate([dp, dr])


def position_error_mm(T, T_goal):
    """Distance between the two tool positions [mm]."""
    return 1000.0 * np.linalg.norm(T_goal[:3, 3] - T[:3, 3])


def rotation_error_deg(T, T_goal):
    """Angle of the rotation that turns T into T_goal [deg] (exact, any size)."""
    R = T[:3, :3].T @ T_goal[:3, :3]
    c = np.clip((np.trace(R) - 1.0) / 2.0, -1.0, 1.0)
    return np.degrees(np.arccos(c))


def ik(T_goal, q0, tol=1e-6, max_iter=100, return_info=False):
    """Numerical IK (Rishi's ik): damped least squares, starting from q0.

    Each step: e = pose error, J = numerical Jacobian (finite differences, 1e-6 rad),
    dq = J^T (J J^T + lambda^2 I)^-1 e with lambda = 0.01. Stops when |e| < tol.
    Starting from the previous solution keeps the arm on the same configuration branch.

    With return_info=True also returns a dict: iterations, converged, error_norm.
    """
    q = np.array(q0, dtype=float)
    it, converged = 0, False
    for it in range(1, max_iter + 1):
        e = pose_error(fk(q), T_goal)
        if np.linalg.norm(e) < tol:
            converged = True
            it -= 1                      # this pass only checked, no step taken
            break
        J = np.zeros((6, 6))
        for j in range(6):
            dq = np.zeros(6)
            dq[j] = 1e-6
            J[:, j] = pose_error(fk(q), fk(q + dq)) / 1e-6
        q += J.T @ np.linalg.solve(J @ J.T + 1e-4 * np.eye(6), e)
    if not converged:
        converged = np.linalg.norm(pose_error(fk(q), T_goal)) < tol
    if return_info:
        return q, {'iterations': it, 'converged': bool(converged),
                   'error_norm': float(np.linalg.norm(pose_error(fk(q), T_goal)))}
    return q


def geometric_jacobian(q):
    """6x6 geometric Jacobian [v; w] of tool0 in base, from the DH frames."""
    frames = fk_frames(q)
    p_e = frames[-1][:3, 3]
    J = np.zeros((6, 6))
    for i in range(6):
        z, p = frames[i][:3, 2], frames[i][:3, 3]
        J[:3, i] = np.cross(z, p_e - p)
        J[3:, i] = z
    return J


def wrap(q):
    """Wrap angles to [-pi, pi)."""
    return (np.asarray(q) + np.pi) % (2 * np.pi) - np.pi


def within_limits(q):
    """True if every joint angle is inside the URDF limits."""
    q = np.asarray(q)
    return bool(np.all(q >= Q_MIN - 1e-9) and np.all(q <= Q_MAX + 1e-9))


def azimuth_seed(p, base=HOME):
    """IK seed for a target at position p: `base` with q1 turned towards p.

    ik() only walks downhill from its seed, and the original code neither wraps angles nor
    respects limits, so a far seed can return e.g. q3 = 428 deg. Turning the base joint to
    the target's direction first keeps the solution close to the familiar HOME branch.
    """
    p_home = fk(base)[:3, 3]
    q = np.array(base, dtype=float)
    q[0] += np.arctan2(p[1], p[0]) - np.arctan2(p_home[1], p_home[0])
    q[0] = wrap(q[0])
    return q


def ik_checked(T_goal, q0, tol=1e-6):
    """ik() + angle wrapping + convergence and joint-limit check.

    Returns (q, ok, info). Wrapping by 2*pi does not change the pose. ok is False when the
    solver did not converge (e.g. unreachable target) or a joint is outside its limits:
    the caller must not send such a q to the robot.
    """
    q, info = ik(T_goal, q0, tol=tol, return_info=True)
    q = wrap(q)
    info['within_limits'] = within_limits(q)
    return q, info['converged'] and info['within_limits'], info


def fk_tcp(q, T_tool=T_TOOL0_TCP):
    """Pose of the gripper TCP in `base`: fk(q) followed by the fixed tool offset."""
    return fk(q) @ T_tool


def tcp_goal_to_flange(T_tcp_goal, T_tool=T_TOOL0_TCP):
    """Flange (tool0) goal that puts the TCP at T_tcp_goal: T_tcp_goal * inv(T_tool)."""
    return T_tcp_goal @ np.linalg.inv(T_tool)


def ik_tcp_checked(T_tcp_goal, q0=None, T_tool=T_TOOL0_TCP, tol=1e-6):
    """ik_checked() for a TCP goal. Without q0 the seed is azimuth_seed() of the flange goal."""
    T_flange = tcp_goal_to_flange(T_tcp_goal, T_tool)
    if q0 is None:
        q0 = azimuth_seed(T_flange[:3, 3])
    return ik_checked(T_flange, q0, tol=tol)


# ---------------------------------------------------------------------------
# Own IK: resolved-rate (velocity-level) IK with the analytic geometric Jacobian.
# Unlike ik() above (Rishi's position solver with a finite-difference Jacobian), this is
# the method of HW1/2: the desired tool velocity is mapped to joint velocities through
# J^-1 and integrated in time. A proportional feedback term on the pose error (closed-loop
# IK, CLIK) removes the drift that pure integration accumulates.
# ---------------------------------------------------------------------------

def skew(v):
    """3x3 matrix [v]x with [v]x w = v x w."""
    return np.array([[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]])


def geometric_jacobian_tcp(q, T_tool=T_TOOL0_TCP):
    """6x6 geometric Jacobian [v; w] of a tool point rigidly attached to tool0.

    Column i (revolute joint about z_{i-1} through o_{i-1}):
        J_v,i = z_{i-1} x (o_tcp - o_{i-1}),   J_w,i = z_{i-1}.
    Equivalent to moving the tool0 Jacobian to the TCP: v_tcp = v_6 + w x r, r = o_tcp - o_6.
    """
    frames = fk_frames(q)
    p_tcp = (frames[-1] @ T_tool)[:3, 3]
    J = np.zeros((6, 6))
    for i in range(6):
        z, p = frames[i][:3, 2], frames[i][:3, 3]
        J[:3, i] = np.cross(z, p_tcp - p)
        J[3:, i] = z
    return J


def damped_pinv(J, lam=1e-3):
    """J^T (J J^T + lam^2 I)^-1: equals J^-1 away from singularities, stays bounded near them."""
    return J.T @ np.linalg.inv(J @ J.T + lam ** 2 * np.eye(J.shape[0]))


def resolved_rate_ik(q0, pose_des, twist_des, t, K=5.0, T_tool=T_TOOL0_TCP, lam=1e-3):
    """Track a tool trajectory with q_dot = J^+ (twist_des + K * e), Euler-integrated.

    q0        start configuration (should put the tool on pose_des(t[0]))
    pose_des  t -> 4x4 desired TCP pose in base
    twist_des t -> 6-vector desired TCP velocity [v (m/s); w (rad/s)] in base
    t         time stamps [s], uniform step
    K         feedback gain [1/s]; K = 0 is pure open-loop integration of J^-1 x_dot
    Returns q (N,6), q_dot (N,6), pose error (N,6) = [dp, dr] at each sample, cond(J) (N,).
    """
    dt = t[1] - t[0]
    q = np.array(q0, dtype=float)
    Q, QD, E, C = [], [], [], []
    for tk in t:
        T = fk(q) @ T_tool
        e = pose_error(T, pose_des(tk))
        J = geometric_jacobian_tcp(q, T_tool)
        qd = damped_pinv(J, lam) @ (twist_des(tk) + K * e)
        Q.append(q.copy())
        QD.append(qd)
        E.append(e)
        C.append(np.linalg.cond(J))
        q = q + qd * dt
    return np.array(Q), np.array(QD), np.array(E), np.array(C)
