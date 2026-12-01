"""Own IK: Jacobian (resolved-rate) inverse kinematics and its validation.

Method (same idea as HW1/2): choose the tool path x_d(t), differentiate it to get the
required tool velocity x_dot_d(t), and map that to joint velocities with the inverse of
the geometric Jacobian, q_dot = J^-1(q) x_dot_d, then integrate q in time. The tool point
is the Robotiq Hand-E TCP (156.5 mm below the flange), so the gripper itself follows the path.

Parts
1  The Jacobian: column formula, the matrix at HOME (tool0 and Hand-E TCP), and a check
   of the analytic Jacobian against finite differences of the FK at random configurations.
2  Trajectory: a horizontal circle (r = 5 cm, one turn in 8 s) with the gripper pointing
   straight down, tracked twice:
     open loop    q_dot = J^-1 x_dot_d                (pure integration, drifts)
     closed loop  q_dot = J^-1 (x_dot_d + K e), K = 5   (CLIK, drift corrected)
   Every commanded configuration is judged with the independent URDF FK.

Outputs (in --out, default docs/part_a): data/jacobian.md, data/velocity_ik_trajectory.csv,
data/velocity_ik_summary.txt, figures/velocity_ik_circle.png

Run:  ros2 run ur3e_kinematics velocity_ik   (or python3 -m ur3e_kinematics.velocity_ik)
"""

import csv

import matplotlib.pyplot as plt
import numpy as np

from .common import BLUE, INK, INK2, ORANGE, SERIES, parse_out_dir, style, urdf_path
from .kinematics import (HOME, JOINT_NAMES, T_TOOL0_TCP, azimuth_seed, fk, fk_tcp,
                         geometric_jacobian, geometric_jacobian_tcp, ik_tcp_checked,
                         pose_error, position_error_mm, resolved_rate_ik, rotation_error_deg)
from .urdf_fk import UrdfModel

RADIUS = 0.05           # circle radius [m]
PERIOD = 8.0            # one turn [s]
DT = 0.01               # integration step [s] (100 Hz, a typical controller rate)
K_GAIN = 5.0            # CLIK feedback gain [1/s]
N_CHECK = 500
SEED = 662


def numeric_jacobian(q, T_tool):
    J, h = np.zeros((6, 6)), 1e-7
    T0 = fk(q) @ T_tool
    for j in range(6):
        dq = np.zeros(6)
        dq[j] = h
        J[:, j] = pose_error(T0, fk(q + dq) @ T_tool) / h
    return J


def matrix_md(M, fmt='{:8.4f}'):
    rows = [' & '.join(fmt.format(v) for v in r) for r in M]
    return '$$\n\\begin{bmatrix}\n' + ' \\\\\n'.join(rows) + '\n\\end{bmatrix}\n$$'


def jacobian_part(out):
    rng = np.random.default_rng(SEED)
    diffs = [np.abs(geometric_jacobian_tcp(q) - numeric_jacobian(q, T_TOOL0_TCP)).max()
             for q in rng.uniform(-np.pi, np.pi, size=(N_CHECK, 6))]
    J0, Jt = geometric_jacobian(HOME), geometric_jacobian_tcp(HOME)
    text = [
        '# Geometric Jacobian of the UR3e',
        '',
        'All six joints are revolute. With $z_{i-1}$ and $o_{i-1}$ the z-axis and origin of DH frame',
        '$i-1$ (from $T^0_{i-1}$) and $o_e$ the tool point, column $i$ is',
        '',
        '$$J_i = \\begin{bmatrix} z_{i-1} \\times (o_e - o_{i-1}) \\\\ z_{i-1} \\end{bmatrix},'
        '\\qquad \\begin{bmatrix} v \\\\ \\omega \\end{bmatrix} = J(q)\\,\\dot q .$$',
        '',
        'Rows 1-3 give the linear velocity of the tool point, rows 4-6 its angular velocity, both in `base`.',
        '',
        f'## J at HOME = {np.round(np.degrees(HOME), 1).tolist()} deg, tool point = tool0 (flange)',
        '', matrix_md(J0), '',
        '## J at HOME, tool point = Robotiq Hand-E TCP (156.5 mm along tool z)',
        '', matrix_md(Jt), '',
        'Only the linear rows change: $J_{v,TCP} = J_{v,6} - [r]_\\times J_\\omega$ with $r = o_{TCP} - o_6$.',
        f'At HOME: det J = {np.linalg.det(Jt):.3e}, cond(J) = {np.linalg.cond(Jt):.1f} (far from singular).',
        '',
        f'## Check: analytic J vs finite differences of the FK, {N_CHECK} random configurations',
        '', f'max |J_analytic - J_numeric| = {max(diffs):.2e} (step 1e-7 rad), '
        f'median {np.median(diffs):.2e}.', '']
    (out / 'data' / 'jacobian.md').write_text('\n'.join(text))
    return max(diffs), np.linalg.cond(Jt)


def circle(center):
    """Desired TCP pose and twist on a horizontal circle, gripper pointing down."""
    w = 2 * np.pi / PERIOD
    R_down = fk_tcp(HOME)[:3, :3]

    def pose(t):
        T = np.eye(4)
        T[:3, :3] = R_down
        T[:3, 3] = center + RADIUS * np.array([np.cos(w * t), np.sin(w * t), 0.0])
        return T

    def twist(t):
        return np.array([-RADIUS * w * np.sin(w * t), RADIUS * w * np.cos(w * t), 0, 0, 0, 0])

    return pose, twist


def main():
    out = parse_out_dir(__doc__)
    style()
    model = UrdfModel(urdf_path())
    jmax, cond_home = jacobian_part(out)

    center = fk_tcp(HOME)[:3, 3]
    pose_des, twist_des = circle(center)
    q0, ok, _ = ik_tcp_checked(pose_des(0.0), azimuth_seed(pose_des(0.0)[:3, 3]))
    assert ok, 'no start configuration'
    t = np.arange(0.0, PERIOD + DT / 2, DT)

    runs = {}
    for name, K in (('open loop', 0.0), ('closed loop', K_GAIN)):
        Q, QD, E, C = resolved_rate_ik(q0, pose_des, twist_des, t, K=K)
        # independent check: URDF FK of every commanded configuration vs the desired pose
        pe = np.array([position_error_mm(
            model.transform('base', 'tool0', dict(zip(JOINT_NAMES, q))) @ T_TOOL0_TCP,
            pose_des(tk)) for q, tk in zip(Q, t)])
        re = np.array([rotation_error_deg(fk_tcp(q), pose_des(tk)) for q, tk in zip(Q, t)])
        P = np.array([fk_tcp(q)[:3, 3] for q in Q])
        runs[name] = dict(K=K, Q=Q, QD=QD, C=C, pe=pe, re=re, P=P)

    cl = runs['closed loop']
    with open(out / 'data' / 'velocity_ik_trajectory.csv', 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t [s]'] + [f'q{i} [rad]' for i in range(1, 7)] +
                   [f'q{i}_dot [rad/s]' for i in range(1, 7)] +
                   ['pos_err closed [mm]', 'pos_err open [mm]', 'cond(J)'])
        for k in range(len(t)):
            w.writerow([round(t[k], 3), *np.round(cl['Q'][k], 6), *np.round(cl['QD'][k], 6),
                        f"{cl['pe'][k]:.3e}", f"{runs['open loop']['pe'][k]:.3e}", f"{cl['C'][k]:.1f}"])

    lines = ['Own IK: resolved-rate (Jacobian) IK, tool point = Hand-E TCP',
             f'Jacobian check: max |J_analytic - J_numeric| = {jmax:.2e} over {N_CHECK} configurations; '
             f'cond(J) at HOME = {cond_home:.1f}',
             f'Path: horizontal circle r = {RADIUS * 1000:.0f} mm around the HOME TCP '
             f'{np.round(center, 4).tolist()} m, one turn in {PERIOD:.0f} s, '
             f'tool speed {RADIUS * 2 * np.pi / PERIOD * 1000:.1f} mm/s, gripper pointing down',
             f'Integration: Euler, dt = {DT} s ({len(t)} steps); errors from the independent URDF FK', '']
    for name, r in runs.items():
        lines.append(f'{name} (K = {r["K"]:g} 1/s): position error max {r["pe"].max():.3e} mm, '
                     f'final {r["pe"][-1]:.3e} mm; orientation error max {r["re"].max():.3e} deg; '
                     f'|q_dot| max {np.degrees(np.abs(r["QD"]).max()):.2f} deg/s; '
                     f'cond(J) {r["C"].min():.1f} .. {r["C"].max():.1f}')
    summary = '\n'.join(lines) + '\n'
    (out / 'data' / 'velocity_ik_summary.txt').write_text(summary)
    print(summary)

    # Figure: path, error, joint angles, joint velocities.
    fig, axes = plt.subplots(2, 2, figsize=(12, 8.4))
    ax = axes[0, 0]
    Pd = np.array([pose_des(tk)[:3, 3] for tk in t])
    ax.plot(Pd[:, 0], Pd[:, 1], color=INK2, lw=6, alpha=0.25, label='desired path')
    ax.plot(runs['open loop']['P'][:, 0], runs['open loop']['P'][:, 1], color=ORANGE,
            ls='--', label='open loop (K = 0)')
    ax.plot(cl['P'][:, 0], cl['P'][:, 1], color=BLUE, label=f'closed loop (K = {K_GAIN:g})')
    ax.plot(*Pd[0, :2], 'o', color=INK, ms=6)
    ax.annotate('start', Pd[0, :2], xytext=(8, -4), textcoords='offset points', color=INK, fontsize=9)
    ax.set_aspect('equal')
    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')
    ax.set_title('TCP path seen from above (z constant, gripper down)')
    ax.legend(fontsize=8, loc='center')

    ax = axes[0, 1]
    for name, color, ls in (('open loop', ORANGE, '--'), ('closed loop', BLUE, '-')):
        ax.semilogy(t, np.maximum(runs[name]['pe'] * 1000, 1e-6), color=color, ls=ls, label=name)
    ax.set_xlabel('time [s]')
    ax.set_ylabel('position error [µm], log scale')
    ax.set_title('Tracking error, measured with the URDF FK')
    ax.legend(fontsize=8)

    ax = axes[1, 0]
    for j in range(6):
        ax.plot(t, np.degrees(cl['Q'][:, j]), color=SERIES[j] if j < 5 else INK2,
                ls='--' if j == 5 else '-', label=f'q{j + 1}')
    ax.set_xlabel('time [s]')
    ax.set_ylabel('joint angle [deg]')
    ax.set_title('Joint angles (closed loop); q1 and q6 overlap')
    ax.legend(fontsize=8, loc='center left', bbox_to_anchor=(1.0, 0.5))

    ax = axes[1, 1]
    for j in range(6):
        ax.plot(t, np.degrees(cl['QD'][:, j]), color=SERIES[j] if j < 5 else INK2,
                ls='--' if j == 5 else '-', label=f'q{j + 1}')
    ax.set_xlabel('time [s]')
    ax.set_ylabel('joint velocity [deg/s]')
    ax.set_title(r'Joint velocities $\dot q = J^{-1}(\dot x_d + K e)$; q1 and q6 overlap')
    ax.legend(fontsize=8, loc='center left', bbox_to_anchor=(1.0, 0.5))
    fig.suptitle('Own Jacobian IK: Hand-E TCP draws a 10 cm circle in 8 s', y=1.0)
    fig.tight_layout()
    fig.savefig(out / 'figures' / 'velocity_ik_circle.png')
    plt.close(fig)


if __name__ == '__main__':
    main()
