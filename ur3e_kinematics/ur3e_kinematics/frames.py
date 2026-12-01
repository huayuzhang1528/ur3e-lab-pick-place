"""Frame assignment and DH table of the UR3e.

Outputs (in --out, default docs/part_a):
  data/dh_table.csv, data/dh_table.md      DH parameters
  data/dh_matrices.md                      symbolic A_i matrices (LaTeX)
  data/frame_origins.csv                   origin of every DH frame at q = 0 and at HOME
  data/dh_vs_urdf_frames.csv               which URDF frame each DH frame coincides with
  figures/frame_assignment_zero.png        DH frames drawn on the arm at q = 0
  figures/frame_assignment_home.png        same at the HOME pose
  figures/joint_rotations.png              each joint axis z_{i-1} with its positive rotation direction

Run:  ros2 run ur3e_kinematics frames      (or: python3 -m ur3e_kinematics.frames)
"""

import csv

import matplotlib.pyplot as plt
import numpy as np

from .common import BLUE, INK, INK2, parse_out_dir, style, urdf_path
from .kinematics import A, ALPHA, D, HOME, JOINT_NAMES, fk_frames
from .urdf_fk import UrdfModel

AXIS_COLORS = ['#e34948', '#008300', BLUE]       # x, y, z  (robotics RGB convention)
URDF_LINKS = ['base', 'shoulder_link', 'upper_arm_link', 'forearm_link',
              'wrist_1_link', 'wrist_2_link', 'wrist_3_link', 'tool0', 'flange']


def write_dh_table(out):
    rows = [(i + 1, f'q{i + 1}', D[i], A[i], np.degrees(ALPHA[i]), JOINT_NAMES[i]) for i in range(6)]
    with open(out / 'data' / 'dh_table.csv', 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['i', 'theta_i', 'd_i [m]', 'a_i [m]', 'alpha_i [deg]', 'joint'])
        w.writerows(rows)
    md = ['| i | θᵢ | dᵢ [m] | aᵢ [m] | αᵢ [deg] | URDF joint |', '|---|---|---|---|---|---|']
    md += [f'| {i} | {t} | {d:.5f} | {a:.5f} | {al:+.0f} | `{j}` |' for i, t, d, a, al, j in rows]
    (out / 'data' / 'dh_table.md').write_text('\n'.join(md) + '\n')
    print('\n'.join(md))


def write_symbolic(out):
    """A_i = Rot_z(q_i) Trans_z(d_i) Trans_x(a_i) Rot_x(alpha_i), printed as LaTeX."""
    try:
        import sympy as sp
    except ImportError:
        print('sympy not installed: skipping symbolic matrices')
        return
    lines = ['# Symbolic DH transforms of the UR3e', '',
             r'$A_i = \mathrm{Rot}_z(\theta_i)\,\mathrm{Trans}_z(d_i)\,'
             r'\mathrm{Trans}_x(a_i)\,\mathrm{Rot}_x(\alpha_i)$, '
             r'$c_i=\cos\theta_i$, $s_i=\sin\theta_i$', '']
    for i in range(6):
        c, s = sp.symbols(f'c_{i + 1} s_{i + 1}')
        ca, sa = int(round(np.cos(ALPHA[i]))), int(round(np.sin(ALPHA[i])))
        d, a = sp.nsimplify(D[i]), sp.nsimplify(A[i])
        M = sp.Matrix([[c, -s * ca, s * sa, a * c], [s, c * ca, -c * sa, a * s],
                       [0, sa, ca, d], [0, 0, 0, 1]])
        lines += [f'$$A_{i + 1} = {sp.latex(M)}$$', '']
    lines += [r'$$T_0^6 = A_1 A_2 A_3 A_4 A_5 A_6$$', '']
    (out / 'data' / 'dh_matrices.md').write_text('\n'.join(lines))


def match_urdf_frames(out):
    """Relate each DH frame i to the URDF link that turns about the same axis.

    DH frame i (i = 0..5) has z_i along joint i+1. In the URDF that axis is the z-axis of
    the child link of joint i+1. The two frames must share the z *line*; they may differ by
    a shift along z (the DH convention lets the origin slide along z_i) and by a rotation
    about z, which must equal q_{i+1} (the URDF link already includes that joint's angle).
    """
    model = UrdfModel(urdf_path())
    q = np.array([0.3, -1.1, 0.9, -0.7, 1.2, 0.4])          # generic, non-singular pose
    jv = dict(zip(JOINT_NAMES, q))
    frames = fk_frames(q)
    links = URDF_LINKS[1:7] + ['wrist_3_link']               # child of joint i+1; frame 6
    rows = []
    for i, F in enumerate(frames):
        U = model.transform('base', links[i], jv)
        z = F[:3, 2]
        diff = U[:3, 3] - F[:3, 3]
        shift = 1000 * diff @ z                                       # along z [mm]
        off_axis = 1000 * np.linalg.norm(diff - (diff @ z) * z)      # must be 0 [mm]
        R = F[:3, :3].T @ U[:3, :3]
        ang = np.degrees(np.arctan2(R[1, 0], R[0, 0]))
        expected = np.degrees(q[i]) if i < 6 else 0.0      # q[i] is joint i+1's angle
        rows.append((i, links[i], f'{z @ U[:3, 2]:+.6f}', f'{off_axis:.2e}', f'{shift:+.2f}',
                     f'{ang:+.2f}', f'{expected:+.2f}'))
    head = ['DH frame', 'URDF link', 'z_DH . z_URDF', 'off-axis [mm]', 'shift along z [mm]',
            'rot about z [deg]', 'q_(i+1) [deg]']
    with open(out / 'data' / 'dh_vs_urdf_frames.csv', 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(head)
        w.writerows(rows)
    print(' | '.join(head))
    for r in rows:
        print(' | '.join(str(v) for v in r))


def draw(ax, q, title):
    frames = fk_frames(q)
    P = np.array([F[:3, 3] for F in frames])
    ax.plot(P[:, 0], P[:, 1], P[:, 2], '-', color=INK2, lw=3, alpha=0.55, zorder=1)
    ax.scatter(P[:, 0], P[:, 1], P[:, 2], s=28, color=INK, zorder=3)
    L = 0.05
    for i, F in enumerate(frames):
        o = F[:3, 3]
        for k in range(3):
            v = F[:3, k] * L
            ax.quiver(o[0], o[1], o[2], v[0], v[1], v[2], color=AXIS_COLORS[k], lw=1.8,
                      arrow_length_ratio=0.25)
        # label beside the origin, pushed away from the arm's centre so neighbours separate
        push = o - P.mean(axis=0)
        push = 0.03 * push / (np.linalg.norm(push) + 1e-9)
        ax.text(*(o + push + [0, 0, 0.012]), f'{{{i}}}', color=INK, fontsize=10,
                ha='center', fontweight='bold')
    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')
    ax.set_zlabel('z [m]')
    ax.set_title(title)
    lo, hi = P.min(axis=0) - 0.07, P.max(axis=0) + 0.07     # tight box, equal scale
    lo[2] = min(lo[2], 0.0)
    ax.set_xlim(lo[0], hi[0])
    ax.set_ylim(lo[1], hi[1])
    ax.set_zlim(lo[2], hi[2])
    ax.set_box_aspect(hi - lo)
    for k, name in enumerate('xyz'):
        ax.plot([], [], color=AXIS_COLORS[k], label=f'{name}-axis')
    ax.legend(loc='upper left', fontsize=8)


def draw_rotations(out):
    """Joint i turns about z_{i-1} through o_{i-1}; positive q_i is counter-clockwise when
    looking down z_{i-1} (right-hand rule). Drawn at q = 0 with a circular arrow per joint."""
    from .common import SERIES
    q = np.zeros(6)
    frames = fk_frames(q)
    P = np.array([F[:3, 3] for F in frames])
    fig = plt.figure(figsize=(9, 6.5))
    ax = fig.add_subplot(projection='3d')
    ax.plot(P[:, 0], P[:, 1], P[:, 2], '-o', color=INK2, lw=3, ms=5, alpha=0.55)
    ax.plot([0, 0], [0, 0], [-0.05, 0], color=INK, lw=6)
    r = 0.035
    colors = SERIES + [INK2]
    for i in range(6):
        F = frames[i]
        c, z = F[:3, 3], F[:3, 2]
        if i == 2:                       # z1 and z2 are parallel: draw joint 3 at the elbow
            c = frames[2][:3, 3]
        u = F[:3, 0]
        v = np.cross(z, u)
        t = np.linspace(0, 1.6 * np.pi, 60)
        arc = c + r * (np.outer(np.cos(t), u) + np.outer(np.sin(t), v))
        ax.plot(*arc.T, color=colors[i], lw=2.2)
        tang = -np.sin(t[-1]) * u + np.cos(t[-1]) * v
        ax.quiver(*arc[-1], *(0.02 * tang), color=colors[i], lw=2.2, arrow_length_ratio=0.9)
        axis = np.array([c - 0.06 * z, c + 0.06 * z])
        ax.plot(*axis.T, color=colors[i], lw=1, ls='--')
        ax.text(*(c + 0.075 * z), f'q{i + 1}', color=INK, fontsize=10, fontweight='bold', ha='center')
    lo, hi = P.min(axis=0) - 0.08, P.max(axis=0) + 0.08
    lo[2] = min(lo[2], -0.05)
    ax.set_xlim(lo[0], hi[0])
    ax.set_ylim(lo[1], hi[1])
    ax.set_zlim(lo[2], hi[2])
    ax.set_box_aspect(hi - lo)
    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')
    ax.set_zlabel('z [m]')
    ax.set_title('Joint axes z0..z5 (dashed) and positive rotation of each joint (arrow),\n'
                 'right-hand rule about z_{i-1}; arm at q = 0')
    ax.view_init(elev=25, azim=-135)
    fig.savefig(out / 'figures' / 'joint_rotations.png')
    plt.close(fig)


def write_origins(out):
    with open(out / 'data' / 'frame_origins.csv', 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['pose', 'frame', 'x [m]', 'y [m]', 'z [m]'])
        for name, q in (('zero', np.zeros(6)), ('home', HOME)):
            for i, F in enumerate(fk_frames(q)):
                w.writerow([name, i, *np.round(F[:3, 3], 5)])


def main():
    out = parse_out_dir(__doc__)
    style()
    write_dh_table(out)
    write_symbolic(out)
    write_origins(out)
    match_urdf_frames(out)
    draw_rotations(out)
    for name, q, title in (('zero', np.zeros(6), 'DH frames at q = 0 (base frame = ROS "base")'),
                           ('home', HOME, 'DH frames at HOME = [0, -90, 90, -90, -90, 0] deg')):
        fig = plt.figure(figsize=(7.5, 6))
        ax = fig.add_subplot(projection='3d')
        draw(ax, q, title)
        ax.view_init(elev=25, azim=-135)
        fig.savefig(out / 'figures' / f'frame_assignment_{name}.png')
        plt.close(fig)
    print(f'written to {out}')


if __name__ == '__main__':
    main()
