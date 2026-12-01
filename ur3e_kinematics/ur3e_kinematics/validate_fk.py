"""FK validation (offline): DH-based fk() vs an independent URDF-tree FK.

For N random joint configurations inside the joint limits, plus a few named poses,
compares the pose of tool0 in base from
  (a) the DH product A1..A6 (kinematics.fk), and
  (b) the URDF joint tree, i.e. what robot_state_publisher / tf2 / Gazebo use (urdf_fk).

Outputs (in --out, default docs/part_a):
  data/fk_validation_random.csv     per-sample errors
  data/fk_validation_named.csv      named poses: both positions side by side
  data/fk_validation_summary.txt    statistics
  figures/fk_validation_errors.png  error distribution
  data/fk_geometric_validation.md   4 configurations: hand-derived tool position vs T_0^6
  figures/fk_geometric_validation.png  the arm drawn at those 4 configurations

Run:  ros2 run ur3e_kinematics validate_fk   (or python3 -m ur3e_kinematics.validate_fk)
"""

import csv

import matplotlib.pyplot as plt
import numpy as np

from .common import AQUA, BLUE, INK, INK2, ORANGE, parse_out_dir, style, urdf_path
from .kinematics import (A, D, HOME, JOINT_NAMES, Q_MAX, Q_MIN, fk, fk_frames, position_error_mm,
                         rotation_error_deg)
from .urdf_fk import UrdfModel

N_SAMPLES = 2000
SEED = 662

NAMED = {
    'zero (arm stretched horizontally)': np.zeros(6),
    'HOME (tool pointing down)': HOME,
    'upright (arm vertical)': np.array([0, -np.pi / 2, 0, -np.pi / 2, 0, 0]),
    'elbow up, rotated base': np.radians([45, -60, 80, -110, -90, 30]),
    'wrist singular (q5 = 0)': np.radians([-30, -100, 70, -60, 0, 45]),
    'arbitrary 1': np.radians([120, -35, -110, 75, 140, -200]),
}


# Geometric validation: configurations where every link is horizontal or vertical, so the
# tool position can be written down from the link lengths alone (a2, a3 < 0 in the UR table).
H = np.pi / 2
GEOMETRIC = [
    ('zero: arm stretched along -x', np.zeros(6),
     'x = a2 + a3,  y = -(d4 + d6),  z = d1 - d5',
     lambda: [A[1] + A[2], -(D[3] + D[5]), D[0] - D[4]], [0, -1, 0]),
    ('upright: arm vertical', np.array([0, -H, 0, -H, 0, 0]),
     'x = 0,  y = -(d4 + d6),  z = d1 - a2 - a3 + d5',
     lambda: [0.0, -(D[3] + D[5]), D[0] - A[1] - A[2] + D[4]], [0, -1, 0]),
    ('L-shape, tool down (exact HOME)', np.array([0, -H, H, -H, -H, 0]),
     'x = a3 - d5,  y = -d4,  z = d1 - a2 - d6',
     lambda: [A[2] - D[4], -D[3], D[0] - A[1] - D[5]], [0, 0, -1]),
    ('zero, base turned +90 deg', np.array([H, 0, 0, 0, 0, 0]),
     'x = d4 + d6,  y = a2 + a3,  z = d1 - d5',
     lambda: [D[3] + D[5], A[1] + A[2], D[0] - D[4]], [1, 0, 0]),
]


def geometric_validation(model, out):
    md = ['# FK geometric validation', '',
          'For each configuration the tool0 position is derived by hand from the link lengths',
          '(UR3e DH: d1 = 0.15185, a2 = -0.24355, a3 = -0.2132, d4 = 0.13105, d5 = 0.08535,',
          'd6 = 0.0921 m) and compared with the final transformation matrix $T^0_6 = A_1 \\cdots A_6$',
          'and with the URDF tree used by Gazebo.', '']
    fig = plt.figure(figsize=(12, 12.5))
    for k, (name, q, formula, hand, zdir) in enumerate(GEOMETRIC):
        T = fk(q)
        T_u = model.transform('base', 'tool0', dict(zip(JOINT_NAMES, q)))
        p_hand = np.array(hand())
        err_hand = 1000 * np.linalg.norm(T[:3, 3] - p_hand)
        err_urdf = position_error_mm(T, T_u)
        md += [f'## {k + 1}. {name}', '',
               f'q = {np.round(np.degrees(q), 1).tolist()} deg', '',
               f'Hand derivation: {formula}  ->  p = {np.round(p_hand, 5).tolist()} m; '
               f'tool z-axis along {zdir}', '',
               '$$T^0_6 = \\begin{bmatrix}\n' + ' \\\\\n'.join(
                   ' & '.join(f'{v: .5f}' for v in r) for r in np.where(np.abs(T) < 5e-12, 0, T)) +
               '\n\\end{bmatrix}$$', '',
               f'|p(T) - p_hand| = {err_hand:.1e} mm, |p(T) - p_URDF| = {err_urdf:.1e} mm, '
               f'tool z-axis from T = {np.round(T[:3, 2], 6).tolist()}', '']

        ax = fig.add_subplot(2, 2, k + 1, projection='3d')
        P = np.array([F[:3, 3] for F in fk_frames(q)])
        ax.plot(P[:, 0], P[:, 1], P[:, 2], '-o', color=INK2, lw=3, ms=5, alpha=0.8)
        ax.plot([0, 0], [0, 0], [-0.05, 0], color=INK, lw=6)            # base column
        o, R = T[:3, 3], T[:3, :3]
        for c, color in zip(range(3), (ORANGE, AQUA, BLUE)):
            v = R[:, c] * 0.07
            ax.quiver(*o, *v, color=color, lw=2, arrow_length_ratio=0.25)
        ax.scatter(*p_hand, s=140, facecolors='none', edgecolors=BLUE, linewidths=2)
        ax.set_title(f'{k + 1}. {name}, q = {np.round(np.degrees(q)).astype(int).tolist()} deg\n'
                     f'hand: {formula}\n'
                     f'p from T = {np.round(T[:3, 3], 4).tolist()} m, |T - hand| = {err_hand:.0e} mm',
                     fontsize=9)
        pts = np.vstack([P, [[0, 0, -0.05]], o + 0.07 * R.T])
        lo, hi = pts.min(axis=0) - 0.06, pts.max(axis=0) + 0.06        # tight box, equal scale
        mid, half = (lo + hi) / 2, np.maximum((hi - lo) / 2, 0.16)     # no axis thinner than 32 cm
        lo, hi = mid - half, mid + half
        for axis in (ax.xaxis, ax.yaxis, ax.zaxis):
            axis.set_major_locator(plt.MaxNLocator(4))
        ax.set_xlim(lo[0], hi[0])
        ax.set_ylim(lo[1], hi[1])
        ax.set_zlim(lo[2], hi[2])
        ax.set_box_aspect(hi - lo)
        ax.set_xlabel('x [m]')
        ax.set_ylabel('y [m]')
        ax.set_zlabel('z [m]')
        ax.view_init(elev=22, azim=-60)
    handles = [plt.Line2D([], [], color=INK2, lw=3, marker='o', label='links (DH frame origins 0..6)'),
               plt.Line2D([], [], color=BLUE, marker='o', mfc='none', ls='', ms=10, label='hand-derived tool position'),
               plt.Line2D([], [], color=ORANGE, label='tool x'), plt.Line2D([], [], color=AQUA, label='tool y'),
               plt.Line2D([], [], color=BLUE, label='tool z')]
    fig.legend(handles=handles, loc='lower center', ncol=5, fontsize=9, bbox_to_anchor=(0.5, 0.0))
    fig.suptitle('FK geometric validation: tool position from link lengths vs final transformation matrix',
                 y=0.99)
    fig.subplots_adjust(left=0.02, right=0.95, top=0.92, bottom=0.06, hspace=0.3, wspace=0.15)
    fig.savefig(out / 'figures' / 'fk_geometric_validation.png')
    plt.close(fig)
    (out / 'data' / 'fk_geometric_validation.md').write_text('\n'.join(md))


def compare(model, q):
    T_dh = fk(q)
    T_urdf = model.transform('base', 'tool0', dict(zip(JOINT_NAMES, q)))
    return T_dh, T_urdf, position_error_mm(T_dh, T_urdf), rotation_error_deg(T_dh, T_urdf)


def main():
    out = parse_out_dir(__doc__)
    style()
    model = UrdfModel(urdf_path())
    rng = np.random.default_rng(SEED)
    Q = rng.uniform(Q_MIN, Q_MAX, size=(N_SAMPLES, 6))

    pos_err, rot_err = np.zeros(N_SAMPLES), np.zeros(N_SAMPLES)
    with open(out / 'data' / 'fk_validation_random.csv', 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow([f'q{i + 1} [rad]' for i in range(6)] +
                   ['x_dh', 'y_dh', 'z_dh', 'x_urdf', 'y_urdf', 'z_urdf',
                    'pos_err [mm]', 'rot_err [deg]'])
        for k, q in enumerate(Q):
            T_dh, T_u, pos_err[k], rot_err[k] = compare(model, q)
            w.writerow([*np.round(q, 6), *np.round(T_dh[:3, 3], 6), *np.round(T_u[:3, 3], 6),
                        f'{pos_err[k]:.3e}', f'{rot_err[k]:.3e}'])

    with open(out / 'data' / 'fk_validation_named.csv', 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['pose', 'q [deg]', 'p_DH [m]', 'p_URDF [m]', 'pos_err [mm]', 'rot_err [deg]'])
        for name, q in NAMED.items():
            T_dh, T_u, pe, re = compare(model, q)
            w.writerow([name, np.round(np.degrees(q), 1).tolist(), np.round(T_dh[:3, 3], 5).tolist(),
                        np.round(T_u[:3, 3], 5).tolist(), f'{pe:.2e}', f'{re:.2e}'])

    summary = (
        f'FK validation: DH fk() vs URDF tree, {N_SAMPLES} random configurations (seed {SEED})\n'
        f'position error [mm]: mean {pos_err.mean():.3e}, max {pos_err.max():.3e}\n'
        f'rotation error [deg]: mean {rot_err.mean():.3e}, max {rot_err.max():.3e}\n'
        f'named poses: {len(NAMED)} (see fk_validation_named.csv)\n')
    (out / 'data' / 'fk_validation_summary.txt').write_text(summary)
    print(summary)

    geometric_validation(model, out)

    # Error distribution. Errors are at floating-point level, so plot log10 of them.
    fig, axes = plt.subplots(1, 2, figsize=(10, 3.6))
    for ax, err, unit, color in ((axes[0], pos_err, 'mm', BLUE), (axes[1], rot_err, 'deg', ORANGE)):
        vals = np.log10(np.maximum(err, 1e-16))
        ax.hist(vals, bins=40, color=color, edgecolor='white', linewidth=0.6)
        ax.axvline(np.log10(max(err.max(), 1e-16)), color=INK2, ls='--', lw=1)
        ax.text(np.log10(max(err.max(), 1e-16)), ax.get_ylim()[1] * 0.92,
                f' max {err.max():.1e} {unit}', color=INK2, fontsize=9)
        ax.set_xlabel(f'log10(error [{unit}])')
        ax.set_ylabel('configurations')
    axes[0].set_title('Tool position error, DH vs URDF')
    axes[1].set_title('Tool orientation error, DH vs URDF')
    fig.suptitle(f'FK validation over {N_SAMPLES} random joint configurations', y=1.02)
    fig.savefig(out / 'figures' / 'fk_validation_errors.png')
    plt.close(fig)


if __name__ == '__main__':
    main()
