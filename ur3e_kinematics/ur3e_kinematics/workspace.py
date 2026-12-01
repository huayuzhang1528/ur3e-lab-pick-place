"""Workspace study of the UR3e (tool0 position), by Monte-Carlo sampling of the joints.

1. Reachable workspace: q1..q5 uniform inside the joint limits (q6 does not move the
   tool0 origin). Gives the 3D point cloud, a top view, and the r-z cross-section
   (r = horizontal distance from the base axis). Because q1 turns a full circle, the
   workspace is a solid of revolution about z0, so its volume follows from the r-z
   section by Pappus' theorem: V = sum over occupied cells of 2*pi*r*dA.
2. Top-down workspace: only configurations with the tool z-axis pointing straight down
   (q5 = -90 deg, q2 + q3 + q4 = -90 deg), i.e. the poses a top-down pick-and-place uses.
3. Manipulability (Yoshikawa, translational part: w = sqrt(det(Jv Jv^T))) over the r-z
   section: low values = close to a singularity, where the arm loses dexterity.

Assumptions: kinematics only, no self-collision or table collision check; tool0 is the
flange (the gripper adds its length along the tool z-axis).

Outputs (in --out, default docs/part_a): data/workspace_summary.txt,
data/workspace_rz_envelope.csv, figures/workspace_*.png

Run:  ros2 run ur3e_kinematics workspace   (or python3 -m ur3e_kinematics.workspace)
"""

import csv

import matplotlib.pyplot as plt
import numpy as np

from .common import INK, INK2, ORANGE, parse_out_dir, style
from .kinematics import D, Q_MAX, Q_MIN, fk, fk_frames, fk_positions_batch, geometric_jacobian

N_REACH = 400_000
N_DOWN = 200_000
N_MANIP = 40_000
SEED = 2026
CELL = 0.01                      # r-z grid cell [m]
SPEC_REACH = 0.500               # UR3e datasheet reach [m]


def rz(P):
    return np.hypot(P[:, 0], P[:, 1]), P[:, 2]


def occupancy(r, z, cell=CELL):
    """Occupied cells of the r-z half plane; returns grid edges and boolean mask."""
    r_edges = np.arange(0, r.max() + 2 * cell, cell)
    z_edges = np.arange(z.min() - cell, z.max() + 2 * cell, cell)
    H, _, _ = np.histogram2d(r, z, bins=[r_edges, z_edges])
    return r_edges, z_edges, H > 0


def volume_from_section(r_edges, z_edges, occ):
    rc = 0.5 * (r_edges[:-1] + r_edges[1:])
    dA = (r_edges[1] - r_edges[0]) * (z_edges[1] - z_edges[0])
    return float(np.sum(2 * np.pi * rc[:, None] * dA * occ))


def envelope(r, z, z_edges):
    """Outer (max r) and inner (min r) boundary for each z slice."""
    rows = []
    for lo, hi in zip(z_edges[:-1], z_edges[1:]):
        m = (z >= lo) & (z < hi)
        if m.any():
            rows.append((0.5 * (lo + hi), r[m].min(), r[m].max()))
    return np.array(rows)


def main():
    out = parse_out_dir(__doc__)
    style()
    rng = np.random.default_rng(SEED)

    # 1. Reachable workspace
    Q = rng.uniform(Q_MIN, Q_MAX, size=(N_REACH, 6))
    P = fk_positions_batch(Q)
    r, z = rz(P)
    r_edges, z_edges, occ = occupancy(r, z)
    vol = volume_from_section(r_edges, z_edges, occ)
    shoulder = np.array([0, 0, D[0]])
    dist_sh = np.linalg.norm(P - shoulder, axis=1)
    env = envelope(r, z, z_edges)
    # wrist point (origin of DH frame 5) on a subsample: reach without the last link
    W = np.array([fk_frames(q)[5][:3, 3] for q in Q[:20_000]])
    w_reach = np.hypot(W[:, 0], W[:, 1]).max()
    with open(out / 'data' / 'workspace_rz_envelope.csv', 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['z [m]', 'r_min [m]', 'r_max [m]'])
        w.writerows(np.round(env, 4))

    # 2. Top-down workspace: q5 = -pi/2, q4 = -pi/2 - q2 - q3 -> tool z-axis = -z0
    Qd = rng.uniform(Q_MIN, Q_MAX, size=(N_DOWN, 6))
    Qd[:, 4] = -np.pi / 2
    Qd[:, 3] = -np.pi / 2 - Qd[:, 1] - Qd[:, 2]
    assert np.allclose(fk(Qd[0])[:3, 2], [0, 0, -1], atol=1e-9), 'top-down constraint is wrong'
    Pd = fk_positions_batch(Qd)
    rd, zd = rz(Pd)
    rd_edges, zd_edges, occd = occupancy(rd, zd)
    vol_d = volume_from_section(rd_edges, zd_edges, occd)

    # 3. Manipulability over the r-z section
    Qm = rng.uniform(Q_MIN, Q_MAX, size=(N_MANIP, 6))
    Pm = fk_positions_batch(Qm)
    rm, zm = rz(Pm)
    wm = np.array([np.sqrt(max(np.linalg.det(J[:3] @ J[:3].T), 0.0))
                   for J in (geometric_jacobian(q) for q in Qm)])

    summary = '\n'.join([
        f'Workspace study (seed {SEED}), tool0 position in base, kinematics only',
        f'reachable samples: {N_REACH}',
        f'  max horizontal reach from base axis r_max = {r.max():.4f} m '
        f'(datasheet reach {SPEC_REACH:.3f} m)',
        f'  max distance from shoulder (frame 1 origin) = {dist_sh.max():.4f} m',
        f'  max horizontal reach of the wrist point (frame 5 origin) = {w_reach:.4f} m',
        f'  z range = [{z.min():.4f}, {z.max():.4f}] m',
        f'  volume (Pappus, {CELL * 100:.0f} cm r-z cells) = {vol:.4f} m^3',
        f'top-down samples (tool z = -z0): {N_DOWN}',
        f'  r range = [{rd.min():.4f}, {rd.max():.4f}] m, z range = [{zd.min():.4f}, {zd.max():.4f}] m',
        f'  volume = {vol_d:.4f} m^3 ({100 * vol_d / vol:.0f} % of the reachable volume)',
        f'manipulability (translational) over {N_MANIP} samples: '
        f'median {np.median(wm):.4f}, max {wm.max():.4f} m^3',
        '']) + '\n'
    (out / 'data' / 'workspace_summary.txt').write_text(summary)
    print(summary)

    # Figure A: 3D cloud (subsample), coloured by height with one sequential hue
    k = rng.choice(N_REACH, 20_000, replace=False)
    fig = plt.figure(figsize=(7.5, 6.5))
    ax = fig.add_subplot(projection='3d')
    ax.grid(False)
    sc = ax.scatter(P[k, 0], P[k, 1], P[k, 2], c=P[k, 2], cmap='Blues', s=1.2, alpha=0.6,
                    vmin=z.min() - 0.3, vmax=z.max())
    ax.scatter([0], [0], [0], color=ORANGE, s=40, label='base frame origin')
    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')
    ax.set_zlabel('z [m]')
    ax.set_box_aspect((1, 1, (z.max() - z.min()) / (2 * r.max())))
    ax.set_title(f'UR3e reachable workspace of tool0 ({len(k):,} of {N_REACH:,} samples)')
    ax.legend(loc='upper left', fontsize=8)
    fig.colorbar(sc, ax=ax, shrink=0.6, label='z [m]')
    fig.savefig(out / 'figures' / 'workspace_3d.png')
    plt.close(fig)

    # Figure B: top view and r-z section with the top-down workspace on top
    fig, axes = plt.subplots(1, 2, figsize=(12, 5.2))
    ax = axes[0]
    ax.grid(False)
    ax.hist2d(P[:, 0], P[:, 1], bins=160, cmap='Blues', cmin=1)
    th = np.linspace(0, 2 * np.pi, 300)
    ax.plot(SPEC_REACH * np.cos(th), SPEC_REACH * np.sin(th), '--', color=ORANGE, lw=1.5,
            label=f'datasheet reach {SPEC_REACH * 1000:.0f} mm')
    ax.plot(r.max() * np.cos(th), r.max() * np.sin(th), '-', color=INK, lw=1,
            label=f'sampled r_max {r.max() * 1000:.0f} mm')
    ax.set_aspect('equal')
    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')
    ax.set_title('Top view (sample density)')
    ax.legend(loc='lower left', fontsize=8)

    ax = axes[1]
    ext = [r_edges[0], r_edges[-1], z_edges[0], z_edges[-1]]
    ax.grid(False)
    ax.imshow(occ.T, origin='lower', extent=ext, cmap='Blues', vmin=0, vmax=1.6, aspect='equal')
    ax.contour(0.5 * (rd_edges[:-1] + rd_edges[1:]), 0.5 * (zd_edges[:-1] + zd_edges[1:]),
               occd.T.astype(float), levels=[0.5], colors=[ORANGE], linewidths=2)
    ax.plot([], [], color=ORANGE, label='top-down reachable (tool pointing down)')
    ax.fill_between([], [], color='#4a98c9', label='reachable (any orientation)')
    ax.plot([0], [D[0]], 'o', color=INK, ms=5, label='shoulder (frame 1)')
    ax.set_xlim(0, ext[1])
    ax.set_xlabel('r = horizontal distance from base axis [m]')
    ax.set_ylabel('z [m]')
    ax.set_title('Cross-section r-z (solid of revolution about z0)')
    ax.legend(loc='upper right', fontsize=8, bbox_to_anchor=(1.02, 1.0))
    fig.tight_layout()
    fig.savefig(out / 'figures' / 'workspace_sections.png')
    plt.close(fig)

    # Figure C: manipulability over r-z
    fig, ax = plt.subplots(figsize=(6.8, 5.2))
    rb = np.arange(0, rm.max() + 0.02, 0.02)
    zb = np.arange(zm.min() - 0.02, zm.max() + 0.02, 0.02)
    S, _, _ = np.histogram2d(rm, zm, bins=[rb, zb], weights=wm)
    C, _, _ = np.histogram2d(rm, zm, bins=[rb, zb])
    with np.errstate(invalid='ignore', divide='ignore'):
        M = np.where(C > 0, S / C, np.nan)
    ax.grid(False)
    im = ax.imshow(M.T, origin='lower', extent=[rb[0], rb[-1], zb[0], zb[-1]], cmap='Blues',
                   aspect='equal')
    fig.colorbar(im, ax=ax, label='mean manipulability sqrt(det(Jv Jv^T)) [m^3]')
    ax.set_xlabel('r [m]')
    ax.set_ylabel('z [m]')
    ax.set_title('Manipulability over the workspace section\n'
                 '(light = near a singularity: outer boundary, base axis)')
    ax.tick_params(colors=INK2)
    fig.savefig(out / 'figures' / 'workspace_manipulability.png')
    plt.close(fig)


if __name__ == '__main__':
    main()
