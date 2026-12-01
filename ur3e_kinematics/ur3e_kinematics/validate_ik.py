"""IK validation (offline) of the damped-least-squares ik().

Test 1  Round trip, warm start. Random q_true -> T = fk(q_true) -> ik(T, seed) with the
        seed = q_true + noise (what happens along a trajectory, where the previous
        solution is the seed). Check fk(q_ik) against T (pose error), and q_ik against
        q_true (same configuration branch?).
Test 2  Round trip, cold start: same targets, seed = HOME. Shows how far one call can
        travel and when the solver lands on a different (equally valid) branch.
Test 3  Trajectory: the curve tracer's infinity sign (200 points, tool pointing down),
        solved point by point like trace_curve does. Pose error and joint continuity.
Test 4  Edge cases: unreachable target, and targets near the wrist, elbow and shoulder
        singularities.

Every solution is judged by the independent URDF FK as well (not only by fk()), so the
IK result is checked against the model Gazebo uses.

Outputs (in --out, default docs/part_a): data/ik_*.csv, data/ik_validation_summary.txt,
figures/ik_*.png

Run:  ros2 run ur3e_kinematics validate_ik   (or python3 -m ur3e_kinematics.validate_ik)
"""

import csv

import matplotlib.pyplot as plt
import numpy as np

from .common import BLUE, INK2, ORANGE, SERIES, parse_out_dir, style, urdf_path
from .kinematics import (HOME, JOINT_NAMES, fk, ik, position_error_mm,
                         rotation_error_deg, wrap)
from .urdf_fk import UrdfModel

N = 500
SEED = 480
NOISE = 0.3                 # warm-start seed noise [rad] (~17 deg per joint)
SIZE = 0.08                 # curve half-width [m], as in trace_curve
CONV_POS_MM, CONV_ROT_DEG = 0.01, 0.01   # "converged" = within 10 um and 0.01 deg


def random_targets(rng, n):
    """Random reachable configurations. The elbow is kept away from 0 (arm stretched) and
    from +-pi (arm folded back on itself, also self-colliding), and |sin q5| away from 0
    (wrist singularity), so the test measures the solver, not the singularities
    (those are Test 4)."""
    Q = []
    while len(Q) < n:
        q = rng.uniform([-np.pi, -np.pi, -np.pi, -np.pi, -np.pi, -np.pi],
                        [np.pi, 0.0, np.pi, np.pi, np.pi, np.pi])
        if 0.2 < abs(q[2]) < 2.8 and abs(np.sin(q[4])) > 0.2:
            Q.append(q)
    return np.array(Q)


def judge(model, q, T_goal):
    """Pose error of a solution, measured with both FK models."""
    T_dh = fk(q)
    T_u = model.transform('base', 'tool0', dict(zip(JOINT_NAMES, q)))
    return (position_error_mm(T_dh, T_goal), rotation_error_deg(T_dh, T_goal),
            position_error_mm(T_u, T_goal), rotation_error_deg(T_u, T_goal))


def round_trip(model, Q, seeds, name, out):
    rows = []
    for q_true, seed in zip(Q, seeds):
        T = fk(q_true)
        q_ik, info = ik(T, seed, return_info=True)
        pe, re, pe_u, re_u = judge(model, q_ik, T)
        same_branch = np.max(np.abs(wrap(q_ik - q_true))) < 1e-3
        rows.append([*q_true, *q_ik, info['iterations'], pe, re, pe_u, re_u, int(same_branch)])
    rows = np.array(rows)
    with open(out / 'data' / f'ik_{name}.csv', 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow([f'q{i}_true' for i in range(1, 7)] + [f'q{i}_ik' for i in range(1, 7)] +
                   ['iterations', 'pos_err_dh [mm]', 'rot_err_dh [deg]',
                    'pos_err_urdf [mm]', 'rot_err_urdf [deg]', 'same_branch'])
        w.writerows(np.round(rows, 9))
    it, pe, re, pe_u, re_u, sb = rows[:, 12], rows[:, 13], rows[:, 14], rows[:, 15], rows[:, 16], rows[:, 17]
    ok = (pe_u < CONV_POS_MM) & (re_u < CONV_ROT_DEG)
    return {'n': len(rows), 'converged': ok, 'iterations': it, 'pos': pe_u, 'rot': re_u,
            'same_branch': sb.astype(bool), 'pos_dh': pe, 'rot_dh': re}


def trajectory_test(model, out):
    """trace_curve's infinity sign, solved point by point from the previous solution."""
    t = np.linspace(0, 2 * np.pi, 200)
    xs = np.sin(t) / (1 + np.cos(t) ** 2)
    ys = np.sin(t) * np.cos(t) / (1 + np.cos(t) ** 2)
    T_home, q = fk(HOME), HOME.copy()
    qs, pe, re, its = [], [], [], []
    for x, y in zip(xs, ys):
        T = T_home.copy()
        T[0, 3] += SIZE * x
        T[1, 3] += SIZE * y
        q, info = ik(T, q, return_info=True)
        _, _, p_u, r_u = judge(model, q, T)
        qs.append(q.copy())
        pe.append(p_u)
        re.append(r_u)
        its.append(info['iterations'])
    qs = np.array(qs)
    step = np.degrees(np.max(np.abs(np.diff(qs, axis=0)), axis=1))
    with open(out / 'data' / 'ik_trajectory.csv', 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t'] + [f'q{i} [rad]' for i in range(1, 7)] +
                   ['pos_err [mm]', 'rot_err [deg]', 'iterations'])
        for k in range(len(t)):
            w.writerow([round(t[k], 5), *np.round(qs[k], 6), f'{pe[k]:.3e}', f'{re[k]:.3e}', its[k]])
    return t, qs, np.array(pe), np.array(re), np.array(its), step


def edge_cases(model, out):
    cases = []
    # Unreachable: 0.75 m from the shoulder, beyond the ~0.54 m reach.
    T = fk(HOME)
    T[:3, 3] = [-0.75, -0.13, 0.30]
    cases.append(('unreachable (0.75 m away)', T, HOME))
    # Near singularities: target = FK of a near-singular pose, seed slightly off.
    for name, q in (('near wrist singularity (q5 = 1 deg)', np.radians([10, -80, 70, -80, 1, 20])),
                    ('near elbow singularity (q3 = 2 deg)', np.radians([10, -60, 2, -80, -90, 20])),
                    ('near folded-elbow singularity (q3 = 178 deg)', np.radians([10, -60, 178, -80, -90, 20])),
                    ('near shoulder singularity (wrist above base axis)',
                     np.radians([0, -90, 20, -110, -90, 0]))):
        cases.append((name, fk(q), q + 0.05))
    rows = []
    for name, T, seed in cases:
        q_ik, info = ik(T, seed, return_info=True)
        _, _, pe, re = judge(model, q_ik, T)
        cond = np.linalg.cond(numerical_jacobian(q_ik))
        rows.append([name, info['iterations'], info['converged'], f'{pe:.3f}', f'{re:.3f}', f'{cond:.1e}'])
    with open(out / 'data' / 'ik_edge_cases.csv', 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['case', 'iterations', 'converged', 'pos_err [mm]', 'rot_err [deg]',
                    'cond(J) at solution'])
        w.writerows(rows)
    return rows


def numerical_jacobian(q):
    from .kinematics import pose_error
    J = np.zeros((6, 6))
    for j in range(6):
        dq = np.zeros(6)
        dq[j] = 1e-6
        J[:, j] = pose_error(fk(q), fk(q + dq)) / 1e-6
    return J


def describe(res):
    c = res['converged']
    return (f"converged {c.sum()}/{res['n']} ({100 * c.mean():.1f} %); "
            f"iterations median {np.median(res['iterations']):.0f}, max {res['iterations'].max():.0f}; "
            f"pos err (converged) mean {res['pos'][c].mean():.2e} mm, max {res['pos'][c].max():.2e} mm; "
            f"rot err (converged) mean {res['rot'][c].mean():.2e} deg, max {res['rot'][c].max():.2e} deg; "
            f"same branch as q_true {res['same_branch'].sum()}/{res['n']}")


def main():
    out = parse_out_dir(__doc__)
    style()
    model = UrdfModel(urdf_path())
    rng = np.random.default_rng(SEED)
    Q = random_targets(rng, N)

    warm = round_trip(model, Q, Q + rng.uniform(-NOISE, NOISE, Q.shape), 'round_trip_warm', out)
    cold = round_trip(model, Q, np.tile(HOME, (N, 1)), 'round_trip_cold', out)
    t, qs, tpe, tre, tits, step = trajectory_test(model, out)
    edges = edge_cases(model, out)

    lines = [f'IK validation (seed {SEED}), solutions judged with the independent URDF FK',
             f'converged = pos err < {CONV_POS_MM} mm and rot err < {CONV_ROT_DEG} deg', '',
             f'Test 1 warm start (seed = q_true + U(-{NOISE},{NOISE}) rad), {N} targets:',
             '  ' + describe(warm), '',
             f'Test 2 cold start (seed = HOME), {N} targets:', '  ' + describe(cold), '',
             'Test 3 infinity-sign trajectory, 200 points, warm start from previous point:',
             f'  pos err max {tpe.max():.2e} mm, rot err max {tre.max():.2e} deg, '
             f'iterations median {np.median(tits):.0f} max {tits.max()}, '
             f'largest joint step between points {step.max():.2f} deg', '',
             'Test 4 edge cases (case | iterations | converged | pos err mm | rot err deg | cond(J)):']
    lines += ['  ' + ' | '.join(str(v) for v in r) for r in edges]
    summary = '\n'.join(lines) + '\n'
    (out / 'data' / 'ik_validation_summary.txt').write_text(summary)
    print(summary)

    # Figure 1: round-trip error distributions and iteration counts, warm vs cold.
    fig, axes = plt.subplots(1, 3, figsize=(13, 3.8))
    for res, label, color in ((warm, 'warm start', BLUE), (cold, 'cold start (HOME)', ORANGE)):
        c = res['converged']
        axes[0].hist(np.log10(np.maximum(res['pos'][c], 1e-8)), bins=30, alpha=0.75,
                     color=color, label=label, edgecolor='white', linewidth=0.5)
        axes[1].hist(np.log10(np.maximum(res['rot'][c], 1e-8)), bins=30, alpha=0.75,
                     color=color, label=label, edgecolor='white', linewidth=0.5)
        bins = np.arange(0, 102, 2)
        axes[2].hist(res['iterations'], bins=bins, alpha=0.75, color=color,
                     label=f"{label}: {100 * c.mean():.0f} % converged",
                     edgecolor='white', linewidth=0.5)
    axes[0].set_xlabel('log10(position error [mm])')
    axes[1].set_xlabel('log10(orientation error [deg]); -8 = exactly 0 in float64')
    axes[2].set_xlabel('iterations (100 = limit reached)')
    axes[0].set_title('Position error of converged solutions')
    axes[1].set_title('Orientation error of converged solutions')
    axes[2].set_title('Iterations per IK call')
    for ax in axes:
        ax.set_ylabel('targets')
        ax.legend(fontsize=8)
    fig.suptitle(f'IK round trip: q_true -> FK -> IK -> URDF FK, {N} random targets', y=1.03)
    fig.savefig(out / 'figures' / 'ik_round_trip.png')
    plt.close(fig)

    # Figure 2: trajectory test.
    fig, axes = plt.subplots(2, 1, figsize=(9, 6.2), sharex=True)
    for j in range(6):
        axes[0].plot(t, np.degrees(qs[:, j]), color=SERIES[j] if j < 5 else INK2,
                     ls='--' if j == 5 else '-', label=f'q{j + 1}')
    axes[0].set_ylabel('joint angle [deg]')
    axes[0].set_title('IK along the infinity-sign path: joint angles are continuous (no branch flips)\n'
                      '(q1 and q6 overlap; q4 and q5 stay near -90 deg)', fontsize=10)
    axes[0].legend(ncol=6, fontsize=8, loc='upper center', bbox_to_anchor=(0.5, -0.02))
    axes[1].plot(t, tpe * 1000, color=BLUE, label='position error [µm]')
    axes[1].plot(t, tre * 1000, color=ORANGE, label='orientation error [mdeg]')
    axes[1].set_xlabel('curve parameter t [rad]')
    axes[1].set_ylabel('error')
    axes[1].set_title('Pose error of each IK solution (URDF FK vs target)')
    axes[1].legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(out / 'figures' / 'ik_trajectory.png')
    plt.close(fig)


if __name__ == '__main__':
    main()
