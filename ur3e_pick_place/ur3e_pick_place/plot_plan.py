"""Plot a pick-and-place plan (offline), or a recorded run on top of it.

    ros2 run ur3e_pick_place plot_plan                       # plan only, no ROS needed
    ros2 run ur3e_pick_place plot_plan --run ~/.ros/ur3e_pick_place/<date-time>
    python3 -m ur3e_pick_place.plot_plan --config my.yaml --out plan.png

Figure: joint angles vs time, TCP x/y/z vs time (gripper events marked), 3D TCP path with
the waypoints. With --run the time plots show the measured /joint_states of that run.
"""

import argparse
import csv
from pathlib import Path

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from ur3e_kinematics.kinematics import JOINT_NAMES, fk_tcp  # noqa: E402

from .grasp_poses import load_config, waypoints  # noqa: E402
from .planner import UR_SIM_START, plan_pick_place, stack  # noqa: E402


def read_run(run_dir):
    with open(run_dir / 'measured.csv') as f:
        rows = list(csv.reader(f))[1:]
    t = np.array([float(r[0]) for r in rows])
    q = np.array([[float(v) for v in r[2:8]] for r in rows])
    with open(run_dir / 'events.csv') as f:
        events = [(float(r[0]), r[1]) for r in list(csv.reader(f))[1:]]
    t0 = t[0]
    return t - t0, q, [(te - t0, e) for te, e in events]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('--config', help='task YAML (default: package config)')
    ap.add_argument('--run', type=Path, help='run log directory written by pick_place')
    ap.add_argument('--out', type=Path, help='output PNG (default: plan.png, or <run>/run.png)')
    args = ap.parse_args()

    cfg = load_config(args.config)
    segs = plan_pick_place(cfg, np.array(UR_SIM_START))
    t_plan, q_plan, _ = stack(segs)
    p_plan = np.array([fk_tcp(q)[:3, 3] for q in q_plan])

    if args.run:
        t, q, events = read_run(args.run.expanduser())
        title = f'Measured run: {args.run.name}'
        out = args.out or args.run.expanduser() / 'run.png'
    else:
        t, q = t_plan, q_plan
        events, t0 = [], 0.0
        for seg in segs:
            t0 += seg.duration
            if seg.gripper_after:
                events.append((t0, f'gripper {seg.gripper_after}'))
        title = 'Planned pick and place (gripper waits not included)'
        out = args.out or Path('plan.png')
    p = np.array([fk_tcp(qi)[:3, 3] for qi in q])
    grip = [(te, e) for te, e in events if 'gripper' in e]

    fig = plt.figure(figsize=(14, 9))
    fig.suptitle(title)
    ax = fig.add_subplot(2, 2, 1)
    for i, n in enumerate(JOINT_NAMES):
        ax.plot(t, np.degrees(q[:, i]), label=n)
    ax.set(xlabel='t [s]', ylabel='joint angle [deg]', title='Joint angles')
    ax.legend(fontsize=7)
    ax = fig.add_subplot(2, 2, 3)
    for i, c in enumerate('xyz'):
        ax.plot(t, p[:, i], label=c)
    for te, e in grip:
        ax.axvline(te, color='k', ls='--', lw=0.8)
        ax.text(te, ax.get_ylim()[1], e.replace('gripper ', ''), rotation=90, va='top', fontsize=8)
    ax.set(xlabel='t [s]', ylabel='TCP position in base [m]', title='TCP position')
    ax.legend()
    for a in fig.axes:
        a.grid(alpha=0.3)

    ax = fig.add_subplot(1, 2, 2, projection='3d')
    ax.plot(*p_plan.T, color='0.6', lw=1, label='plan')
    if args.run:
        ax.plot(*p.T, color='C0', lw=1.5, label='measured')
    for name, T in waypoints(cfg).items():
        ax.scatter(*T[:3, 3], color='C3', s=20)
        ax.text(*T[:3, 3], f' {name}', fontsize=8)
    ax.scatter(0, 0, 0, color='k', marker='^', s=40, label='robot base')
    ax.set(xlabel='x [m]', ylabel='y [m]', zlabel='z [m]', title='TCP path in base')
    ax.legend()
    fig.tight_layout()
    fig.savefig(out, dpi=120)
    print(f'wrote {out}')


if __name__ == '__main__':
    main()
