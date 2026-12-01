"""FK and IK validation in Gazebo (run while the simulation is up).

For each test the robot is really moved in Gazebo, then three things are read back:
  q_meas   measured joint angles (/joint_states, from the Gazebo physics via ros2_control)
  T_gz     pose of wrist_3_link reported by the Gazebo physics engine itself
           (/world/<world>/pose/info) -- independent of the DH table, of the URDF FK code
           and of robot_state_publisher
  T_tf     pose of tool0 in base from tf2 (robot_state_publisher)

FK tests: command a joint configuration q_cmd, then compare fk(q_meas) with T_gz.
          (DH frame 6 coincides with wrist_3_link; see frames.py)
IK tests: choose a target pose T_goal, solve q = ik(T_goal), command q, then compare
          T_gz (where the arm really is) with T_goal.

Run inside the simulation container (course environment rishimehta17/enpm662_mrc):
    ros2 run ur3e_kinematics gazebo_validation --ros-args -p use_sim_time:=true
or  python3 -m ur3e_kinematics.gazebo_validation --out /tmp/part_a
In the older ENME480_mrc container add --world enme480_gazebo_cubes.
Writes data/gazebo_validation.csv. Then, on any machine with matplotlib:
    python3 -m ur3e_kinematics.gazebo_validation --plot --out docs/part_a
"""

import argparse
import csv
import re
import subprocess
import threading
import time
from pathlib import Path

import numpy as np

from .kinematics import (HOME, JOINT_NAMES, azimuth_seed, fk, ik_checked, position_error_mm,
                         rotation_error_deg)

WORLD = 'enpm662_gazebo_cubes'   # <world name> in enpm662_ur3e_cubes.sdf; override with --world
MODEL = 'ur'
MOVE_TIME = 4.0          # seconds per motion
SETTLE = 1.5             # seconds to wait after the motion before measuring
D2R = np.pi / 180

# FK test configurations [deg]: varied, all with the arm above the table.
FK_CONFIGS = {
    'HOME': np.degrees(HOME),
    'base +45, elbow up': [45, -80, 70, -80, -90, 0],
    'reach forward': [0, -45, 45, -90, -90, 30],
    'base -60, wrist rolled': [-60, -100, 80, -60, -60, 90],
    'tall, wrist tilted': [20, -110, 40, -30, 60, -45],
    'base +120': [120, -70, 60, -100, -90, 10],
    'low, near table': [-30, -60, 100, -120, -90, 0],
    'wrist near singular (q5=5)': [10, -90, 80, -80, 5, 0],
}

# IK test targets: tool pointing straight down (as in a top-down grasp), position in base [m],
# plus one tilted target. Rotation about the tool axis given as yaw [deg].
IK_TARGETS = {
    'above HOME': ([-0.299, -0.131, 0.303], 0, 0),
    'pick: tray A approach': ([-0.32, -0.20, 0.20], 0, 0),
    'pick: tray A grasp': ([-0.32, -0.20, 0.10], 0, 0),
    'place: tray B approach': ([-0.20, 0.22, 0.20], 30, 0),
    'place: tray B release': ([-0.20, 0.22, 0.10], 30, 0),
    'far reach': ([-0.42, 0.05, 0.12], -20, 0),
    'tilted 30 deg': ([-0.30, -0.10, 0.25], 0, 30),
}


def down_pose(p, yaw_deg, tilt_deg):
    """Tool z-axis pointing down (like HOME), turned by yaw about z0, tilted about x."""
    R_home = fk(HOME)[:3, :3]
    y, t = yaw_deg * D2R, tilt_deg * D2R
    Rz = np.array([[np.cos(y), -np.sin(y), 0], [np.sin(y), np.cos(y), 0], [0, 0, 1]])
    Rx = np.array([[1, 0, 0], [0, np.cos(t), -np.sin(t)], [0, np.sin(t), np.cos(t)]])
    T = np.eye(4)
    T[:3, :3] = Rz @ R_home @ Rx
    T[:3, 3] = p
    return T


def quat_to_matrix(x, y, z, w):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def gazebo_link_poses(world=WORLD):
    """{name: 4x4 pose relative to its parent} from one Gazebo pose/info message."""
    txt = subprocess.run(['ign', 'topic', '-e', '-n', '1', '-t', f'/world/{world}/pose/info'],
                         capture_output=True, text=True, timeout=15).stdout
    poses = {}
    for m in re.finditer(r'pose \{\s*name: "([^"]+)".*?position \{(.*?)\}\s*orientation \{(.*?)\}',
                         txt, re.S):
        def field(block, k):
            f = re.search(rf'\b{k}: ([-\d.eE+]+)', block)
            return float(f.group(1)) if f else 0.0     # protobuf omits zero fields
        T = np.eye(4)
        T[:3, 3] = [field(m.group(2), k) for k in 'xyz']
        T[:3, :3] = quat_to_matrix(*[field(m.group(3), k) for k in 'xyzw'])
        poses.setdefault(m.group(1), T)
    return poses


def world_to_base():
    """Fixed transform world -> base from the reference URDF (mount on the stand)."""
    from .urdf_fk import UrdfModel
    urdf = Path(__file__).resolve().parents[1] / 'data' / 'ur3e_enme480_gazebo.urdf'
    if not urdf.exists():
        from ament_index_python.packages import get_package_share_directory
        urdf = Path(get_package_share_directory('ur3e_kinematics')) / 'data' / urdf.name
    return UrdfModel(urdf).link_pose('base', {})


def run(out, world=WORLD):
    import rclpy
    from builtin_interfaces.msg import Duration
    from control_msgs.action import FollowJointTrajectory
    from rclpy.action import ActionClient
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from sensor_msgs.msg import JointState
    from tf2_ros import Buffer, TransformListener
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

    rclpy.init()
    node = Node('gazebo_validation',
                parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
    latest = {}
    node.create_subscription(JointState, '/joint_states',
                             lambda m: latest.update(dict(zip(m.name, m.position))), 10)
    tf_buffer = Buffer()
    TransformListener(tf_buffer, node)
    client = ActionClient(node, FollowJointTrajectory,
                          '/scaled_joint_trajectory_controller/follow_joint_trajectory')
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    client.wait_for_server()
    T_wb_inv = np.linalg.inv(world_to_base())

    def wait(fut, timeout=30.0):
        t0 = time.time()
        while not fut.done():
            if time.time() - t0 > timeout:
                raise TimeoutError('action timed out')
            time.sleep(0.02)
        return fut.result()

    def move(q):
        traj = JointTrajectory(joint_names=JOINT_NAMES)
        traj.points.append(JointTrajectoryPoint(
            positions=[float(v) for v in q],
            time_from_start=Duration(sec=int(MOVE_TIME), nanosec=int(MOVE_TIME % 1 * 1e9))))
        handle = wait(client.send_goal_async(FollowJointTrajectory.Goal(trajectory=traj)))
        result = wait(handle.get_result_async(), timeout=MOVE_TIME + 20)
        time.sleep(SETTLE)
        return result.result.error_code

    def measure():
        q_meas = np.array([latest[n] for n in JOINT_NAMES])
        tf = tf_buffer.lookup_transform('base', 'tool0', rclpy.time.Time())
        t, r = tf.transform.translation, tf.transform.rotation
        T_tf = np.eye(4)
        T_tf[:3, :3] = quat_to_matrix(r.x, r.y, r.z, r.w)
        T_tf[:3, 3] = [t.x, t.y, t.z]
        g = gazebo_link_poses(world)
        T_gz = T_wb_inv @ g.get(MODEL, np.eye(4)) @ g['wrist_3_link']
        return q_meas, T_tf, T_gz

    rows = []
    for name, q_deg in FK_CONFIGS.items():
        q_cmd = np.array(q_deg, float) * D2R
        code = move(q_cmd)
        q_meas, T_tf, T_gz = measure()
        T_dh = fk(q_meas)
        rows.append(['FK', name, code, *np.round(np.degrees(q_cmd), 3), *np.round(np.degrees(q_meas), 4),
                     np.degrees(np.max(np.abs(q_meas - q_cmd))),
                     *np.round(T_dh[:3, 3], 6), *np.round(T_gz[:3, 3], 6),
                     position_error_mm(T_dh, T_gz), rotation_error_deg(T_dh, T_gz),
                     position_error_mm(T_dh, T_tf), rotation_error_deg(T_dh, T_tf), '', ''])
        node.get_logger().info(f'FK {name}: DH vs Gazebo {rows[-1][-6]:.4f} mm, {rows[-1][-5]:.4f} deg')

    for name, (p, yaw, tilt) in IK_TARGETS.items():
        T_goal = down_pose(p, yaw, tilt)
        q_ik, ok, info = ik_checked(T_goal, azimuth_seed(p))
        if not ok:
            node.get_logger().warn(f'IK {name}: no valid solution ({info}), skipped')
            continue
        code = move(q_ik)
        q_meas, T_tf, T_gz = measure()
        rows.append(['IK', name, code, *np.round(np.degrees(q_ik), 3), *np.round(np.degrees(q_meas), 4),
                     np.degrees(np.max(np.abs(q_meas - q_ik))),
                     *np.round(T_goal[:3, 3], 6), *np.round(T_gz[:3, 3], 6),
                     position_error_mm(T_gz, T_goal), rotation_error_deg(T_gz, T_goal),
                     position_error_mm(T_tf, T_goal), rotation_error_deg(T_tf, T_goal),
                     info['iterations'], position_error_mm(fk(q_ik), T_goal)])
        node.get_logger().info(f'IK {name}: Gazebo vs target {rows[-1][-6]:.4f} mm, {rows[-1][-5]:.4f} deg')

    move(HOME)
    head = (['test', 'name', 'controller error code'] + [f'q{i}_cmd [deg]' for i in range(1, 7)] +
            [f'q{i}_meas [deg]' for i in range(1, 7)] + ['max |q_meas - q_cmd| [deg]'] +
            ['x_ref', 'y_ref', 'z_ref', 'x_gazebo', 'y_gazebo', 'z_gazebo'] +
            ['pos_err_gazebo [mm]', 'rot_err_gazebo [deg]', 'pos_err_tf [mm]', 'rot_err_tf [deg]',
             'ik_iterations', 'ik_model_pos_err [mm]'])
    (out / 'data').mkdir(parents=True, exist_ok=True)
    with open(out / 'data' / 'gazebo_validation.csv', 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(head)
        w.writerows(rows)
    node.get_logger().info(f'wrote {out / "data" / "gazebo_validation.csv"}')
    rclpy.shutdown()


def plot(out):
    import matplotlib.pyplot as plt

    from .common import BLUE, INK2, ORANGE, style
    style()
    with open(out / 'data' / 'gazebo_validation.csv') as f:
        rows = list(csv.DictReader(f))
    fig, axes = plt.subplots(1, 2, figsize=(13, 4.6))
    for ax, test, ttl in ((axes[0], 'FK', 'FK in Gazebo: fk(q_measured) vs Gazebo physics pose'),
                          (axes[1], 'IK', 'IK in Gazebo: Gazebo physics pose vs IK target')):
        rs = [r for r in rows if r['test'] == test]
        names = [r['name'] for r in rs]
        pe = [1000 * float(r['pos_err_gazebo [mm]']) for r in rs]      # um
        re_ = [1000 * float(r['rot_err_gazebo [deg]']) for r in rs]    # mdeg
        y = np.arange(len(rs))
        ax.barh(y - 0.2, pe, height=0.38, color=BLUE, label='position error [µm]')
        ax.barh(y + 0.2, re_, height=0.38, color=ORANGE, label='orientation error [mdeg]')
        for yi, a, b in zip(y, pe, re_):
            ax.text(a, yi - 0.2, f' {a:.2f}', va='center', fontsize=8, color=INK2)
            ax.text(b, yi + 0.2, f' {b:.2f}', va='center', fontsize=8, color=INK2)
        ax.set_yticks(y)
        ax.set_yticklabels(names)
        ax.invert_yaxis()
        ax.set_title(ttl, fontsize=10)
        ax.set_xlabel('error (µm or mdeg; 1 µm = 0.001 mm)')
        ax.legend(fontsize=8, loc='lower right')
        ax.set_xlim(0, max(max(pe), max(re_)) * 1.35)
    fig.tight_layout()
    fig.savefig(out / 'figures' / 'gazebo_validation.png')
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', default='docs/part_a')
    parser.add_argument('--plot', action='store_true', help='only plot an existing CSV')
    parser.add_argument('--world', default=WORLD, help='Gazebo world name (ENME480 container: enme480_gazebo_cubes)')
    args, _ = parser.parse_known_args()
    out = Path(args.out)
    (out / 'figures').mkdir(parents=True, exist_ok=True)
    if args.plot:
        plot(out)
    else:
        run(out, args.world)


if __name__ == '__main__':
    main()
