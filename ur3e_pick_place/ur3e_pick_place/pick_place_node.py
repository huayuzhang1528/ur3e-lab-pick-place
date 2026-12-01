"""Pick-and-place state machine (ROS 2 node).

HOME -> pregrasp -> grasp -> close gripper -> lift -> preplace -> place -> open gripper
-> retreat -> HOME.

Each arm segment is sent as one FollowJointTrajectory goal; the node waits for its result
before the gripper acts or the next segment starts. It stops on any planning error, a
rejected goal or a non-zero controller error code.

Parameters:
  config             task YAML (default: the package's config/pick_place.yaml)
  gripper            stub | hande
  controller_action  FollowJointTrajectory action of the arm controller
  log_dir            where to write the run log ('' = ~/.ros/ur3e_pick_place/<date-time>)

The run log (measured.csv: /joint_states over time; events.csv: segment and gripper
events) is what `ros2 run ur3e_pick_place plot_plan --run <log_dir>` plots.
"""

import csv
import threading
import time
from datetime import datetime
from pathlib import Path

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from ur3e_kinematics.kinematics import JOINT_NAMES

from .grasp_poses import load_config
from .gripper import make_gripper
from .planner import PlanError, plan_pick_place


FINGER_JOINT = 'robotiq_hande_left_finger_joint'


def duration_msg(t):
    return Duration(sec=int(t), nanosec=int(round((t % 1) * 1e9)) % 1_000_000_000)


def to_trajectory(seg):
    """Segment -> JointTrajectory. Point 0 (= where the arm already is) is left out."""
    traj = JointTrajectory(joint_names=JOINT_NAMES)
    for t, q, qd in zip(seg.t[1:], seg.q[1:], seg.qd[1:]):
        traj.points.append(JointTrajectoryPoint(positions=[float(v) for v in q],
                                                velocities=[float(v) for v in qd],
                                                time_from_start=duration_msg(float(t))))
    return traj


class PickPlace(Node):
    def __init__(self):
        super().__init__('pick_place')
        self.declare_parameter('config', '')
        self.declare_parameter('gripper', 'stub')
        self.declare_parameter('controller_action',
                               '/scaled_joint_trajectory_controller/follow_joint_trajectory')
        self.declare_parameter('log_dir', '')

        cfg_path = self.get_parameter('config').value or None
        self.cfg = load_config(cfg_path)
        action = self.get_parameter('controller_action').value
        self.client = ActionClient(self, FollowJointTrajectory, action)
        kind = self.get_parameter('gripper').value
        if kind == 'hande':
            self.gripper = make_gripper('hande', node=self, clock=self.now,
                                        read_position=lambda: self.finger, **self.cfg['hande'])
        else:
            self.gripper = make_gripper(kind, wait=self.cfg['gripper_wait'],
                                        log=self.get_logger().info, clock=self.now)

        self.q_meas = None
        self.finger = float('nan')          # Hand-E left finger joint [m], if published
        self.segment = 'start'
        self.measured, self.events = [], []
        self.lock = threading.Lock()
        self.create_subscription(JointState, '/joint_states', self.on_joint_states, 50)

        log_dir = self.get_parameter('log_dir').value
        self.log_dir = Path(log_dir).expanduser() if log_dir else (
            Path.home() / '.ros' / 'ur3e_pick_place' / datetime.now().strftime('%Y%m%d_%H%M%S'))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_joint_states(self, msg):
        pos = dict(zip(msg.name, msg.position))
        if not all(n in pos for n in JOINT_NAMES):
            return
        q = np.array([pos[n] for n in JOINT_NAMES])
        with self.lock:
            self.q_meas = q
            self.finger = pos.get(FINGER_JOINT, float('nan'))
            self.measured.append((self.now(), self.segment, *q, self.finger))

    def event(self, what):
        self.events.append((self.now(), what))
        self.get_logger().info(what)

    # -- blocking helpers, called from the main thread while an executor spins -------------
    def wait_for(self, fut, timeout):
        t0 = time.monotonic()
        while not fut.done():
            if time.monotonic() - t0 > timeout:
                raise TimeoutError('timed out waiting for the controller')
            time.sleep(0.01)
        return fut.result()

    def execute(self, seg):
        with self.lock:
            self.segment = seg.name
        self.event(f'segment {seg.name} start ({seg.duration:.1f} s, {len(seg.t)} points)')
        goal = FollowJointTrajectory.Goal(trajectory=to_trajectory(seg))
        handle = self.wait_for(self.client.send_goal_async(goal), 10.0)
        if not handle.accepted:
            raise RuntimeError(f'{seg.name}: goal rejected by the controller')
        result = self.wait_for(handle.get_result_async(), seg.duration + 15.0).result
        if result.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
            raise RuntimeError(f'{seg.name}: controller error {result.error_code} '
                               f'{result.error_string}')
        self.event(f'segment {seg.name} done')

    def grip(self, what):
        ok = self.gripper.close() if what == 'close' else self.gripper.open()
        if not ok:
            raise RuntimeError(f'gripper {what} failed')
        self.event('gripper closed' if what == 'close' else 'gripper open')

    def run(self):
        self.get_logger().info(f'waiting for {self.client._action_name} ...')
        if not self.client.wait_for_server(timeout_sec=180.0):
            raise RuntimeError('arm controller action server not available')
        t0 = time.monotonic()
        while self.q_meas is None:
            if time.monotonic() - t0 > 20.0:
                raise RuntimeError('no /joint_states received')
            time.sleep(0.05)
        if hasattr(self.gripper, 'wait_for_server') and not self.gripper.wait_for_server(60.0):
            raise RuntimeError('gripper action server not available')
        q_start = self.q_meas.copy()
        self.get_logger().info(f'start q [deg] = {np.degrees(q_start).round(1).tolist()}')

        segs = plan_pick_place(self.cfg, q_start)
        total = sum(s.duration for s in segs)
        self.get_logger().info(f'planned {len(segs)} segments, {total:.1f} s of arm motion')

        self.grip('open')
        for seg in segs:
            self.execute(seg)
            if seg.gripper_after:
                self.grip(seg.gripper_after)
                if seg.gripper_after == 'close' and hasattr(self.gripper, 'holding_something'):
                    if not self.gripper.holding_something():
                        raise RuntimeError('gripper closed on nothing: instrument missed')
        self.event('pick and place finished')

    def save_log(self):
        self.log_dir.mkdir(parents=True, exist_ok=True)
        with self.lock:
            measured = list(self.measured)
        with open(self.log_dir / 'measured.csv', 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['t', 'segment'] + JOINT_NAMES + [FINGER_JOINT])
            w.writerows(measured)
        with open(self.log_dir / 'events.csv', 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['t', 'event'])
            w.writerows(self.events)
        self.get_logger().info(f'run log written to {self.log_dir}')


def main():
    rclpy.init()
    node = PickPlace()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    ok = False
    try:
        node.run()
        ok = True
    except (PlanError, RuntimeError, TimeoutError) as e:
        node.get_logger().error(f'stopped: {e}')
    except KeyboardInterrupt:
        pass
    finally:
        node.save_log()
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
    raise SystemExit(0 if ok else 1)


if __name__ == '__main__':
    main()
