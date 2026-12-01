"""Stand-in for the arm controller, for testing without Gazebo.

Offers a FollowJointTrajectory action server and publishes /joint_states at 100 Hz. A goal
is played back in real time (cubic Hermite interpolation between the points, using their
velocities), like joint_trajectory_controller does, and then reports SUCCESSFUL. It also
rejects goals with the wrong joints, like the real controller.

Parameters: action (server name), initial_positions (6 joint angles [rad]; default = the UR
Gazebo sim's start pose, so the "to_home" segment is exercised).
"""

import threading
import time

import numpy as np
import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from ur3e_kinematics.kinematics import JOINT_NAMES

from .planner import UR_SIM_START


def hermite(t, t0, t1, p0, p1, v0, v1):
    h = t1 - t0
    s = (t - t0) / h
    h00, h10 = 2 * s**3 - 3 * s**2 + 1, s**3 - 2 * s**2 + s
    h01, h11 = -2 * s**3 + 3 * s**2, s**3 - s**2
    return h00 * p0 + h10 * h * v0 + h01 * p1 + h11 * h * v1


class MockController(Node):
    def __init__(self):
        super().__init__('mock_controller')
        self.declare_parameter('action', '/joint_trajectory_controller/follow_joint_trajectory')
        self.declare_parameter('initial_positions', UR_SIM_START)
        self.q = np.array(self.get_parameter('initial_positions').value, float)
        self.lock = threading.Lock()
        self.pub = self.create_publisher(JointState, '/joint_states', 10)
        self.create_timer(0.01, self.publish)
        group = ReentrantCallbackGroup()
        ActionServer(self, FollowJointTrajectory, self.get_parameter('action').value,
                     execute_callback=self.execute, goal_callback=self.on_goal,
                     cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=group)
        self.get_logger().info('mock arm controller ready')

    def publish(self):
        msg = JointState(name=JOINT_NAMES)
        msg.header.stamp = self.get_clock().now().to_msg()
        with self.lock:
            msg.position = [float(v) for v in self.q]
        self.pub.publish(msg)

    def on_goal(self, goal):
        names = list(goal.trajectory.joint_names)
        if sorted(names) != sorted(JOINT_NAMES) or not goal.trajectory.points:
            self.get_logger().warn(f'rejecting goal with joints {names}')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def execute(self, handle):
        traj = handle.request.trajectory
        order = [list(traj.joint_names).index(n) for n in JOINT_NAMES]
        with self.lock:
            q0 = self.q.copy()
        T = [0.0] + [p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 for p in traj.points]
        P = [q0] + [np.array(p.positions)[order] for p in traj.points]
        V = [np.zeros(6)] + [np.array(p.velocities)[order] if p.velocities else np.zeros(6)
                             for p in traj.points]
        start = time.monotonic()
        k = 0
        while True:
            if handle.is_cancel_requested:
                handle.canceled()
                return FollowJointTrajectory.Result()
            t = time.monotonic() - start
            if t >= T[-1]:
                break
            while T[k + 1] < t:
                k += 1
            q = hermite(t, T[k], T[k + 1], P[k], P[k + 1], V[k], V[k + 1])
            with self.lock:
                self.q = q
            time.sleep(0.005)
        with self.lock:
            self.q = P[-1].copy()
        handle.succeed()
        return FollowJointTrajectory.Result(error_code=FollowJointTrajectory.Result.SUCCESSFUL)


def main():
    rclpy.init()
    node = MockController()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
