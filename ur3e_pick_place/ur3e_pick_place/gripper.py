"""Gripper interface. StubGripper now; HandEGripper once Part B mounts the Hand-E.

Every gripper has open(), close(), is_closed() and keeps a list of (time, state) events
so plots can show when the fingers moved.
"""

import time


class StubGripper:
    """No hardware: logs the command, waits as if the fingers moved, records the event."""

    def __init__(self, wait=1.0, log=print, clock=time.time, sleep=time.sleep):
        self.wait, self.log, self.clock, self.sleep = wait, log, clock, sleep
        self._closed = False
        self.events = []

    def _set(self, closed):
        self.log(f'[stub gripper] {"close" if closed else "open"}')
        self.sleep(self.wait)
        self._closed = closed
        self.events.append((self.clock(), 'closed' if closed else 'open'))
        return True

    def open(self):
        return self._set(False)

    def close(self):
        return self._set(True)

    def is_closed(self):
        return self._closed


class HandEGripper:
    """Robotiq Hand-E through a GripperActionController (control_msgs/action/GripperCommand).

    The node must be spinning in another thread (the calls block until the action is done).
    A goal that ends because the fingers stalled on the object counts as success for close().
    """

    def __init__(self, node, action='/gripper_controller/gripper_cmd', open_position=0.025,
                 closed_position=0.0, max_effort=60.0, timeout=5.0, settle=0.5,
                 clock=time.time, read_position=None):
        from control_msgs.action import GripperCommand
        from rclpy.action import ActionClient
        self.node, self.clock, self.timeout, self.settle = node, clock, timeout, settle
        # measured finger joint position from /joint_states (the controller's result can be
        # reported before the fingers have actually stopped)
        self.read_position = read_position
        self.open_position, self.closed_position, self.max_effort = (
            open_position, closed_position, max_effort)
        self.GripperCommand = GripperCommand
        self.client = ActionClient(node, GripperCommand, action)
        self._closed = False
        self.events = []
        self.last_result = None
        self.position = None

    def wait_for_server(self, timeout=60.0):
        return self.client.wait_for_server(timeout_sec=timeout)

    def _wait(self, fut, timeout):
        t0 = time.monotonic()
        while not fut.done():
            if time.monotonic() - t0 > timeout:
                raise TimeoutError('gripper action timed out')
            time.sleep(0.01)
        return fut.result()

    def _move(self, position, closing):
        goal = self.GripperCommand.Goal()
        goal.command.position = float(position)
        goal.command.max_effort = float(self.max_effort)
        handle = self._wait(self.client.send_goal_async(goal), self.timeout)
        if not handle.accepted:
            raise RuntimeError('gripper goal rejected')
        res = self._wait(handle.get_result_async(), self.timeout + 5.0).result
        time.sleep(self.settle)
        self.position = self.read_position() if self.read_position else res.position
        self.last_result = res
        self.node.get_logger().info(
            f'[hande] {"close" if closing else "open"}: finger joint {self.position * 1000:.1f} mm '
            f'(gap {2 * self.position * 1000:.1f} mm), reached_goal={res.reached_goal}, '
            f'stalled={res.stalled}')
        ok = res.reached_goal or res.stalled
        if ok:
            self._closed = closing
            self.events.append((self.clock(), 'closed' if closing else 'open'))
        return ok

    def open(self):
        return self._move(self.open_position, False)

    def close(self):
        return self._move(self.closed_position, True)

    def is_closed(self):
        return self._closed

    def holding_something(self, margin=0.001):
        """After close(): True if the fingers stopped on something (neither shut nor open)."""
        return (self._closed and self.position is not None
                and self.closed_position + margin < self.position < self.open_position - margin)


def make_gripper(kind, node=None, **kwargs):
    if kind == 'stub':
        return StubGripper(**kwargs)
    if kind == 'hande':
        if node is None:
            raise ValueError('HandEGripper needs the ROS node')
        return HandEGripper(node, **kwargs)
    raise ValueError(f'unknown gripper {kind!r} (use stub or hande)')
