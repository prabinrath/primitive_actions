#!/usr/bin/env python3
"""Kinematic stand-in for the Franka FR3 + gripper (replication demo only).

* Publishes /joint_states (fr3_joint1..7 + finger joints) at 200 Hz, starting at
  the same neutral posture the upstream nodes assume.
* Executes trajectory_msgs/JointTrajectory messages received on
  /fr3_arm_controller/joint_trajectory like an ideal joint_trajectory_controller:
  linear interpolation in time between points, starting from the current state
  when the message arrives (header stamp 0 = "start now").
* Serves /franka_gripper/grasp (franka_msgs/action/Grasp) and moves the finger
  width to the commanded value at the commanded speed.
* Publishes every gripper command on /mock_fr3/gripper_events (std_msgs/String)
  so the demo checker can verify the pick/place gripper sequence.
"""

import threading
import time

import numpy as np
import rclpy
from rclpy.action import ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory

from franka_msgs.action import Grasp

ARM_JOINTS = [f'fr3_joint{i}' for i in range(1, 8)]
NEUTRAL = [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785]


class MockFR3(Node):

    def __init__(self):
        super().__init__('mock_fr3')
        self._lock = threading.Lock()
        self._q = np.array(NEUTRAL, dtype=float)
        self._traj = None  # (t0, times[N], positions[N,7], q_start)
        self._width = 0.08
        cb = ReentrantCallbackGroup()

        self._js_pub = self.create_publisher(JointState, '/joint_states', 10)
        self._ev_pub = self.create_publisher(
            String, '/mock_fr3/gripper_events', 10)
        self.create_subscription(
            JointTrajectory, '/fr3_arm_controller/joint_trajectory',
            self._traj_cb, 10, callback_group=cb)
        self._grasp_srv = ActionServer(
            self, Grasp, '/franka_gripper/grasp',
            execute_callback=self._grasp_cb, callback_group=cb)
        self.create_timer(1.0 / 200.0, self._tick, callback_group=cb)
        self.get_logger().info('Mock FR3 arm + gripper ready.')

    def _traj_cb(self, msg: JointTrajectory):
        idx = [msg.joint_names.index(n) for n in ARM_JOINTS]
        times = np.array([p.time_from_start.sec + 1e-9 * p.time_from_start.nanosec
                          for p in msg.points])
        pos = np.array([[p.positions[i] for i in idx] for p in msg.points])
        with self._lock:
            self._traj = (time.monotonic(), times, pos, self._q.copy())

    def _tick(self):
        now = time.monotonic()
        with self._lock:
            if self._traj is not None:
                t0, times, pos, q0 = self._traj
                t = now - t0
                # Prepend the start state at t=0 (as joint_trajectory_controller does).
                tt = np.concatenate([[0.0], times]) if times[0] > 0 else times
                pp = np.vstack([q0, pos]) if times[0] > 0 else pos
                if t >= tt[-1]:
                    self._q = pp[-1].copy()
                    self._traj = None
                else:
                    self._q = np.array([np.interp(t, tt, pp[:, j])
                                        for j in range(pp.shape[1])])
            q = self._q.tolist()
            w = self._width
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = ARM_JOINTS + ['fr3_finger_joint1', 'fr3_finger_joint2']
        js.position = q + [w / 2.0, w / 2.0]
        self._js_pub.publish(js)

    def _grasp_cb(self, goal_handle):
        g = goal_handle.request
        ev = String()
        ev.data = f'grasp width={g.width:.3f} force={g.force:.1f}'
        self._ev_pub.publish(ev)
        self.get_logger().info(f'Gripper command: {ev.data}')
        speed = max(g.speed, 1e-3)
        target = min(max(g.width, 0.0), 0.08)
        with self._lock:
            start = self._width
        steps = max(1, int(abs(target - start) / speed / 0.01))
        for k in range(1, steps + 1):
            with self._lock:
                self._width = start + (target - start) * k / steps
            time.sleep(0.01)
        goal_handle.succeed()
        result = Grasp.Result()
        result.success = True
        return result


def main():
    rclpy.init()
    node = MockFR3()
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
