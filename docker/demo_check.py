#!/usr/bin/env python3
"""Run the upstream test clients and measure what the (mock) robot actually did.

While the upstream clients run (as subprocesses), this node records the
end-effector pose (placo FK of /joint_states with the package URDF) and the
gripper commands seen by the mock gripper. Afterwards it checks:

* circle  (test_cartesian_circle): radial tracking error of the EE w.r.t. the
  commanded 5 cm circle in the X-Z plane, and that the EE returns to the start;
* pick/place (test_primitive_actions): gripper sequence open/close/open, EE pose
  at the close command = pick target (0.4,-0.2,0.05, yaw 0, top-down), EE pose at
  the release command = place target (0.4,0.2,0.05, yaw pi/2, top-down), and the
  approach height (absolute z = 0.3 m) reached in between.

Prints "[demo] RESULT: PASS|FAIL" and writes demo_summary.json to $DEMO_OUT.
"""

import json
import math
import os
import subprocess  # nosec B404 - runs the upstream ROS 2 test clients
import sys
import tempfile
import threading
import time

import numpy as np
import placo
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from std_msgs.msg import String

ARM_JOINTS = [f'fr3_joint{i}' for i in range(1, 8)]
EE = 'fr3_hand_tcp'
POS_TOL = 0.01                 # m
ANG_TOL = math.radians(3.0)    # rad


class Recorder(Node):

    def __init__(self):
        super().__init__('demo_check')
        urdf = os.path.join(get_package_share_directory('primitive_actions'),
                            'urdf', 'franka_fr3_kinematics.urdf')
        self._robot = placo.RobotWrapper(urdf, placo.Flags.collision_as_visual)
        self.lock = threading.Lock()
        self.samples = []   # (t, T_ee)
        self.events = []    # (t, text, T_ee)
        self.create_subscription(JointState, '/joint_states', self._js_cb, 50)
        self.create_subscription(
            String, '/mock_fr3/gripper_events', self._ev_cb, 10)

    def _js_cb(self, msg):
        for n in ARM_JOINTS:
            self._robot.set_joint(n, msg.position[msg.name.index(n)])
        self._robot.update_kinematics()
        T = self._robot.get_T_world_frame(EE).copy()
        with self.lock:
            self.samples.append((time.monotonic(), T))

    def _ev_cb(self, msg):
        with self.lock:
            T = self.samples[-1][1] if self.samples else np.eye(4)
            self.events.append((time.monotonic(), msg.data, T))

    def window(self, t0, t1):
        with self.lock:
            return [T for t, T in self.samples if t0 <= t <= t1]


def top_down_R(yaw):
    return Rotation.from_euler('ZX', [yaw, math.pi]).as_matrix()


def ang_err(Ra, Rb):
    return float(np.linalg.norm(Rotation.from_matrix(Ra.T @ Rb).as_rotvec()))


def run_client(name, out_dir, timeout):
    log_path = os.path.join(out_dir, f'{name}.log')
    with open(log_path, 'w', encoding='utf-8') as fh:
        proc = subprocess.run(  # nosec B603 B607 - fixed argument list
            ['ros2', 'run', 'primitive_actions', name],
            stdout=fh, stderr=subprocess.STDOUT, timeout=timeout, check=False)
    with open(log_path, encoding='utf-8') as fh:
        text = fh.read()
    print(f'---- {name} (exit {proc.returncode}) ----')
    for line in text.splitlines():
        if 'wp ' in line and 'EE=' in line:
            continue  # throttled per-waypoint feedback, keep the excerpt short
        print('  ' + line)
    return proc.returncode, text


def check_circle(rec, t0, t1, text, summary):
    Ts = rec.window(t0, t1)
    p0 = Ts[0][:3, 3]
    radius = 0.05
    centre = p0 + np.array([radius, 0.0, 0.0])
    P = np.array([T[:3, 3] for T in Ts])
    d = P - centre
    radial = np.abs(np.hypot(d[:, 0], d[:, 2]) - radius)
    # Only the samples that actually moved count as "on the circle".
    moving = np.linalg.norm(P - p0, axis=1) > 0.002
    rad_max = float(radial[moving].max()) if moving.any() else float('nan')
    rad_mean = float(radial[moving].mean()) if moving.any() else float('nan')
    y_dev = float(np.abs(P[:, 1] - p0[1]).max())
    ori = max(ang_err(Ts[0][:3, :3], T[:3, :3]) for T in Ts)
    x_span = float(P[:, 0].max() - P[:, 0].min())
    z_span = float(P[:, 2].max() - P[:, 2].min())
    close_err = float(np.linalg.norm(P[-1] - p0))
    ok = ('SUCCESS' in text and moving.any() and rad_max < POS_TOL
          and abs(x_span - 2 * radius) < POS_TOL
          and abs(z_span - 2 * radius) < POS_TOL and ori < ANG_TOL
          and close_err < POS_TOL)
    summary['circle'] = dict(
        ok=bool(ok), samples=len(Ts), radial_err_max_mm=rad_max * 1e3,
        radial_err_mean_mm=rad_mean * 1e3, y_dev_max_mm=y_dev * 1e3,
        x_span_mm=x_span * 1e3, z_span_mm=z_span * 1e3,
        orientation_dev_max_deg=math.degrees(ori), end_to_start_mm=close_err * 1e3)
    print('[demo] circle: radius 50 mm, radial error max %.2f mm mean %.2f mm, '
          'span x %.1f z %.1f mm, orientation drift %.2f deg, end-start %.2f mm -> %s'
          % (rad_max * 1e3, rad_mean * 1e3, x_span * 1e3, z_span * 1e3,
             math.degrees(ori), close_err * 1e3, 'OK' if ok else 'BAD'))
    return ok


def check_pick_place(rec, t0, t1, text, summary):
    with rec.lock:
        evs = [e for e in rec.events if t0 <= e[0] <= t1]
    kinds = ['close' if 'width=0.000' in e[1] else 'open' for e in evs]
    seq_ok = kinds == ['open', 'close', 'open']
    targets = {'pick': (np.array([0.4, -0.2, 0.05]), 0.0),
               'place': (np.array([0.4, 0.2, 0.05]), math.pi / 2)}
    res = {'gripper_sequence': kinds}
    ok = seq_ok and 'Pick-and-place sequence complete.' in text
    for name, ev_idx in (('pick', 1), ('place', 2)):
        if len(evs) <= ev_idx:
            ok = False
            continue
        T = evs[ev_idx][2]
        p_t, yaw = targets[name]
        pe = float(np.linalg.norm(T[:3, 3] - p_t))
        ae = ang_err(T[:3, :3], top_down_R(yaw))
        res[name] = dict(ee=T[:3, 3].round(4).tolist(), pos_err_mm=pe * 1e3,
                         ang_err_deg=math.degrees(ae))
        ok = ok and pe < POS_TOL and ae < ANG_TOL
        print('[demo] %s: EE at gripper command %s, target %s, pos err %.2f mm, '
              'orientation err %.2f deg' % (name, T[:3, 3].round(4).tolist(),
                                             p_t.tolist(), pe * 1e3, math.degrees(ae)))
    # Between grasp and release the EE retracts to / approaches from the
    # absolute approach height (0.3 m) and must not go higher.
    zs = ([T[2, 3] for T in rec.window(evs[1][0], evs[2][0])]
          if len(evs) == 3 else [])
    zmax = max(zs) if zs else float('nan')
    res['z_max_transfer_m'] = zmax
    ok = ok and abs(zmax - 0.3) < POS_TOL
    print('[demo] gripper sequence %s, max EE z while carrying %.4f m '
          '(approach height 0.3 m)' % (kinds, zmax))
    res['ok'] = bool(ok)
    summary['pick_place'] = res
    return ok


def main():
    out_dir = os.environ.get('DEMO_OUT') or tempfile.mkdtemp(prefix='primitive_actions_demo_')
    os.makedirs(out_dir, exist_ok=True)
    rclpy.init()
    rec = Recorder()
    ex = SingleThreadedExecutor()
    ex.add_node(rec)
    spin = threading.Thread(target=ex.spin, daemon=True)
    spin.start()
    deadline = time.monotonic() + 20.0
    while not rec.samples and time.monotonic() < deadline:
        time.sleep(0.1)

    summary = {'open_loop': os.environ.get('DEMO_OPEN_LOOP', 'true')}
    t0 = time.monotonic()
    _, text = run_client('test_cartesian_circle', out_dir, 300)
    t1 = time.monotonic()
    circle_ok = check_circle(rec, t0, t1, text, summary)

    t0 = time.monotonic()
    _, text = run_client('test_primitive_actions', out_dir, 600)
    t1 = time.monotonic()
    pp_ok = check_pick_place(rec, t0, t1, text, summary)

    ok = circle_ok and pp_ok
    summary['result'] = 'PASS' if ok else 'FAIL'
    with open(os.path.join(out_dir, 'demo_summary.json'), 'w', encoding='utf-8') as fh:
        json.dump(summary, fh, indent=2)
    print(f'[demo] summary written to {out_dir}/demo_summary.json')
    print(f'[demo] RESULT: {summary["result"]}')
    ex.shutdown()
    spin.join(timeout=5.0)
    rec.destroy_node()
    rclpy.try_shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
