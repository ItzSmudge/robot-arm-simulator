#!/usr/bin/env python3
"""End-to-end: drive the live sim_node with translation commands and confirm the
EE orientation stays locked (and that toggling the lock off frees it).

Run with a sim_node already up (scene=gripper):
    ros2 run extend_sim sim_node &   # or via launch
    python3 /robot-arm-simulator/tools/test_orient_runtime.py
"""
import sys
import time

import numpy as np
import mujoco
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool

sys.path.insert(0, '/robot-arm-simulator/src/extend_sim')
from extend_sim.scene_builder import load_robot_config, build_from_config  # noqa: E402
from extend_sim import ik  # noqa: E402


class Tester(Node):
    def __init__(self):
        super().__init__('orient_tester')
        self.model = build_from_config(load_robot_config('gripper')).model
        self.data = mujoco.MjData(self.model)
        self.sid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, 'link_tcp')
        self.latest = {}
        self.create_subscription(JointState, '/joint_states', self._cb, 10)
        self.ee = self.create_publisher(Twist, '/ee_pose_cmd', 10)
        self.lock = self.create_publisher(Bool, '/orient_lock', 10)

    def _cb(self, msg):
        self.latest = dict(zip(msg.name, msg.position))

    def ee_quat(self):
        for j in range(1, 8):
            jid = self.model.joint(f'joint{j}').id
            self.data.qpos[self.model.jnt_qposadr[jid]] = self.latest[f'joint{j}']
        mujoco.mj_forward(self.model, self.data)
        return ik.site_quat(self.data, self.sid)

    def spin(self, secs):
        t0 = time.time()
        while time.time() - t0 < secs:
            rclpy.spin_once(self, timeout_sec=0.02)

    def drive(self, axis, n=40, ang=False, pace=0.15):
        # pace ~0.15 s/step at 0.02 m ≈ 0.13 m/s — a realistic teleop approach
        # speed (well under the 0.5 m/s cap that saturates the joint-speed clamp).
        for _ in range(n):
            m = Twist()
            setattr(m.angular if ang else m.linear, axis, 0.05 if ang else 0.02)
            self.ee.publish(m)
            self.spin(pace)


def main():
    rclpy.init()
    t = Tester()
    t.spin(1.5)
    if not t.latest:
        print('no /joint_states — is sim_node running?')
        return 2
    home = t.ee_quat()

    # Phase 1: locked (default) — translation sweep (~0.16 m/leg, within reach),
    # orientation must hold.
    t.drive('x', n=8); t.drive('y', n=8)
    t.spin(2.5)  # let the servo settle (as it would when the EE slows at the object)
    t.ee_quat()  # refresh t.data from the latest joint_states before measuring
    locked_drift = np.degrees(np.linalg.norm(ik.orientation_error(t.data, t.sid, home)))

    # Phase 2: unlock, then command yaw — the EE must actually rotate.
    t.lock.publish(Bool(data=False)); t.spin(0.3)
    t.drive('z', n=20, ang=True)
    t.ee_quat()
    yawed = np.degrees(np.linalg.norm(ik.orientation_error(t.data, t.sid, home)))

    print(f'Phase 1 locked translation  -> orient drift: {locked_drift:6.2f} deg  (expect < 2)')
    print(f'Phase 2 unlocked + yaw cmd   -> orient change: {yawed:6.2f} deg  (expect > 10)')
    ok = locked_drift < 2.0 and yawed > 10.0
    print('\nRESULT:', 'lock holds AND unlock+rotate works ✓' if ok else 'FAILED')
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
