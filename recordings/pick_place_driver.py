#!/usr/bin/env python3
"""Scripted pick-and-place driver for the live ROS sim.

Publishes the same /ee_pose_cmd deltas + /hand_cmd a teleoperator would, steering
toward waypoints computed from ground truth (/joint_states -> local MuJoCo model).
Grasp geometry (site->pad offset, min safe height, target xy) comes from
tools/test_grasp.Rig, so it matches the benchmark's approach.

usage: pick_place_driver.py <scene>
"""
import sys, time, json
import numpy as np
import mujoco
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32, Bool

sys.path.insert(0, '/robot-arm-simulator/tools')
from test_grasp import Rig, LIFT   # noqa

scene = sys.argv[1]
rig = Rig(scene)
m, d = rig.m, mujoco.MjData(rig.m)
z_grasp = max(rig.grasp_pad_z + rig.tcp_to_pad, rig.min_site_z)
tx, ty = rig.tx, rig.ty

# qpos address by joint name (hinge/slide + freejoint parts)
jadr = {}
for j in range(m.njnt):
    n = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j)
    jadr[n] = m.jnt_qposadr[j]
free = [j for j in range(m.njnt) if m.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE]
cyl_adr = m.jnt_qposadr[free[0]]
cyl_name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, free[0])
print(f'[driver] scene={scene} grasp z={z_grasp:.3f} target=({tx:.3f},{ty:.3f}) free joint={cyl_name!r}', flush=True)


class Driver(Node):
    def __init__(self):
        super().__init__('pick_place_driver')
        self.ee = self.create_publisher(Twist, '/ee_pose_cmd', 10)
        self.hand = self.create_publisher(Float32, '/hand_cmd', 10)
        self.create_subscription(JointState, '/joint_states', self.js, 10)
        self.create_subscription(Bool, '/task_success', self.ts, 10)
        self.got = False
        self.success = False
        self.ever_success = False
        self.cmd = None

    def ts(self, msg):
        self.success = msg.data
        self.ever_success |= msg.data

    def js(self, msg):
        for n, p in zip(msg.name, msg.position):
            if n in jadr:
                d.qpos[jadr[n]] = p
            elif n.startswith(cyl_name):
                pass
        # freejoint expands to <name>_px.. entries
        for n, p in zip(msg.name, msg.position):
            for k, s in enumerate(['_px', '_py', '_pz', '_qw', '_qx', '_qy', '_qz']):
                pass
        names = dict(zip(msg.name, msg.position))
        pfx = cyl_name if cyl_name else ''
        try:
            for k, s in enumerate(['_px', '_py', '_pz', '_qx', '_qy', '_qz', '_qw']):
                v = names[pfx + s]
                d.qpos[cyl_adr + (k if k < 3 else 3 + ((k - 3 + 1) % 4))] = v
        except KeyError:
            pass
        mujoco.mj_kinematics(m, d)
        self.got = True

    def spin_for(self, t):
        end = time.time() + t
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.01)

    def ee_pos(self):
        return d.site_xpos[rig.sid].copy()

    def cyl_pos(self):
        return d.qpos[cyl_adr:cyl_adr + 3].copy()

    def move(self, wp, hand, hold=0.0, step=0.004, tol=0.004, timeout=15):
        """Walk the commanded target to wp at <= step per 20ms tick (0.2 m/s)."""
        self.hand.publish(Float32(data=float(hand)))
        wp = np.asarray(wp, float)
        t0 = time.time()
        while time.time() - t0 < timeout:
            err = wp - self.cmd
            if np.linalg.norm(err) < 1e-4 and np.linalg.norm(wp - self.ee_pos()) < tol:
                break
            dlt = err if np.linalg.norm(err) <= step else err / np.linalg.norm(err) * step
            self.cmd = self.cmd + dlt
            msg = Twist(); msg.linear.x, msg.linear.y, msg.linear.z = map(float, dlt)
            self.ee.publish(msg)
            self.spin_for(0.02)
        self.hand.publish(Float32(data=float(hand)))
        self.spin_for(hold)

    def run(self):
        while not self.got:
            rclpy.spin_once(self, timeout_sec=0.1)
        self.spin_for(1.0)
        c = self.cyl_pos()
        self.cmd = self.ee_pos()
        print(f'[driver] cylinder at {np.round(c, 3)}  ee at {np.round(self.cmd, 3)}', flush=True)
        x, y = c[0], c[1]
        z = z_grasp
        self.move([x, y, z + 0.10], 0.0, 0.5)
        self.move([x, y, z], 0.0, 0.5, step=0.003)
        self.move([x, y, z], 1.0, 1.5)                 # close
        self.move([x, y, z + LIFT], 1.0, 0.5)
        lifted = self.cyl_pos()[2] > 0.10
        print(f'[driver] lifted={lifted}', flush=True)
        self.move([tx, ty, z + LIFT], 1.0, 0.5)
        self.move([tx, ty, z + 0.005], 1.0, 1.0, step=0.003)
        self.move([tx, ty, z + 0.005], 0.0, 2.0)       # release in place
        self.move([tx, ty, z + LIFT], 0.0, 1.0)
        self.spin_for(2.0)
        c = self.cyl_pos()
        err = float(np.hypot(c[0] - tx, c[1] - ty))
        res = dict(scene=scene, picked=bool(lifted), final_xyz=[round(float(v), 3) for v in c],
                   target_err_m=round(err, 4), task_success_flag=bool(self.success),
                   task_success_ever=bool(self.ever_success))
        print('[driver] RESULT ' + json.dumps(res), flush=True)


rclpy.init()
n = Driver()
try:
    n.run()
finally:
    n.destroy_node(); rclpy.shutdown()
