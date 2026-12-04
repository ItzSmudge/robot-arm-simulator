#!/usr/bin/env python3
"""
Launches an optimized MuJoCo passive viewer that mirrors the sim_node state.
Uses GLFW for GUI. High-frequency updates ensure smooth visualization.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSProfile, DurabilityPolicy, ReliabilityPolicy,
                      HistoryPolicy)
from sensor_msgs.msg import JointState
from std_msgs.msg import String

import mujoco
import mujoco.viewer
import threading
import numpy as np
import os

from extend_sim.scene_builder import load_robot_config, build_from_config
from extend_sim import domain_rand

# Force GLFW for the interactive viewer
os.environ['MUJOCO_GL'] = 'glfw'


class ViewerNode(Node):
    def __init__(self):
        super().__init__('extend_viewer_node')

        self.declare_parameter('scene', 'gripper')
        scene_name = self.get_parameter('scene').get_parameter_value().string_value

        # Build the same config-driven model sim_node uses so the qpos layout
        # mirrored from /joint_states maps 1:1.
        cfg = load_robot_config(scene_name)
        self.model = build_from_config(cfg).model
        self.data  = mujoco.MjData(self.model)
        
        # Try to load scene_home keyframe
        kf_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_KEY, 'scene_home')
        if kf_id != -1:
            mujoco.mj_resetDataKeyframe(self.model, self.data, kf_id)
        else:
            mujoco.mj_resetDataKeyframe(self.model, self.data, 0)

        self.lock = threading.Lock()

        # Nominal appearance, so each new draw is applied from a clean baseline
        # instead of accumulating jitter across episodes.
        self._nominal = domain_rand.snapshot(self.model)
        self.cfg = cfg

        # subscribe to joint states (Optimized for 100Hz)
        self.create_subscription(JointState, '/joint_states', self._joint_cb, 10)
        # Mirror the sim's domain randomization. The viewer can't adopt a REBUILT
        # model (launch_passive binds to this one, so swapping it would mean
        # closing the window), but it never steps physics — it only mirrors qpos.
        # So applying everything in place is enough: the stale inertia that makes
        # this wrong for the sim is irrelevant where nothing is integrated.
        self.create_subscription(
            String, '/domain_params', self._domain_cb,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE,
                       history=HistoryPolicy.KEEP_LAST))

        # launch passive viewer
        self.viewer_thread = threading.Thread(target=self._run_viewer, daemon=True)
        self.viewer_thread.start()

        self.get_logger().info(f'Viewer ready — scene={scene_name} (GLFW)')

    def _domain_cb(self, msg: String):
        try:
            payload = msg.data.strip()
            with self.lock:
                domain_rand.restore(self.model, self._nominal)
                if payload and payload != '{}':
                    params = domain_rand.DomainParams.from_json(payload)
                    domain_rand.apply_in_place(self.model, params)
                    self.get_logger().info(f'Applied domain draw seed={params.seed}')
                mujoco.mj_forward(self.model, self.data)
        except Exception as e:
            self.get_logger().warn(f'Could not apply domain params: {e}')

    def _joint_cb(self, msg: JointState):
        with self.lock:
            # Map names to qpos addresses
            i = 0
            while i < len(msg.name):
                name = msg.name[i]
                try:
                    if name.endswith('_px'):
                        # This is a freejoint
                        jbase = name[:-3]
                        jid = self.model.joint(jbase).id
                        qadr = self.model.jnt_qposadr[jid]
                        # Freejoints always have 7 components in qpos
                        for k in range(7):
                            self.data.qpos[qadr + k] = msg.position[i + k]
                        i += 7
                        continue
                    else:
                        # Standard 1-DOF joint
                        jid = self.model.joint(name).id
                        qadr = self.model.jnt_qposadr[jid]
                        self.data.qpos[qadr] = msg.position[i]
                except: pass
                i += 1
            mujoco.mj_forward(self.model, self.data)

    def _run_viewer(self):
        # VIEWER_HIDE_UI=1 hides the side panels (used for screen recordings).
        hide = os.environ.get('VIEWER_HIDE_UI') == '1'
        with mujoco.viewer.launch_passive(self.model, self.data,
                                          show_left_ui=not hide,
                                          show_right_ui=not hide) as v:
            if hide:
                v.cam.azimuth, v.cam.elevation, v.cam.distance = 135, -30, 1.8
                v.cam.lookat[:] = [0.3, 0.2, 0.15]
            while rclpy.ok() and v.is_running():
                with self.lock:
                    v.sync()
                # Fast sync for smooth motion
                import time
                time.sleep(1.0/150.0)


def main(args=None):
    rclpy.init(args=args)
    node = ViewerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except: pass


if __name__ == '__main__':
    main()
