#!/usr/bin/env python3
"""
extend_sim - Headless MuJoCo simulation node for Extend Robotics VLA project
Optimized for 100Hz joint state publication and high-responsiveness IK.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSProfile, DurabilityPolicy, ReliabilityPolicy,
                      HistoryPolicy)
from sensor_msgs.msg import JointState, Image
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32, Empty, Bool, String

import mujoco
import numpy as np
import threading
import time
import array
import os
import socket

from extend_sim.scene_builder import load_robot_config, build_from_config
from extend_sim import ik
from extend_sim.task import TaskChecker
from extend_sim import domain_rand

# Force EGL for headless offscreen rendering to avoid GL conflicts with viewer process
os.environ['MUJOCO_GL'] = 'egl'

# Speed limits matching the real xArm7
MAX_EE_SPEED    = 0.5   # m/s  — max Cartesian EE speed
MAX_JOINT_SPEED = np.pi # rad/s — xArm7 rated max per joint (180 °/s)

# Smoothing/servo gains (per-step filter fraction = 1 − e^(−k·dt)).
POS_K    = 10.0   # translation smoothing (~0.1 s time constant)
ORIENT_K = 50.0   # orientation-lock servo — stiffer so the wrist holds tightly
                  # through motion and pushes past joint friction (frictionloss=1)

# Physics-loop pacing. A step costs ~75 us of the 1 ms budget, so a pure
# busy-wait burned a full core. Sleep the bulk of the remainder and spin only
# the tail: measured time.sleep overshoot is <=235 us for sub-ms requests, so a
# 250 us margin absorbs the worst case without overrunning the deadline.
#
# Costs ~0.6 cores at RTF 1.000 (vs 1.00 busy-waiting). Shrinking the margin
# helps surprisingly little (80 us -> 0.57), because the spin is NOT the main
# cost — per-step interpreter overhead and the sleep syscall dominate at 1 kHz.
# NOTE: this figure is load-dependent in a counter-intuitive direction. On a
# BUSY machine sleep overshoots more, which shortens the spin tail and *lowers*
# measured CPU; the ~0.6 figure is the idle-machine (worst) case.
SPIN_MARGIN = 250e-6  # s — busy-wait only this last slice before the deadline
MAX_LAG     = 0.05    # s — behind by more than this, resync instead of catching
                      # up step-by-step (avoids a death spiral after a stall)

# Settle-on-reset: step physics with the arm held at home so the freshly spawned
# object lands and comes to rest before the episode starts.
SETTLE_MAX_STEPS  = 1000   # 1.0 s of sim time, hard cap
SETTLE_STILL_VEL  = 1e-3   # max |qvel| over object freejoints counted as at rest
SETTLE_STILL_HOLD = 10     # consecutive still steps required

# Camera rendering runs on its own thread, NOT on a ROS timer. A 256x256
# offscreen render costs ~8 ms here (Intel iGPU; readback-bound, not fill-bound),
# so four cameras block a single-threaded executor for ~32 ms out of every
# 100 ms — which is what dragged /joint_states from its timed 150 Hz down to a
# measured ~111 Hz with 30-45 ms gaps. mjr_render releases the GIL (verified:
# a busy Python thread keeps full throughput across a render), so a dedicated
# thread genuinely overlaps with the executor instead of just moving the stall.
RENDER_HZ = 10.0


class SimNode(Node):
    def __init__(self):
        super().__init__('extend_sim_node')

        # Single-instance guard. Docker host networking means every sim_node
        # shares one ROS graph, so a second instance adds a competing publisher
        # on /joint_states stepping its own physics with its own randomized
        # cylinder — the viewer then flickers between several "settled" states
        # (root cause of the 2026-06-11 debugging session). Binding an abstract
        # unix socket is atomic and the kernel releases it automatically when the
        # process dies, so this guards against both stale orphans and two nodes
        # launched at the same instant — no lock file to go stale on a crash.
        self._instance_lock = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        try:
            self._instance_lock.bind('\0extend_sim_node')  # leading NUL = abstract namespace
        except OSError:
            raise RuntimeError(
                'Another extend_sim_node is already running on this ROS graph. '
                'Stop it first (Ctrl-C in its terminal), or clear stale orphans:\n'
                "    pkill -9 -f 'lib/extend_sim/sim_node'"
            )

        self.declare_parameter('scene', 'gripper')
        # Domain randomization is opt-in so the deterministic scene stays the
        # default: the regression benchmarks (notably test_grasp's 29/29) are
        # only meaningful against a fixed scene.
        self.declare_parameter('randomize', False)
        # Fixed seed reproduces one exact scene (replaying a recorded episode);
        # -1 draws a fresh seed per reset.
        self.declare_parameter('seed', -1)
        scene_name = self.get_parameter('scene').get_parameter_value().string_value
        self.randomize = bool(self.get_parameter('randomize').value)
        self.fixed_seed = int(self.get_parameter('seed').value)

        # Config-driven assembly: load the robot config and build the scene by
        # attaching arm + end-effector + objects into the world spec (MjSpec).
        self.cfg = load_robot_config(scene_name)
        self.get_logger().info(f'Loading scene: {scene_name} (Headless)')

        # Camera publishers are created ONCE and reused. A domain-randomized
        # reset rebuilds the model (invalidating camera ids), but recreating
        # publishers every episode would churn the ROS graph and drop subscribers.
        self.render_w = self.cfg.render_width
        self.render_h = self.cfg.render_height
        self.cam_pubs = {cam['key']: self.create_publisher(Image, cam['topic'], 10)
                         for cam in self.cfg.cameras}

        # Everything derived from the compiled model is bound in _bind_model so a
        # rebuild can re-derive it all in one call.
        self.renderer = None
        # Bumped by every _bind_model; the render thread compares against it to
        # notice a rebuilt model and swap its renderer.
        self._model_epoch = 0
        self.domain = None          # DomainParams of the current episode
        self._seed_rng = np.random.default_rng()
        self._bind_model(self._build_scene())

        # EE pose targets + incoming command buffers. Position AND orientation are
        # servoed to a target pose every step (not velocity-integrated): the IK's
        # damped solve doesn't exactly preserve position, so without a position
        # hold the orientation correction (and gravity) would slowly drift the arm
        # off — here the position error feeds back and self-corrects.
        self.hand_cmd     = 0.0
        self.ee_delta_buf = np.zeros(3)   # incoming translation deltas (m, world)
        self.ee_ang_buf   = np.zeros(3)   # incoming orientation deltas (rad, world axes)
        self.target_pos   = self.data.site_xpos[self.ee_site_id].copy()
        self.target_quat  = ik.site_quat(self.data, self.ee_site_id)
        self.lock         = threading.Lock()

        # Orientation lock (mirrors AMAS VR teleop): when True, target_quat is
        # frozen so the wrist holds its pose; when False, /ee_pose_cmd angular
        # deltas steer target_quat. Position is always servoed to target_pos.
        self.orient_lock  = True

        self._last_success = False

        # Randomize + settle the cylinder before the physics thread starts, so
        # the sim comes up with the object already at rest on the ground.
        self._randomize_cylinder()
        self._settle()
        self.target_pos  = self.data.site_xpos[self.ee_site_id].copy()
        self.target_quat = ik.site_quat(self.data, self.ee_site_id)

        # physics thread
        self.running = True
        self.physics_thread = threading.Thread(target=self._physics_loop, daemon=True)
        self.physics_thread.start()

        # camera rendering thread (owns the EGL renderer — see RENDER_HZ)
        self.render_thread = threading.Thread(target=self._render_loop, daemon=True)
        self.render_thread.start()

        # publishers (camera publishers were created above, per config)
        self.joint_pub    = self.create_publisher(JointState, '/joint_states',   10)
        self.success_pub  = self.create_publisher(Bool,       '/task_success',   10)
        # Transient-local so the viewer/recorder get the current episode's draw
        # even if they connect after the reset that produced it.
        self.domain_pub = self.create_publisher(
            String, '/domain_params',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE,
                       history=HistoryPolicy.KEEP_LAST))
        self._publish_domain()

        # subscribers
        self.create_subscription(Twist,   '/ee_pose_cmd',  self._ee_cmd_cb,      10)
        self.create_subscription(Float32, '/hand_cmd',     self._hand_cmd_cb,    10)
        self.create_subscription(Empty,   '/reset_sim',    self._reset_cb,       10)
        self.create_subscription(Bool,    '/orient_lock',  self._orient_lock_cb, 10)

        # timers
        self.create_timer(1.0/150.0, self._publish_states)   # 150Hz publication (matches real robot)
        if self.task is not None:
            self.create_timer(1.0/10.0, self._publish_success)

        self.get_logger().info(
            f'SimNode ready — scene={scene_name}, '
            f'arm_dof={len(self.arm_actuator_ids)}, hand_dof={len(self.hand_targets)}, '
            f'orient_lock={self.orient_lock}, randomize={self.randomize}'
        )

    def _build_scene(self):
        """Build the scene, drawing a new domain randomization if enabled.

        Object size/mass are applied to the MjSpec *before* compile via
        `spec_hook`, which is the only way to get consistent inertia — writing
        those fields on a compiled model leaves `body_inertia` stale.
        """
        if not self.randomize:
            self.domain = None
            return build_from_config(self.cfg)

        seed = (self.fixed_seed if self.fixed_seed >= 0
                else int(self._seed_rng.integers(0, 2**31 - 1)))
        cam_names = [c['name'] for c in self.cfg.cameras]
        self.domain = domain_rand.draw(self.cfg.domain, seed, camera_names=cam_names)
        scene = build_from_config(
            self.cfg, spec_hook=lambda spec: domain_rand.apply_to_spec(spec, self.domain))
        # Tier 1 goes on AFTER the build — a rebuild resets every field to its
        # file value, so in-place edits applied earlier would be discarded.
        domain_rand.apply_in_place(scene.model, self.domain)
        tgt = self.domain.target.get('xy')
        tgt_txt = f', target=({tgt[0]:.3f}, {tgt[1]:.3f})' if tgt else ''
        self.get_logger().info(f'Domain randomized — seed={seed}{tgt_txt}')
        return scene

    def _publish_domain(self):
        if not hasattr(self, 'domain_pub'):
            return
        payload = self.domain.to_json() if self.domain is not None else '{}'
        self.domain_pub.publish(String(data=payload))

    def _bind_model(self, scene):
        """(Re)bind every handle derived from the compiled model.

        Called at startup and again after a domain-randomized rebuild, which
        invalidates all cached ids (and the renderer, which binds to a model).
        Resets mjData to the `scene_home` keyframe. Caller must hold self.lock
        if the physics thread is already running.
        """
        self.scene = scene
        self.model = scene.model
        self.data = mujoco.MjData(self.model)

        kf_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_KEY, 'scene_home')
        mujoco.mj_resetDataKeyframe(self.model, self.data, kf_id if kf_id != -1 else 0)
        mujoco.mj_forward(self.model, self.data)  # site frames for the home orientation

        # Camera ids are cheap to resolve here; the *renderer* is not built here.
        # An EGL context belongs to the thread that created it, so the render
        # thread owns it and rebuilds it when this epoch changes.
        self.cameras = []   # list of (cam_id, publisher, key)
        for cam in self.cfg.cameras:
            cid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_CAMERA, cam['name'])
            if cid < 0:
                self.get_logger().warn(f'camera {cam["name"]!r} not in model — skipped')
                continue
            pub = self.cam_pubs.get(cam['key'])
            if pub is not None:
                self.cameras.append((cid, pub, cam['key']))
        self._model_epoch += 1

        # Arm joints/actuators come from the arm spec (any DOF count) — no magic 7.
        self.arm_joint_ids = [self.model.joint(name).id for name in scene.arm_joints]
        self.arm_actuator_ids = [
            mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, name)
            for name in scene.arm_actuators
        ]

        # Hand control: precompute (actuator_id, open_ctrl, close_ctrl) so
        # _apply_hand is a generic blend with no per-hand-type branching.
        self.hand_targets = []
        for aname, lo in self.cfg.hand_open.items():
            aid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, aname)
            if aid >= 0:
                self.hand_targets.append((aid, float(lo), float(self.cfg.hand_close[aname])))
            else:
                self.get_logger().warn(f'hand actuator {aname!r} not found in model')

        self.ee_site_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_SITE, self.cfg.ee_site
        )
        # Arm Jacobian/qvel columns, precomputed once (used every physics step).
        self.arm_dof_cols = [
            self.model.joint(jid).dofadr[0] for jid in self.arm_joint_ids
        ]

        # Actuated arm joints, as flat arrays for the per-step ctrl update: the
        # dq rows to use, the actuator ids to write, and the qpos addresses and
        # joint limits the anti-windup clamp needs (ik.integrate_ctrl).
        actuated = [(i, aid) for i, aid in enumerate(self.arm_actuator_ids) if aid != -1]
        self.act_rows = np.array([i for i, _ in actuated], dtype=int)
        self.act_ids = np.array([aid for _, aid in actuated], dtype=int)
        jids = [self.arm_joint_ids[i] for i in self.act_rows]
        self.act_qadr = np.array([self.model.jnt_qposadr[j] for j in jids], dtype=int)
        self.act_lo = self.model.jnt_range[jids, 0].copy()
        self.act_hi = self.model.jnt_range[jids, 1].copy()

        # qvel slices of every free-floating object — the settle check watches
        # these (any scene, any number of objects; no cylinder hardcoding).
        self.object_dof_slices = [
            slice(int(self.model.jnt_dofadr[j]), int(self.model.jnt_dofadr[j]) + 6)
            for j in range(self.model.njnt)
            if self.model.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE
        ]

        # Ground-truth task-success detection (object on target, upright,
        # released, settled). Built only if the scene has the task bodies.
        try:
            self.task = TaskChecker(self.model)
        except ValueError:
            self.task = None
            self.get_logger().warn('No task bodies in scene — /task_success disabled')

    def _ee_cmd_cb(self, msg: Twist):
        with self.lock:
            self.ee_delta_buf += np.array([msg.linear.x, msg.linear.y, msg.linear.z])
            self.ee_ang_buf  += np.array([msg.angular.x, msg.angular.y, msg.angular.z])

    def _hand_cmd_cb(self, msg: Float32):
        with self.lock:
            self.hand_cmd = float(np.clip(msg.data, 0.0, 1.0))

    def _orient_lock_cb(self, msg: Bool):
        with self.lock:
            self.orient_lock = bool(msg.data)
            if self.orient_lock:
                # Freeze the target at the current orientation so the lock holds
                # wherever the wrist is now (no snap-back).
                self.target_quat = ik.site_quat(self.data, self.ee_site_id)
            self.ee_ang_buf.fill(0)
        self.get_logger().info(f'Orientation lock: {"ON" if self.orient_lock else "OFF"}')

    def _reset_cb(self, msg: Empty):
        with self.lock:
            self.get_logger().info('Resetting simulation...')
            if self.randomize:
                # A fresh draw needs a recompile (object inertia), which
                # invalidates every cached id — _bind_model re-derives them and
                # resets mjData to the home keyframe.
                self._bind_model(self._build_scene())
            else:
                kf_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_KEY, 'scene_home')
                if kf_id != -1:
                    mujoco.mj_resetDataKeyframe(self.model, self.data, kf_id)
                else:
                    mujoco.mj_resetData(self.model, self.data)
            self.ee_delta_buf.fill(0)
            self.ee_ang_buf.fill(0)
            self.hand_cmd = 0.0
            self._last_success = False
            self._randomize_cylinder()
            mujoco.mj_forward(self.model, self.data)
            self._settle()
            # Re-capture the home pose as the servo targets after the reset.
            self.target_pos  = self.data.site_xpos[self.ee_site_id].copy()
            self.target_quat = ik.site_quat(self.data, self.ee_site_id)
        self._publish_domain()

    def _randomize_cylinder(self):
        """Place the object at a random reachable position clear of the target.

        Bounds come from the config `spawn` block, not constants: the reach
        annulus is arm-specific, so hardcoding it here would block adding a
        second arm. Caller must hold self.lock (or call before the physics
        thread starts).
        """
        cyl_jid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, 'cylinder_joint')
        if cyl_jid < 0:
            return  # scene has no cylinder

        sp = self.cfg.spawn or {}
        x_range = tuple(sp.get('x', (0.10, 0.60)))
        y_range = tuple(sp.get('y', (0.10, 0.60)))
        # Inside min_reach the gripper can't orient to grasp; beyond max_reach is
        # outside the reliable workspace.
        min_reach, max_reach = tuple(sp.get('reach', (0.28, 0.62)))
        # Keep the spawn clear of the target so every episode needs a real
        # transport (otherwise the object can spawn already on the target —
        # a degenerate, already-solved episode).
        min_target_dist = float(sp.get('min_target_dist', 0.15))
        # `fallback` is one [x, y] or a list of them. With a randomized target a
        # single fixed fallback can itself sit within min_target_dist of the
        # target, so several are allowed and the one farthest from the target
        # wins — the fallback must never produce the degenerate already-solved
        # episode it exists to avoid.
        fallbacks = sp.get('fallback', [0.50, 0.05])
        if not isinstance(fallbacks[0], (list, tuple)):
            fallbacks = [fallbacks]
        tgt = self.task.target_xy if self.task is not None else np.array([0.35, 0.35])

        rng = np.random.default_rng()
        for _ in range(200):
            x = rng.uniform(*x_range)
            y = rng.uniform(*y_range)
            if (min_reach <= np.hypot(x, y) <= max_reach
                    and np.hypot(x - tgt[0], y - tgt[1]) >= min_target_dist):
                break
        else:
            x, y = max(fallbacks,
                       key=lambda f: np.hypot(f[0] - tgt[0], f[1] - tgt[1]))

        # Spawn 1 mm above resting height. Read the half-height from the model
        # rather than assuming 0.03 — domain randomization resizes the object.
        gid = self.model.body_geomadr[self.model.jnt_bodyid[cyl_jid]]
        half_h = float(self.model.geom_size[gid][1])

        qadr = self.model.jnt_qposadr[cyl_jid]
        self.data.qpos[qadr:qadr+3] = [x, y, half_h + 0.001]
        self.data.qpos[qadr+3:qadr+7] = [1, 0, 0, 0]  # identity quaternion
        dadr = self.model.jnt_dofadr[cyl_jid]
        self.data.qvel[dadr:dadr+6] = 0.0              # zero velocity

        self.get_logger().info(f'Cylinder spawned at ({x:.3f}, {y:.3f})')

    def _settle(self):
        """Step physics with the arm held at home until spawned objects are at rest.

        The object spawns 1 mm above the ground, so without this the episode
        starts mid-drop: the first frames record a falling/bouncing object and
        the recorded state doesn't match the "object sitting on the table"
        premise of the task. Runs the plain integrator (no IK) — ctrl already
        holds the home pose from the keyframe, so the arm stays put.

        Caller must hold self.lock (or call before the physics thread starts).
        """
        if not self.object_dof_slices:
            return
        still = 0
        for step in range(SETTLE_MAX_STEPS):
            mujoco.mj_step(self.model, self.data)
            vmax = max(
                float(np.abs(self.data.qvel[s]).max()) for s in self.object_dof_slices
            )
            still = still + 1 if vmax < SETTLE_STILL_VEL else 0
            if still >= SETTLE_STILL_HOLD:
                self.get_logger().info(
                    f'Settled in {(step + 1) * self.model.opt.timestep:.3f} s'
                )
                return
        self.get_logger().warn(
            f'Objects still moving after {SETTLE_MAX_STEPS * self.model.opt.timestep:.2f} s '
            f'of settling — starting anyway'
        )

    def _physics_loop(self):
        target_dt = self.model.opt.timestep
        deadline = time.perf_counter() + target_dt
        while self.running:
            with self.lock:
                # Fold incoming teleop deltas into the pose targets. Translation
                # always moves target_pos; rotation moves target_quat only when
                # unlocked (locked freezes orientation).
                self.target_pos += self.ee_delta_buf
                self.ee_delta_buf.fill(0)
                if not self.orient_lock:
                    self.target_quat = ik.integrate_quat(self.target_quat, self.ee_ang_buf)
                self.ee_ang_buf.fill(0)

                hand = self.hand_cmd

                # 1st-order servo to the target pose (fraction = 1 − e^(−k·dt)).
                pos_frac = 1.0 - np.exp(-POS_K * target_dt)
                orient_frac = 1.0 - np.exp(-ORIENT_K * target_dt)

                cur_pos = self.data.site_xpos[self.ee_site_id]
                dpos = pos_frac * (self.target_pos - cur_pos)
                # Cap the per-step command to bound EE speed (never rewrite the
                # target — that would let it chase a lagging/drooping EE and lose
                # the pose hold). The servo still pulls the EE back to target_pos.
                step_cap = MAX_EE_SPEED * target_dt
                dnorm = np.linalg.norm(dpos)
                if dnorm > step_cap:
                    dpos *= step_cap / dnorm
                drot = orient_frac * ik.orientation_error(
                    self.data, self.ee_site_id, self.target_quat)

                # Mutate mjData (IK, hand, integration) under the lock so the
                # renderer / state publisher can never read it mid-step. Reading
                # the solver stack during mj_step corrupts the contact solve.
                self._apply_ik(dpos, drot)
                self._apply_hand(hand)
                mujoco.mj_step(self.model, self.data)

            # Pace to wall-clock real time against an absolute deadline (a
            # per-iteration "start + dt" wait accumulates the loop's own
            # overhead as drift). Sleep the bulk, spin only the last slice.
            now = time.perf_counter()
            if deadline - now > SPIN_MARGIN:
                time.sleep(deadline - now - SPIN_MARGIN)
            while time.perf_counter() < deadline:
                pass
            deadline += target_dt
            # A long stall (settle-on-reset, GC, scheduler) must not turn into a
            # burst of catch-up steps running faster than real time.
            if deadline < time.perf_counter() - MAX_LAG:
                deadline = time.perf_counter() + target_dt

    def _apply_ik(self, dpos: np.ndarray, drot: np.ndarray):
        # 6-DOF damped-least-squares solve over the arm joints (lam=0.05 for
        # stability near singularities), then clamp to the rated joint speed.
        dq = ik.diff_ik(self.model, self.data, self.ee_site_id,
                        self.arm_dof_cols, dpos, drot, lam=0.05)
        dq = ik.clamp_joint_speed(dq, MAX_JOINT_SPEED * self.model.opt.timestep)

        # Integrate into the position commands with anti-windup: without the
        # qpos band, an EE the arm cannot reach (pressed into the table) lets
        # ctrl run away and the arm sweeps sideways when it is freed.
        self.data.ctrl[self.act_ids] = ik.integrate_ctrl(
            self.data.ctrl[self.act_ids], self.data.qpos[self.act_qadr],
            dq[self.act_rows], self.act_lo, self.act_hi)

    def _apply_hand(self, t: float):
        # Generic: blend each hand actuator from its open (t=0) to closed (t=1)
        # ctrl. Works for a 1-DOF tendon gripper or a 12-DOF hand identically.
        for aid, lo, hi in self.hand_targets:
            self.data.ctrl[aid] = lo + t * (hi - lo)

    def _publish_success(self):
        with self.lock:
            success, _cond = self.task.check(self.data, self.hand_cmd)
        self.success_pub.publish(Bool(data=bool(success)))
        if success and not self._last_success:
            self.get_logger().info('TASK SUCCESS ✓')
        self._last_success = success

    def _publish_states(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()

        # Snapshot qpos under the lock so we read a consistent (non-mid-step) state.
        with self.lock:
            qpos = self.data.qpos.copy()

        for jid in range(self.model.njnt):
            jname = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_JOINT, jid)
            jtype = self.model.jnt_type[jid]
            qadr  = self.model.jnt_qposadr[jid]

            if jtype == mujoco.mjtJoint.mjJNT_FREE:
                # Freejoints have 7 components (3 pos, 4 quat)
                suffixes = ['_px', '_py', '_pz', '_qx', '_qy', '_qz', '_qw']
                for i, s in enumerate(suffixes):
                    msg.name.append(jname + s)
                    msg.position.append(float(qpos[qadr + i]))
            else:
                # Standard 1-DOF joints
                msg.name.append(jname)
                msg.position.append(float(qpos[qadr]))

        self.joint_pub.publish(msg)

    def _make_renderer(self):
        """Create the offscreen renderer for the current model. MUST run on the
        render thread — the EGL context it creates is bound to that thread."""
        if self.renderer is not None:
            try:
                self.renderer.close()
            except Exception:
                pass
            self.renderer = None
        try:
            self.renderer = mujoco.Renderer(self.model, self.render_h, self.render_w)
        except Exception as e:
            self.get_logger().error(f'Failed to initialize offscreen renderer: {e}')

    def _render_loop(self):
        """Render + publish every configured camera at RENDER_HZ, off the executor.

        Rendering used to be a ROS timer, so its ~32 ms per cycle blocked the
        150 Hz /joint_states timer on the single-threaded executor. Here it
        overlaps instead: mjr_render releases the GIL, and only update_scene
        (~0.1 ms) touches mjData under the lock.
        """
        epoch = -1
        period = 1.0 / RENDER_HZ
        deadline = time.perf_counter()
        while self.running:
            with self.lock:
                if epoch != self._model_epoch:
                    # A randomized reset rebuilt the model; adopt it (and its
                    # camera ids) before touching mjData with the old renderer.
                    self._make_renderer()
                    epoch = self._model_epoch
                cams = list(self.cameras)
            if self.renderer is not None:
                stamp = self.get_clock().now().to_msg()
                for cid, pub, _key in cams:
                    try:
                        # update_scene reads mjData (and its solver stack), so it
                        # must not run concurrently with mj_step. render() works on
                        # the captured mjvScene and is safe outside the lock.
                        with self.lock:
                            if epoch != self._model_epoch:
                                break   # model swapped mid-cycle — restart clean
                            self.renderer.update_scene(self.data, camera=cid)
                        img = self.renderer.render().copy()
                        msg = Image()
                        msg.header.stamp = stamp
                        msg.height, msg.width = self.render_h, self.render_w
                        msg.encoding = 'rgb8'
                        msg.step = self.render_w * 3
                        # NOTE: assigning `bytes` here costs ~19 ms per image —
                        # rclpy's uint8[] setter validates every one of the 196k
                        # elements under __debug__. An array.array('B', ...) hits
                        # the setter's fast path (no validation) and costs ~0.01 ms.
                        msg.data = array.array('B', img.tobytes())
                        pub.publish(msg)
                    except Exception:
                        pass
            deadline += period
            now = time.perf_counter()
            if deadline < now:          # fell behind (rebuild, long stall) — resync
                deadline = now + period
            time.sleep(max(0.0, deadline - now))
        # Close on this thread — the EGL context belongs to it.
        if self.renderer is not None:
            try: self.renderer.close()
            except Exception: pass
            self.renderer = None

    def destroy_node(self):
        self.running = False
        # The renderer's EGL context is owned by the render thread, so let that
        # thread close it on its way out rather than closing it from here.
        try: self.render_thread.join(timeout=1.0)
        except Exception: pass
        # Release the single-instance guard (the kernel also frees an abstract
        # socket on process exit, so this just speeds up a clean relaunch).
        try: self._instance_lock.close()
        except Exception: pass
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = SimNode()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.destroy_node()
        try: rclpy.shutdown()
        except: pass

if __name__ == '__main__':
    main()
