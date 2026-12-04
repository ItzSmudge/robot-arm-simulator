#!/usr/bin/env python3
"""Scripted pick harness — measures grasp success across cylinder positions using
the SAME pose-servo + 6-DOF IK control as sim_node (extend_sim/ik.py), with no
ROS. Used to baseline and tune grasp reliability.

Sequence per attempt: open hand, move above the cylinder, descend to grasp
height, close, lift — then check the cylinder rose. Reports per-position outcome.

Everything rig-specific comes from `config/robots/<scene>.yaml` (arm joints and
actuators from the arm spec, EE site, hand open/close ctrl, the reach annulus,
and the optional `grasp_pads` geoms used to measure the site→pad offset), so a
new arm or end-effector is benchmarked without touching this file:

    python3 /robot-arm-simulator/tools/test_grasp.py                # gripper (baseline)
    python3 /robot-arm-simulator/tools/test_grasp.py --scene ur5e
"""
import argparse
import sys

import numpy as np
import mujoco

sys.path.insert(0, '/robot-arm-simulator/src/extend_sim')
from extend_sim.scene_builder import load_robot_config, build_from_config, arm_interface  # noqa
from extend_sim import ik  # noqa
from extend_sim import domain_rand  # noqa

POS_K, ORIENT_K = 10.0, 50.0
MAX_EE_SPEED, MAX_JOINT_SPEED = 0.5, np.pi
LIFT = 0.15           # how high to lift
GRASP_CLEAR = 0.005   # pads sit this far above the object's mid-height to grasp
GROUND_CLEAR = 0.002  # lowest EE geom stays this far above the ground

# Scenes whose scan is an asserted regression baseline: scene -> expected score.
# `None` means "report only" — a rig still being calibrated.
BASELINE = {'gripper': 'clean', 'ur5e': 'clean', 'xarm7_robotiq': 'clean',
            'panda_robotiq': 'clean'}


class Rig:
    def __init__(self, scene='gripper', obj=None, target=None):
        """``obj`` optionally overrides the object's size/mass/friction
        (a DomainParams.obj dict), applied pre-compile so inertia is correct.
        Heights are derived from the compiled model, so the harness adapts to a
        randomized object instead of assuming the nominal 0.03 half-height.

        ``target`` optionally moves the placement target to ``(x, y)`` — the same
        in-place body_pos write domain randomization does, so a target sweep
        exercises exactly the path the sim takes."""
        cfg = load_robot_config(scene)
        self.cfg = cfg
        hook = None
        if obj:
            params = domain_rand.DomainParams(obj=obj)
            hook = lambda spec: domain_rand.apply_to_spec(spec, params)  # noqa: E731
        self.m = build_from_config(cfg, spec_hook=hook).model
        self.d = mujoco.MjData(self.m)
        self.kf = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_KEY, 'scene_home')
        self.sid = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_SITE, cfg.ee_site)
        joints, actuators = arm_interface(cfg.arm_xml)
        self.jids = [self.m.joint(j).id for j in joints]
        self.cols = [self.m.joint(j).dofadr[0] for j in joints]
        self.aids = np.array([mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_ACTUATOR, a)
                              for a in actuators])
        self.qadr = np.array([self.m.jnt_qposadr[j] for j in self.jids])
        # Hand: same open->closed blend sim_node._apply_hand uses.
        self.hand = [(mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_ACTUATOR, a),
                      float(lo), float(cfg.hand_close[a]))
                     for a, lo in cfg.hand_open.items()]
        # Task object = the first freejoint named in `objects_home`.
        obj_joint = next(iter(cfg.objects_home))
        self.cj = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_JOINT, obj_joint)
        self.ca = self.m.jnt_qposadr[self.cj]
        self.dt = self.m.opt.timestep
        # Target xy from the model (same source TaskChecker reads).
        tgt = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_BODY, 'target_site')
        if target is not None:
            self.m.body_pos[tgt][:2] = target   # static body — no recompile needed
        self.tx, self.ty = (float(v) for v in self.m.body_pos[tgt][:2])
        # Object half-height from the model — drives spawn height, grasp height
        # and the placement check, all of which used to assume 0.03.
        self.half_h = float(self.m.geom_size[self.m.body_geomadr[
            self.m.jnt_bodyid[self.cj]]][1])
        self.grasp_pad_z = self.half_h + GRASP_CLEAR
        # Vertical offset from the EE site to the finger-pad midpoint (rigid,
        # measured at home). Rigs without `grasp_pads` servo the site itself.
        self.pads = [mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_GEOM, g)
                     for g in (cfg.grasp_pads or [])]
        self.reset(0.35, 0.35)
        self.tcp_to_pad = 0.0
        if self.pads:
            pad_z = float(np.mean([self.d.geom_xpos[p][2] for p in self.pads]))
            self.tcp_to_pad = self.d.site_xpos[self.sid][2] - pad_z
        # Lowest EE-site height that keeps the end-effector off the ground.
        # Grasping a short object at its mid-height would otherwise drive the
        # fingertips through the floor: the arm is then blocked, the position
        # servo saturates against its anti-windup band, and retracting sweeps
        # the object off the target. Measured from the model, so it follows the
        # rig (the xArm gripper's fingertips sit at the TCP site; the 2F-85's
        # are 3 mm above it).
        self.min_site_z = GROUND_CLEAR - self._ee_lowest_offset()

    def _ee_lowest_offset(self):
        """Height of the lowest point of the EE relative to the EE site, at the
        home pose with the hand open (the hand's lowest state). Uses each geom's
        AABB projected into the world, so it is exact for boxes and the mesh
        bound otherwise."""
        root = self.m.site_bodyid[self.sid]
        lowest = None
        for g in range(self.m.ngeom):
            b = self.m.geom_bodyid[g]
            while b != 0 and b != root:
                b = self.m.body_parentid[b]
            if b != root:
                continue
            c, half = self.m.geom_aabb[g][:3], self.m.geom_aabb[g][3:]
            R = self.d.geom_xmat[g].reshape(3, 3)
            z = float(self.d.geom_xpos[g][2] + R[2] @ c - np.abs(R[2]) @ half)
            lowest = z if lowest is None else min(lowest, z)
        return (lowest or 0.0) - float(self.d.site_xpos[self.sid][2])

    def reset(self, x, y):
        mujoco.mj_resetDataKeyframe(self.m, self.d, self.kf)
        self.d.qpos[self.ca:self.ca+3] = [x, y, self.half_h + 0.001]
        self.d.qpos[self.ca+3:self.ca+7] = [1, 0, 0, 0]
        mujoco.mj_forward(self.m, self.d)
        self.target_quat = ik.site_quat(self.d, self.sid)

    def servo(self, target_pos, hand, steps, trace=None):
        pf, of = 1-np.exp(-POS_K*self.dt), 1-np.exp(-ORIENT_K*self.dt)
        for _ in range(steps):
            dpos = pf * (np.asarray(target_pos) - self.d.site_xpos[self.sid])
            c = MAX_EE_SPEED * self.dt
            if np.linalg.norm(dpos) > c:
                dpos *= c/np.linalg.norm(dpos)
            drot = of * ik.orientation_error(self.d, self.sid, self.target_quat)
            dq = ik.clamp_joint_speed(ik.diff_ik(self.m, self.d, self.sid, self.cols, dpos, drot),
                                      MAX_JOINT_SPEED*self.dt)
            self.d.ctrl[self.aids] = ik.integrate_ctrl(
                self.d.ctrl[self.aids], self.d.qpos[self.qadr], dq,
                self.m.jnt_range[self.jids, 0], self.m.jnt_range[self.jids, 1])
            for aid, lo, hi in self.hand:
                self.d.ctrl[aid] = lo + hand * (hi - lo)
            mujoco.mj_step(self.m, self.d)
            if trace is not None:
                trace.append((hand, self.d.qpos.copy()))   # (hand_cmd, full qpos)

    def attempt(self, x, y, trace=None):
        """Full pick-and-place. Returns (picked, placed, final_cyl_xyz)."""
        self.reset(x, y)
        # EE-site target height for the grasp, kept off the floor (see min_site_z).
        z = max(self.grasp_pad_z + self.tcp_to_pad, self.min_site_z)
        tx, ty = self.tx, self.ty
        self.servo([x, y, z+0.10], hand=0.0, steps=1500, trace=trace)  # approach above, open
        self.servo([x, y, z],      hand=0.0, steps=1500, trace=trace)  # descend
        self.servo([x, y, z],      hand=1.0, steps=1000, trace=trace)  # close
        self.servo([x, y, z+LIFT], hand=1.0, steps=1500, trace=trace)  # lift
        picked = self.d.qpos[self.ca+2] > 0.10
        # transport to the target, lower (release a touch high so the cylinder
        # drops free), open + settle in place BEFORE retracting (retracting while
        # the gripper is still closing drags the cylinder), then retract.
        self.servo([tx, ty, z+LIFT],   hand=1.0, steps=2000, trace=trace)
        self.servo([tx, ty, z+0.005],  hand=1.0, steps=1500, trace=trace)
        self.servo([tx, ty, z+0.005],  hand=0.0, steps=2000, trace=trace)
        self.servo([tx, ty, z+LIFT],   hand=0.0, steps=1200, trace=trace)
        for _ in range(500):                         # settle
            mujoco.mj_step(self.m, self.d)
        cyl = self.d.qpos[self.ca:self.ca+3].copy()
        on_target = (np.hypot(cyl[0]-tx, cyl[1]-ty) < 0.04
                     and abs(cyl[2] - self.half_h) < 0.012)
        return picked, on_target, cyl


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--scene', default='gripper', help='robot config to benchmark')
    args = ap.parse_args()

    rig = Rig(args.scene)
    lo, hi = (rig.cfg.spawn or {}).get('reach', [0.28, 0.62])
    print(f'scene={args.scene}  ee_site={rig.cfg.ee_site}  '
          f'tcp_to_pad offset = {rig.tcp_to_pad:.3f} m  '
          f'min site z = {rig.min_site_z:.3f} m')
    print(f'scanning spawn zone (reach annulus {lo}-{hi} m)...\n')
    xs = np.round(np.arange(0.15, 0.61, 0.075), 3)
    ys = np.round(np.arange(0.15, 0.61, 0.075), 3)
    n_pick = n_place = n_tot = 0
    rows = []
    for y in ys[::-1]:
        cells = []
        for x in xs:
            r = np.hypot(x, y)
            if not (lo <= r <= hi):
                cells.append(' . '); continue
            n_tot += 1
            picked, placed, _ = rig.attempt(float(x), float(y))
            n_pick += picked; n_place += placed
            cells.append(' P ' if placed else (' g ' if picked else ' X '))
        rows.append(f'y={y:.2f}  ' + ''.join(cells))
    print('     ' + ''.join(f'{x:<3.2f}'[:3].ljust(3) for x in xs))
    print('\n'.join(rows))
    print('\nlegend: P=placed  g=picked-not-placed  X=missed  .=outside reach annulus')
    print(f'\npick:  {n_pick}/{n_tot}   place: {n_place}/{n_tot}')

    # Assert the established baseline — every rig listed in BASELINE has scored a
    # clean sweep (gripper since 2026-06-15, the ur5e/xarm7 Robotiq rigs since
    # 2026-08-28, panda_robotiq since 2026-09-07),
    # so anything less is a regression, not noise. Without this the script exits 0
    # even at 0/29 and a test runner would call it a pass.
    if BASELINE.get(args.scene) != 'clean':
        print(f'RESULT: reported only (no asserted baseline for scene {args.scene!r})')
        return 0
    ok = (n_pick == n_tot and n_place == n_tot)
    print('RESULT:', 'clean sweep ✓' if ok
          else f'REGRESSION — expected {n_tot}/{n_tot} pick and place')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
