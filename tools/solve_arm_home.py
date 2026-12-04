#!/usr/bin/env python3
"""Solve a scene's `arm_home` instead of guessing it.

A new arm's stock Menagerie keyframe is authored for the model standing alone,
not for this task: the UR5e's put the EE behind the robot, off the workspace
entirely. Rather than hand-tune joint angles, servo the EE to the workspace
centre with the SAME pose servo + 6-DOF IK the sim uses (tools/test_grasp.py's
Rig, i.e. extend_sim/ik.py) and read the joint angles back — so the shipped home
is a pose the controller can actually hold.

    python3 /robot-arm-simulator/tools/solve_arm_home.py --scene panda_robotiq

Prints a YAML block to paste over `arm_home` in config/robots/<scene>.yaml.
The EE orientation is whatever the scene's current home holds (the servo's
orientation lock), so point the tool down before solving if it is not already.
"""
import argparse
import sys

import numpy as np
import mujoco

sys.path.insert(0, '/robot-arm-simulator/tools')
from test_grasp import Rig  # noqa: E402
from extend_sim.scene_builder import arm_interface  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--scene', required=True)
    ap.add_argument('--pos', nargs=3, type=float, default=[0.35, 0.35, 0.35],
                    help='EE target: workspace centre, tool down (default 0.35 0.35 0.35)')
    ap.add_argument('--steps', type=int, default=6000)
    args = ap.parse_args()

    rig = Rig(args.scene)
    rig.servo(args.pos, hand=0.0, steps=args.steps)
    reached = rig.d.site_xpos[rig.sid].copy()
    err = float(np.linalg.norm(reached - np.asarray(args.pos)))
    joints, _ = arm_interface(rig.cfg.arm_xml)

    print(f'# scene={args.scene}  target={args.pos}  '
          f'reached={np.round(reached, 4).tolist()}  error={err*1000:.1f} mm')
    print('arm_home:')
    for j in joints:
        q = float(rig.d.qpos[rig.m.jnt_qposadr[rig.m.joint(j).id]])
        print(f'  {j}: {q:.5f}')
    R = rig.d.site_xmat[rig.sid].reshape(3, 3)
    tilt = np.degrees(np.arccos(np.clip(-R[2, 2], -1, 1)))
    print(f'# tool axis {tilt:.2f} deg off straight-down')
    return 0 if err < 0.005 else 1


if __name__ == '__main__':
    raise SystemExit(main())
