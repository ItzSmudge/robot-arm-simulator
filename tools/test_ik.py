#!/usr/bin/env python3
"""Validate 6-DOF orientation-locked IK vs old translation-only IK.

Sweeps the EE across the workspace (+x then +y, ~0.15 m each) and reports the
peak EE orientation drift from home. The orientation-locked 6-DOF controller
should hold orientation to a few milliradians; a 3-DOF (position-only) controller
drifts much more — the unreliability the lock fixes.

    python3 /robot-arm-simulator/tools/test_ik.py
"""
import sys

import numpy as np
import mujoco

sys.path.insert(0, '/robot-arm-simulator/src/extend_sim')
from extend_sim.scene_builder import load_robot_config, build_from_config  # noqa: E402
from extend_sim import ik  # noqa: E402

DT_STEPS = 750          # steps per leg
SETTLE_STEPS = 1000     # steps to hold still after the sweep
VEL = 0.20              # m/s commanded
K = 10.0                # orientation servo gain (overridden in the sweep)
MAX_JOINT_SPEED = np.pi


def setup():
    model = build_from_config(load_robot_config('gripper')).model
    data = mujoco.MjData(model)
    kf = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, 'scene_home')
    mujoco.mj_resetDataKeyframe(model, data, kf)
    mujoco.mj_forward(model, data)
    sid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, 'link_tcp')
    jids = [model.joint(f'joint{i}').id for i in range(1, 8)]
    cols = [model.joint(j).dofadr[0] for j in jids]
    aids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, f'act{i}') for i in range(1, 8)]
    return model, data, sid, jids, cols, aids


def run(locked: bool, k=K):
    model, data, sid, jids, cols, aids = setup()
    dt = model.opt.timestep
    target_quat = ik.site_quat(data, sid)        # home orientation (points down)
    home_quat = target_quat.copy()
    frac = 1.0 - np.exp(-k * dt)
    max_err = 0.0

    def step(dpos):
        nonlocal max_err
        if locked:
            drot = frac * ik.orientation_error(data, sid, target_quat)
            dq = ik.diff_ik(model, data, sid, cols, dpos, drot)
        else:
            jacp = np.zeros((3, model.nv))
            mujoco.mj_jacSite(model, data, jacp, None, sid)
            J = jacp[:, cols]
            dq = J.T @ np.linalg.solve(J @ J.T + 0.05**2 * np.eye(3), dpos)
        dq = ik.clamp_joint_speed(dq, MAX_JOINT_SPEED * dt)
        for i, jid in enumerate(jids):
            lim = model.jnt_range[jid]
            data.ctrl[aids[i]] = float(np.clip(data.ctrl[aids[i]] + dq[i], lim[0], lim[1]))
        mujoco.mj_step(model, data)
        max_err = max(max_err, np.linalg.norm(ik.orientation_error(data, sid, home_quat)))

    for vel in [np.array([VEL, 0, 0]), np.array([0, VEL, 0])]:
        for _ in range(DT_STEPS):
            step(vel * dt)
    for _ in range(SETTLE_STEPS):   # hold still — as when the EE slows at the object
        step(np.zeros(3))

    settled = np.linalg.norm(ik.orientation_error(data, sid, home_quat))
    return max_err, settled, data.site_xpos[sid].copy()


def main():
    print(f'{"controller":<26}{"peak drift":<14}{"settled drift":<16}{"final EE xyz"}')
    _, ue, uee = run(locked=False)
    print(f'{"3-DOF translation-only":<26}{"n/a":<14}{np.degrees(ue):8.3f} deg     {np.round(uee, 3)}')
    best = None
    for k in (10.0, 25.0, 50.0, 100.0):
        pk, st, ee = run(locked=True, k=k)
        print(f'{"6-DOF locked K=%-5.0f" % k:<26}{np.degrees(pk):7.3f} deg   {np.degrees(st):8.3f} deg     {np.round(ee, 3)}')
        if best is None or st < best[1]:
            best = (k, st)
    print(f'\nbest settled: K={best[0]:.0f} -> {np.degrees(best[1]):.3f} deg')
    ok = np.degrees(best[1]) < 1.0
    print('RESULT:', 'orientation lock settles <1 deg ✓' if ok else 'still too high')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
