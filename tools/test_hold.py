#!/usr/bin/env python3
"""Replicate sim_node's pose-servo loop standalone (no ROS) to check it HOLDS the
home pose with no commands, and isolate position vs orientation contributions.

    python3 /robot-arm-simulator/tools/test_hold.py
"""
import sys
import numpy as np
import mujoco

sys.path.insert(0, '/robot-arm-simulator/src/extend_sim')
from extend_sim.scene_builder import load_robot_config, build_from_config  # noqa
from extend_sim import ik  # noqa

POS_K, ORIENT_K = 10.0, 50.0
MAX_EE_SPEED, MAX_JOINT_SPEED = 0.5, np.pi


def run(orient_on, steps=3000):
    model = build_from_config(load_robot_config('gripper')).model
    data = mujoco.MjData(model)
    kf = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, 'scene_home')
    mujoco.mj_resetDataKeyframe(model, data, kf)
    mujoco.mj_forward(model, data)
    sid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, 'link_tcp')
    jids = [model.joint(f'joint{i}').id for i in range(1, 8)]
    cols = [model.joint(j).dofadr[0] for j in jids]
    aids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, f'act{i}') for i in range(1, 8)]
    dt = model.opt.timestep

    target_pos = data.site_xpos[sid].copy()
    target_quat = ik.site_quat(data, sid)
    home_pos, home_quat = target_pos.copy(), target_quat.copy()
    pf, of = 1 - np.exp(-POS_K * dt), 1 - np.exp(-ORIENT_K * dt)

    for _ in range(steps):
        dpos = pf * (target_pos - data.site_xpos[sid])
        c = MAX_EE_SPEED * dt
        if np.linalg.norm(dpos) > c:
            dpos *= c / np.linalg.norm(dpos)
        drot = of * ik.orientation_error(data, sid, target_quat) if orient_on else np.zeros(3)
        dq = ik.diff_ik(model, data, sid, cols, dpos, drot)
        dq = ik.clamp_joint_speed(dq, MAX_JOINT_SPEED * dt)
        for i, jid in enumerate(jids):
            lim = model.jnt_range[jid]
            data.ctrl[aids[i]] = float(np.clip(data.ctrl[aids[i]] + dq[i], lim[0], lim[1]))
        mujoco.mj_step(model, data)

    pos_drift = np.linalg.norm(data.site_xpos[sid] - home_pos)
    ori_drift = np.degrees(np.linalg.norm(ik.orientation_error(data, sid, home_quat)))
    return home_pos, data.site_xpos[sid].copy(), pos_drift, ori_drift


def main():
    print(f'{"mode":<20}{"home pos":<22}{"final pos":<22}{"pos drift":<12}{"ori drift"}')
    for name, on in [('orient servo OFF', False), ('orient servo ON', True)]:
        hp, fp, pd, od = run(on)
        print(f'{name:<20}{str(np.round(hp,3)):<22}{str(np.round(fp,3)):<22}{pd*1000:7.1f} mm   {od:6.2f} deg')


if __name__ == '__main__':
    sys.exit(main())
