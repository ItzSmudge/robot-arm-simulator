#!/usr/bin/env python3
"""Regression test for the physics-loop pacer and settle-on-reset.

Builds a real SimNode (physics thread runs; ROS is not spun, so the measured
CPU time is essentially the physics loop alone) and checks:

  1. settle-on-startup — objects are at rest, sitting on the ground
  2. real-time factor  — sim time tracks wall-clock time
  3. CPU cost          — the sleep+spin pacer no longer burns a whole core
  4. settle-on-reset   — same guarantees after /reset_sim

Run inside the container:  python3 tools/test_realtime.py
"""
import os
import time

import mujoco
import numpy as np
import rclpy
from std_msgs.msg import Empty

from extend_sim.sim_node import SimNode

MEASURE_S   = 5.0
RTF_TOL     = 0.02   # sim time must track wall clock within 2%
CPU_MAX     = 0.85   # fraction of one core. The point is to catch a regression
                     # to busy-waiting (which sits at 1.00); the pacer costs
                     # ~0.6 idle, less under load (sleep overshoots more, so the
                     # spin tail shrinks), hence the headroom.
REST_VEL    = 1e-3   # m/s, rad/s
REST_Z_TOL  = 2e-3   # m from the cylinder's half-height


def cpu_seconds():
    t = os.times()
    return t.user + t.system


def object_state(node):
    free_jids = [j for j in range(node.model.njnt)
                 if node.model.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE]
    with node.lock:
        qvel = np.concatenate([node.data.qvel[s].copy() for s in node.object_dof_slices])
        z = float(node.data.qpos[node.model.jnt_qposadr[free_jids[0]] + 2])
    return float(np.abs(qvel).max()), z


def check_settled(node, label, results):
    vmax, z = object_state(node)
    # The cylinder is 0.06 m tall, so at rest its centre sits at 0.03 m.
    ok_v = vmax < REST_VEL
    ok_z = abs(z - 0.03) < REST_Z_TOL
    print(f'  {label}: |qvel|max={vmax:.2e} (<{REST_VEL:.0e} {"OK" if ok_v else "FAIL"}), '
          f'z={z:.5f} (0.030±{REST_Z_TOL:.3f} {"OK" if ok_z else "FAIL"})')
    results.append(ok_v and ok_z)


def main():
    rclpy.init()
    node = SimNode()
    results = []

    print('\n[1] settle on startup')
    check_settled(node, 'object at rest', results)

    print(f'\n[2/3] real-time factor + CPU over {MEASURE_S:.0f}s')
    with node.lock:
        t_sim0 = node.data.time
    t_wall0, t_cpu0 = time.perf_counter(), cpu_seconds()
    time.sleep(MEASURE_S)
    with node.lock:
        t_sim1 = node.data.time
    wall = time.perf_counter() - t_wall0
    rtf  = (t_sim1 - t_sim0) / wall
    cpu  = (cpu_seconds() - t_cpu0) / wall

    ok_rtf = abs(rtf - 1.0) < RTF_TOL
    ok_cpu = cpu < CPU_MAX
    print(f'  real-time factor = {rtf:.4f} (1.000±{RTF_TOL} {"OK" if ok_rtf else "FAIL"})')
    print(f'  CPU = {cpu:.3f} cores (<{CPU_MAX} {"OK" if ok_cpu else "FAIL"})')
    results += [ok_rtf, ok_cpu]

    print('\n[4] settle on reset')
    node._reset_cb(Empty())
    check_settled(node, 'object at rest after reset', results)

    node.destroy_node()
    rclpy.shutdown()

    ok = all(results)
    print(f'\n{"ALL CHECKS PASSED" if ok else "FAILURES PRESENT"} '
          f'({sum(results)}/{len(results)})')
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
