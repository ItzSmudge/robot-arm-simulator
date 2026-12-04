#!/usr/bin/env python3
"""Validate extend_sim.task.TaskChecker against ground-truth scenarios driven by
the grasp harness: a completed place is success; held/misplaced/untouched is not.

    python3 /robot-arm-simulator/tools/test_task.py
"""
import sys
import numpy as np
import mujoco

sys.path.insert(0, '/robot-arm-simulator/tools')
sys.path.insert(0, '/robot-arm-simulator/src/extend_sim')
import test_grasp as T  # noqa
from extend_sim.task import TaskChecker  # noqa


def main():
    rig = T.Rig()
    chk = TaskChecker(rig.m)
    z = rig.grasp_pad_z + rig.tcp_to_pad   # per-rig now: the grasp height follows the object size
    fails = 0

    def expect(label, got, want, cond=None):
        nonlocal fails
        ok = got == want
        fails += not ok
        extra = '' if cond is None else '  ' + str({k: int(v) for k, v in cond.items()})
        print(f'  [{"ok" if ok else "XX"}] {label}: success={got} (want {want}){extra}')

    # 1) untouched cylinder away from target -> not success
    rig.reset(0.50, 0.20)
    for _ in range(300):
        mujoco.mj_step(rig.m, rig.d)
    s, c = chk.check(rig.d, hand_cmd=0.0)
    expect('untouched at spawn', s, False, c)

    # 2) picked + held over target (not released, moving) -> not success
    rig.reset(0.35, 0.35)
    rig.servo([0.35, 0.35, z+0.10], 0.0, 1500); rig.servo([0.35, 0.35, z], 0.0, 1500)
    rig.servo([0.35, 0.35, z], 1.0, 1000); rig.servo([0.35, 0.35, z+T.LIFT], 1.0, 1500)
    s, c = chk.check(rig.d, hand_cmd=1.0)
    expect('held over target', s, False, c)

    # 3) full pick-and-place -> success
    picked, placed, cyl = rig.attempt(0.30, 0.45)
    s, c = chk.check(rig.d, hand_cmd=0.0)
    expect('completed place', s, True, c)

    # 4) released but off-target (drop at spawn corner) -> not success
    rig.reset(0.50, 0.20)
    rig.servo([0.50, 0.20, z+0.10], 0.0, 1200); rig.servo([0.50, 0.20, z], 0.0, 1200)
    rig.servo([0.50, 0.20, z], 1.0, 1000); rig.servo([0.50, 0.20, z+T.LIFT], 1.0, 1200)
    rig.servo([0.50, 0.20, z+0.005], 0.0, 1500)   # drop right back at spawn
    rig.servo([0.50, 0.20, z+T.LIFT], 0.0, 1000)
    for _ in range(500):
        mujoco.mj_step(rig.m, rig.d)
    s, c = chk.check(rig.d, hand_cmd=0.0)
    expect('released off-target', s, False, c)

    print('\nRESULT:', 'TaskChecker correct on all scenarios ✓' if not fails
          else f'{fails} scenario(s) wrong')
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
