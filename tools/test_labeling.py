#!/usr/bin/env python3
"""Validate extend_sim.labeling.segment on a precise synthetic trajectory and on a
real traced pick-and-place from the grasp harness.

    python3 /robot-arm-simulator/tools/test_labeling.py
"""
import sys
import numpy as np

sys.path.insert(0, '/robot-arm-simulator/tools')
sys.path.insert(0, '/robot-arm-simulator/src/extend_sim')
from extend_sim.labeling import segment, phase_spans, SUBTASKS  # noqa
import test_grasp as T  # noqa

TX, TY = 0.35, 0.35
fails = 0


def check(label, cond):
    global fails
    fails += not cond
    print(f'  [{"ok" if cond else "XX"}] {label}')


def synthetic():
    print('synthetic trajectory:')
    # 0-9 approach (open, on ground @ spawn), 10-12 grasp (closed, on ground),
    # 13-19 transport (closed, lifted, moving to target), 20-29 place (over target)
    hand, obj = [], []
    for i in range(30):
        if i < 10:
            hand.append(0.0); obj.append([0.50, 0.05, 0.03])
        elif i < 13:
            hand.append(1.0); obj.append([0.50, 0.05, 0.03])
        elif i < 20:
            hand.append(1.0)
            f = (i - 13) / 7.0
            obj.append([0.50 + f*(TX-0.50), 0.05 + f*(TY-0.05), 0.16])
        else:
            hand.append(1.0 if i < 25 else 0.0); obj.append([TX, TY, 0.05])
    labels = segment(hand, obj, (TX, TY), rest_z=0.03)
    spans = phase_spans(labels)
    print('   spans:', [(l, a, b) for l, a, b in spans])
    check('phases appear in order approach,grasp,transport,place',
          [l for l, _, _ in spans] == list(SUBTASKS))
    check('approach is frames 0-9', labels[0:10] == ['approach']*10)
    check('grasp starts at frame 10', labels[10] == 'grasp' and labels[9] == 'approach')
    check('transport while lifted+moving', labels[15] == 'transport')
    check('place once over target', labels[27] == 'place')


def degenerate():
    print('degenerate (never grasped) -> all approach:')
    hand = [0.0]*10
    obj = [[0.5, 0.05, 0.03]]*10
    check('all approach', segment(hand, obj, (TX, TY)) == ['approach']*10)


def real_trajectory():
    print('real traced pick-and-place:')
    rig = T.Rig()
    trace = []
    picked, placed, _ = rig.attempt(0.50, 0.05, trace=trace)
    hand = [h for h, _ in trace][::100]               # ~1000 Hz -> 10 Hz
    obj = [q[rig.ca:rig.ca+3] for _, q in trace][::100]
    labels = segment(hand, obj, (TX, TY), rest_z=rig.m.geom_size[
        rig.m.body_geomadr[rig.m.body('cylinder_obj').id]][1])
    order = [l for l, _, _ in phase_spans(labels)]
    print(f'   picked={picked} placed={placed}  phase order: {order}')
    check('all four phases present, in order', order == list(SUBTASKS))


def main():
    synthetic(); degenerate(); real_trajectory()
    print('\nRESULT:', 'labeling correct ✓' if not fails else f'{fails} check(s) failed')
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
