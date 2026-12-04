#!/usr/bin/env python3
"""Regression test for domain randomization.

Checks the properties the design depends on:
  1. determinism  — same seed reproduces the exact scene; different seeds differ
  2. ranges       — many draws all land inside the configured bounds
  3. inertia      — a rebuild recomputes inertia (the exact thing that rules out
                    the in-place path for size/mass)
  4. integrity    — after a randomized rebuild the model is still driveable:
                    counts unchanged, every id resolves, physics steps
  5. json         — params survive the publish/parse round-trip
  6. target       — the placement target lands in range and reachable, the move
                    reaches both the model and TaskChecker, and restore() undoes
                    it (the viewer applies draws in place, episode after episode)

Run inside the container:  python3 tools/test_domain_rand.py
"""
import sys

import numpy as np
import mujoco

sys.path.insert(0, '/robot-arm-simulator/src/extend_sim')
from extend_sim.scene_builder import load_robot_config, build_from_config  # noqa: E402
from extend_sim import domain_rand  # noqa: E402
from extend_sim.task import TaskChecker  # noqa: E402

CFG = load_robot_config('gripper')
CAMS = [c['name'] for c in CFG.cameras]


def build(seed):
    p = domain_rand.draw(CFG.domain, seed, camera_names=CAMS)
    scene = build_from_config(CFG, spec_hook=lambda s: domain_rand.apply_to_spec(s, p))
    domain_rand.apply_in_place(scene.model, p)
    return p, scene.model


def fingerprint(m):
    return np.concatenate([
        m.geom_size.ravel(), m.body_mass.ravel(), m.geom_friction.ravel(),
        m.cam_pos.ravel(), m.cam_quat.ravel(), m.cam_fovy.ravel(),
        m.light_pos.ravel(), m.light_diffuse.ravel(), m.mat_rgba.ravel(),
        m.body_inertia.ravel(),
    ])


def main():
    results = []

    print('[1] determinism')
    _, m_a = build(1234)
    _, m_b = build(1234)
    _, m_c = build(9999)
    same = np.array_equal(fingerprint(m_a), fingerprint(m_b))
    diff = not np.array_equal(fingerprint(m_a), fingerprint(m_c))
    print(f'  seed 1234 twice identical: {same}')
    print(f'  seed 9999 differs:         {diff}')
    results.append(same and diff)

    print('\n[2] ranges over 200 draws')
    obj_cfg = CFG.domain['object']
    bad = []
    for s in range(200):
        p = domain_rand.draw(CFG.domain, s, camera_names=CAMS)
        for key, cfg_key in (('radius', 'radius'), ('half_height', 'half_height'),
                             ('mass', 'mass'), ('friction', 'friction_slide')):
            lo, hi = obj_cfg[cfg_key]
            v = p.obj[key]
            if not (lo <= v <= hi):
                bad.append((s, key, v))
        for rgba in p.materials.values():
            if not all(0.0 <= c <= 1.0 for c in rgba):
                bad.append((s, 'rgba', rgba))
    print(f'  out-of-range samples: {len(bad)}' + (f' e.g. {bad[:3]}' if bad else ''))
    results.append(not bad)

    print('\n[3] inertia is recomputed by the rebuild')
    # A cylinder of radius r, half-height h, mass m has Izz = m*r^2/2.
    p = domain_rand.DomainParams(obj={'radius': 0.035, 'half_height': 0.045,
                                      'mass': 0.5, 'friction': None})
    scene = build_from_config(CFG, spec_hook=lambda s: domain_rand.apply_to_spec(s, p))
    m = scene.model
    bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, 'cylinder_obj')
    izz = float(m.body_inertia[bid][2])
    expect = 0.5 * 0.5 * 0.035 ** 2
    ok_izz = abs(izz - expect) < 1e-6 and abs(float(m.body_mass[bid]) - 0.5) < 1e-9
    print(f'  Izz={izz:.6e} expected={expect:.6e} mass={float(m.body_mass[bid]):.3f} '
          f'-> {"OK" if ok_izz else "FAIL"}')
    results.append(ok_izz)

    print('\n[4] randomized model stays driveable')
    nominal = build_from_config(CFG).model
    p2, m2 = build(4242)
    counts_ok = (m2.nq, m2.nv, m2.nu) == (nominal.nq, nominal.nv, nominal.nu)
    ids_ok = all([
        mujoco.mj_name2id(m2, mujoco.mjtObj.mjOBJ_SITE, CFG.ee_site) >= 0,
        mujoco.mj_name2id(m2, mujoco.mjtObj.mjOBJ_KEY, 'scene_home') >= 0,
        all(mujoco.mj_name2id(m2, mujoco.mjtObj.mjOBJ_CAMERA, c) >= 0 for c in CAMS),
        all(mujoco.mj_name2id(m2, mujoco.mjtObj.mjOBJ_ACTUATOR, a) >= 0
            for a in CFG.hand_open),
    ])
    try:
        TaskChecker(m2)
        task_ok = True
    except ValueError:
        task_ok = False
    d2 = mujoco.MjData(m2)
    mujoco.mj_resetDataKeyframe(m2, d2, mujoco.mj_name2id(m2, mujoco.mjtObj.mjOBJ_KEY, 'scene_home'))
    for _ in range(500):
        mujoco.mj_step(m2, d2)
    steps_ok = np.all(np.isfinite(d2.qpos))
    print(f'  counts unchanged={counts_ok} ids resolve={ids_ok} '
          f'TaskChecker={task_ok} 500 steps finite={steps_ok}')
    results.append(counts_ok and ids_ok and task_ok and steps_ok)

    print('\n[5] JSON round-trip')
    back = domain_rand.DomainParams.from_json(p2.to_json())
    rt_ok = back.to_json() == p2.to_json() and back.seed == p2.seed
    print(f'  round-trip identical: {rt_ok} (seed={back.seed})')
    results.append(rt_ok)

    print('\n[6] target randomization')
    tgt_cfg = CFG.domain.get('target') or {}
    lo, hi = (float(v) for v in tgt_cfg.get('reach', [0.0, 1e9]))
    bad_t = []
    for s in range(200):
        p = domain_rand.draw(CFG.domain, s, camera_names=CAMS)
        x, y = p.target['xy']
        if not (tgt_cfg['x'][0] <= x <= tgt_cfg['x'][1]
                and tgt_cfg['y'][0] <= y <= tgt_cfg['y'][1]
                and lo <= np.hypot(x, y) <= hi):
            bad_t.append((s, round(x, 3), round(y, 3)))
    # The move must reach the model AND the checker that reads it — TaskChecker
    # caches target_xy at construction, and the spawn sampler uses that cache to
    # keep the object clear of the target.
    p6, m6 = build(777)
    tid = mujoco.mj_name2id(m6, mujoco.mjtObj.mjOBJ_BODY, 'target_site')
    moved = np.allclose(m6.body_pos[tid][:2], p6.target['xy'])
    checker_ok = np.allclose(TaskChecker(m6).target_xy, p6.target['xy'])
    # A viewer applies draws in place episode after episode, so body_pos has to
    # be restorable or the target would walk across the table.
    nominal_m = build_from_config(CFG).model
    snap = domain_rand.snapshot(nominal_m)
    nominal_xy = nominal_m.body_pos[tid][:2].copy()
    domain_rand.apply_in_place(nominal_m, p6)
    domain_rand.restore(nominal_m, snap)
    restore_ok = np.allclose(nominal_m.body_pos[tid][:2], nominal_xy)
    print(f'  out-of-range/unreachable draws: {len(bad_t)}'
          + (f' e.g. {bad_t[:3]}' if bad_t else ''))
    print(f'  body_pos moved={moved} TaskChecker sees it={checker_ok} '
          f'restore() undoes it={restore_ok}')
    results.append(not bad_t and moved and checker_ok and restore_ok)

    ok = all(results)
    print(f'\n{"ALL CHECKS PASSED" if ok else "FAILURES PRESENT"} '
          f'({sum(results)}/{len(results)})')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
