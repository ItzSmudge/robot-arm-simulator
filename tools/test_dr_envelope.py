#!/usr/bin/env python3
"""Measure the object-property envelope where pick-and-place stays reliable.

Domain randomization is only useful if the task remains solvable across the
sampled range: a cylinder wider than the open pad gap (0.093 m) cannot be
grasped at all, and a very light or slippery one slips. Rather than guess the
config ranges, sweep one axis at a time with the real control stack
(`tools/test_grasp.py`'s Rig) and read the safe interval off the results.

    python3 /robot-arm-simulator/tools/test_dr_envelope.py            # all axes
    python3 /robot-arm-simulator/tools/test_dr_envelope.py radius mass
    python3 /robot-arm-simulator/tools/test_dr_envelope.py --seeds 12  # end-to-end
                          # reliability across real draws from the config ranges
    python3 /robot-arm-simulator/tools/test_dr_envelope.py --targets    # where the
                          # placement target can go and still be reliably placed on

Output feeds `domain_randomization.object` in config/robots/*.yaml.
"""
import sys

import numpy as np

sys.path.insert(0, '/robot-arm-simulator/tools')
from test_grasp import Rig  # noqa: E402

# Spread across the reach annulus rather than one spot — reliability is
# position-dependent, so a single pose would overstate the envelope.
POSITIONS = [(0.30, 0.15), (0.45, 0.15), (0.30, 0.30), (0.45, 0.30), (0.225, 0.45)]

SWEEPS = {
    # nominal: radius 0.025, half_height 0.03, mass 0.3, friction 1.2
    'radius':      ('radius',      [0.016, 0.020, 0.024, 0.028, 0.032, 0.036, 0.040, 0.044]),
    'half_height': ('half_height', [0.014, 0.016, 0.018, 0.020, 0.024, 0.030, 0.036, 0.042, 0.048]),
    'mass':        ('mass',        [0.05, 0.10, 0.20, 0.35, 0.55, 0.80, 1.10]),
    'friction':    ('friction',    [0.3, 0.5, 0.8, 1.1, 1.4, 1.8, 2.2]),
}


def run_axis(axis, key, values):
    print(f'\n=== {axis} ({len(values)} values x {len(POSITIONS)} positions)')
    print(f'{"value":>8}  {"pick":>7}  {"place":>7}   verdict')
    results = []
    for v in values:
        rig = Rig(obj={key: v})
        n_pick = n_place = 0
        for (x, y) in POSITIONS:
            picked, placed, _ = rig.attempt(x, y)
            n_pick += bool(picked)
            n_place += bool(placed)
        n = len(POSITIONS)
        ok = (n_place == n)
        results.append((v, n_pick, n_place, ok))
        print(f'{v:>8.3f}  {n_pick:>3}/{n}  {n_place:>3}/{n}   {"OK" if ok else "degraded"}')

    good = [v for v, _, _, ok in results if ok]
    if good:
        print(f'  -> fully reliable across [{min(good):.3f}, {max(good):.3f}]')
    else:
        print('  -> NO value was fully reliable')
    return results


def run_seeds(n):
    """Reliability across full draws from the CONFIGURED ranges.

    The per-axis sweeps vary one property at a time; this samples all of them
    together the way an episode actually would, so it is the honest headline
    number for "how reliable is the task under randomization".
    """
    from extend_sim.scene_builder import load_robot_config
    from extend_sim import domain_rand
    cfg = load_robot_config('gripper')
    print(f'\n=== {n} random draws x {len(POSITIONS)} positions')
    n_pick = n_place = n_tot = 0
    min_d = float((cfg.spawn or {}).get('min_target_dist', 0.15))
    for i in range(n):
        p = domain_rand.draw(cfg.domain, i, camera_names=[])
        tgt = p.target.get('xy')
        rig = Rig(obj=p.obj, target=tgt)
        # A draw moves the target too, so the spawns it can legally pair with
        # move with it — scoring a spawn the sim would have rejected as too
        # close would count a failure the sim can never produce.
        spawns = ([q for q in POSITIONS
                   if np.hypot(q[0] - tgt[0], q[1] - tgt[1]) >= min_d]
                  if tgt else list(POSITIONS))
        pk = pl = 0
        for (x, y) in spawns:
            picked, placed, _ = rig.attempt(x, y)
            pk += bool(picked); pl += bool(placed)
        n_pick += pk; n_place += pl; n_tot += len(spawns)
        tgt_txt = f' tgt=({tgt[0]:.2f},{tgt[1]:.2f})' if tgt else ''
        print(f'  seed {i:>3}  r={p.obj["radius"]:.3f} h={p.obj["half_height"]:.3f} '
              f'm={p.obj["mass"]:.2f} f={p.obj["friction"]:.2f}{tgt_txt}  '
              f'pick {pk}/{len(spawns)}  place {pl}/{len(spawns)}')
    print(f'\nUNDER RANDOMIZATION: pick {n_pick}/{n_tot} '
          f'({100*n_pick/n_tot:.0f}%)   place {n_place}/{n_tot} '
          f'({100*n_place/n_tot:.0f}%)')
    return 0 if n_place == n_tot else 1


def run_grid():
    """Radius x half-height grid.

    The per-axis sweeps move one property from nominal, so they cannot see an
    INTERACTION. They did not: full draws exposed placement failures on
    short-and-wide objects that neither 1-D sweep predicted. A wide object has
    less side clearance inside the open pads (gap 0.093 m), so retracting after
    release drags it — the same failure mode found on 2026-06-15, back again
    because randomization can now produce wider objects.
    """
    radii = [0.024, 0.028, 0.032, 0.036]
    heights = [0.016, 0.020, 0.026, 0.032, 0.036]
    print('\nradius x half_height  (place rate over '
          f'{len(POSITIONS)} positions)')
    print('        ' + ''.join(f'h={h:.3f} ' for h in heights))
    for r in radii:
        cells = []
        for h in heights:
            rig = Rig(obj={'radius': r, 'half_height': h})
            pl = sum(bool(rig.attempt(x, y)[1]) for (x, y) in POSITIONS)
            cells.append(f'  {pl}/{len(POSITIONS)}  ')
        print(f'r={r:.3f} ' + ''.join(cells))
    return 0


def run_targets(scene='gripper'):
    """Where can the placement TARGET go and still be placed on reliably?

    The object sweeps vary what is carried; this varies where it is carried to,
    which is a different constraint: the target must sit inside the arm's usable
    workspace with the wrist still pointing down, and far enough from the object
    to need a real transport. Each grid point is tried from the spawn positions
    that are at least `min_target_dist` away from it — a spawn nearer than that
    is one the sim would have rejected, so scoring it would understate the range.
    """
    from extend_sim.scene_builder import load_robot_config
    cfg = load_robot_config(scene)
    sp = cfg.spawn or {}
    min_d = float(sp.get('min_target_dist', 0.15))
    lo, hi = (float(v) for v in sp.get('reach', [0.28, 0.62]))
    xs = np.round(np.arange(0.15, 0.61, 0.075), 3)
    ys = np.round(np.arange(0.15, 0.61, 0.075), 3)
    print(f'\n=== target placement sweep (scene={scene}, '
          f'spawns >= {min_d} m from target)')
    print('     ' + ''.join(f'{x:<5.2f}'[:5] for x in xs))
    good = []
    for y in ys[::-1]:
        cells = []
        for x in xs:
            if not (lo <= np.hypot(x, y) <= hi):
                cells.append('  .  '); continue
            spawns = [pxy for pxy in POSITIONS
                      if np.hypot(pxy[0] - x, pxy[1] - y) >= min_d]
            if not spawns:
                cells.append('  -  '); continue
            rig = Rig(scene=scene, target=(float(x), float(y)))
            pl = sum(bool(rig.attempt(sx, sy)[1]) for (sx, sy) in spawns)
            cells.append(f' {pl}/{len(spawns)} ')
            if pl == len(spawns):
                good.append((x, y))
        print(f'y={y:.2f} ' + ''.join(cells))
    print('\nlegend: placed/attempted   .=outside reach annulus   '
          '-=no spawn far enough away')
    if good:
        gx = [g[0] for g in good]; gy = [g[1] for g in good]
        print(f'fully reliable at {len(good)} grid points: '
              f'x [{min(gx):.3f}, {max(gx):.3f}]  y [{min(gy):.3f}, {max(gy):.3f}]')
        print('NOTE: the box spanning those bounds may include a failing point — '
              'read the grid, do not just take the extremes.')
    else:
        print('NO grid point was fully reliable')
    return 0


def main():
    if sys.argv[1:2] == ['--grid']:
        return run_grid()
    if sys.argv[1:2] == ['--targets']:
        return run_targets(sys.argv[2] if len(sys.argv) > 2 else 'gripper')
    if sys.argv[1:2] == ['--seeds']:
        return run_seeds(int(sys.argv[2]) if len(sys.argv) > 2 else 10)
    axes = sys.argv[1:] or list(SWEEPS)
    summary = {}
    for axis in axes:
        if axis not in SWEEPS:
            print(f'unknown axis {axis!r}; choose from {list(SWEEPS)}')
            return 1
        key, values = SWEEPS[axis]
        summary[axis] = run_axis(axis, key, values)

    print('\n' + '=' * 60)
    print('SUGGESTED CONFIG RANGES')
    print('Where the value just outside the reliable span FAILED, the bound is')
    print('pulled in by one sweep step so the config never samples right up')
    print('against a known failure. Where nothing failed, the tested span is')
    print('reported as-is (the true limit is outside what was swept).')
    print('=' * 60)
    for axis, res in summary.items():
        good = [v for v, _, _, ok in res if ok]
        if not good:
            print(f'  {axis:12} — no reliable span found')
            continue
        vals = [v for v, _, _, _ in res]
        lo, hi = min(good), max(good)
        step = np.min(np.diff(vals)) if len(vals) > 1 else 0.0
        # Pull in only against an observed failure, not against the sweep edge.
        if any(v < lo for v in vals):
            lo += step
        if any(v > hi for v in vals):
            hi -= step
        print(f'  {axis:12} [{lo:.3f}, {hi:.3f}]')
    return 0


if __name__ == '__main__':
    sys.exit(main())
