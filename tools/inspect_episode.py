#!/usr/bin/env python3
"""Summarise a recorded episode: metadata, success, and the object's trajectory.

    python3 tools/inspect_episode.py                    # newest episode in data/
    python3 tools/inspect_episode.py <file.parquet>

Reports the schema metadata the head-of-frame view doesn't show (episode
success, frame counts), plus the object's start/end height — which is how you
confirm from the *data* that an episode began with the object already at rest
rather than mid-drop.
"""
import glob
import sys

import numpy as np
import pyarrow.parquet as pq

import mujoco
from extend_sim.scene_builder import load_robot_config, build_from_config


def main():
    if len(sys.argv) > 1:
        path = sys.argv[1]
    else:
        files = sorted(glob.glob('/robot-arm-simulator/data/*.parquet'))
        if not files:
            print('no episodes in data/'); return 1
        path = max(files)
    print(f'file: {path}\n')

    t = pq.read_table(path)
    meta = {k.decode(): v.decode() for k, v in (t.schema.metadata or {}).items()}
    df = t.to_pandas()

    print('--- metadata')
    for k in ('scene', 'n_frames', 'success', 'n_success_frames',
              'img_width', 'img_height', 'jpeg_quality', 'subtask_method',
              'domain_seed'):
        if k in meta:
            print(f'  {k:18} {meta[k]}')

    dp = meta.get('domain_params', '{}')
    if dp and dp != '{}':
        import json as _json
        obj = _json.loads(dp).get('obj') or {}
        if obj:
            print('  object draw       ' + ', '.join(
                f'{k}={v:.4f}' for k, v in sorted(obj.items()) if v is not None))

    dur = df['timestamp'].iloc[-1] - df['timestamp'].iloc[0]
    print(f'\n--- frames\n  {len(df)} frames over {dur:.1f} s '
          f'({len(df)/dur:.1f} Hz)')

    if 'task_success' in df:
        ts = df['task_success'].to_numpy().astype(bool)
        print(f'  task_success: {ts.sum()} / {len(ts)} frames true')
        if ts.any():
            print(f'  first true at frame {int(np.argmax(ts))}, '
                  f'last true at frame {int(len(ts) - 1 - np.argmax(ts[::-1]))}')
        print(f'  final 3 frames: {ts[-3:].tolist()}')

    # Object height over time, read out of the recorded qpos. The object qpos
    # index comes from the scene model, so nothing here is hardcoded.
    scene = build_from_config(load_robot_config(meta.get('scene', 'gripper')))
    m = scene.model
    free = [j for j in range(m.njnt) if m.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE]
    if free:
        zi = int(m.jnt_qposadr[free[0]]) + 2
        z = np.array([q[zi] for q in df['observation.joint_positions']])
        print(f'\n--- object height (qpos[{zi}])')
        print(f'  first 5 frames: {np.round(z[:5], 5).tolist()}')
        print(f'  start {z[0]:.5f}  min {z.min():.5f}  max {z.max():.5f}  end {z[-1]:.5f}')
        drop = z[:10].max() - z[:10].min()
        print(f'  movement over first 10 frames: {drop*1000:.2f} mm '
              f'({"at rest at episode start ✓" if drop < 1e-3 else "MOVING at start"})')

    hand = df['action.hand_cmd'].to_numpy()
    print(f'\n--- gripper\n  closed on {int((hand > 0.5).sum())} frames; '
          f'final hand_cmd = {hand[-1]:.2f}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
