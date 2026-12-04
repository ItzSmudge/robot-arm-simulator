#!/usr/bin/env python3
"""Auto-segment a recorded episode into subtask labels, review, optionally correct
the boundaries, and write a `subtask` column back to the Parquet.

Object trajectory is reconstructed from `observation.joint_positions` (which holds
the full qpos incl. the object freejoint); the scene model gives the object qpos
index, the target, and the resting height — nothing hardcoded.

  # review auto-segmentation (no write)
  python3 tools/label_episode.py data/episode_gripper_XXXX.parquet --dry-run
  # write labels in place
  python3 tools/label_episode.py data/episode_gripper_XXXX.parquet
  # manual correction: override a boundary frame, then write
  python3 tools/label_episode.py data/...parquet --lift-at 92 --out data/...labeled.parquet
"""
import argparse
import sys

import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq

sys.path.insert(0, '/robot-arm-simulator/src/extend_sim')
from extend_sim.scene_builder import load_robot_config, build_from_config  # noqa
from extend_sim.task import TaskChecker  # noqa
from extend_sim import labeling  # noqa
import mujoco  # noqa


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('episode')
    ap.add_argument('--out', help='output path (default: in place)')
    ap.add_argument('--scene', help='override scene (else read from metadata)')
    ap.add_argument('--grasp-at', type=int, help='override grasp-start frame')
    ap.add_argument('--lift-at', type=int, help='override lift frame')
    ap.add_argument('--place-at', type=int, help='override place frame')
    ap.add_argument('--dry-run', action='store_true', help='review only, do not write')
    a = ap.parse_args()

    t = pq.read_table(a.episode)
    md = {k.decode(): v.decode() for k, v in (t.schema.metadata or {}).items()}
    scene = a.scene or md.get('scene', 'gripper')

    # Scene ground truth: object qpos index, target xy, resting height.
    model = build_from_config(load_robot_config(scene)).model
    cyl = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, 'cylinder_joint')
    obj_qadr = int(model.jnt_qposadr[cyl])
    chk = TaskChecker(model)

    jp = t.column('observation.joint_positions').to_pylist()
    obj_xyz = np.array([row[obj_qadr:obj_qadr+3] for row in jp])
    hand = np.array(t.column('action.hand_cmd').to_pylist())
    n = len(hand)

    auto = labeling.detect_events(hand, obj_xyz, chk.target_xy, rest_z=chk.rest_z)
    t_grasp = a.grasp_at if a.grasp_at is not None else auto[0]
    t_lift = a.lift_at if a.lift_at is not None else auto[1]
    t_place = a.place_at if a.place_at is not None else auto[2]
    labels = labeling.labels_from_events(n, t_grasp, t_lift, t_place)

    ovr = [name for name, v in [('grasp', a.grasp_at), ('lift', a.lift_at),
                                ('place', a.place_at)] if v is not None]
    print(f'episode: {a.episode}  scene={scene}  frames={n}')
    print(f'events: grasp={t_grasp} lift={t_lift} place={t_place}'
          + (f'  (auto={auto}, overridden: {ovr})' if ovr else '  (auto)'))
    print(f'{"phase":<12}{"frames":<16}{"count"}')
    for lab, s, e in labeling.phase_spans(labels):
        print(f'{lab:<12}{f"{s}..{e-1}":<16}{e-s}')

    if a.dry_run:
        print('\n(dry run — not written)')
        return 0

    if 'subtask' in t.column_names:
        t = t.drop(['subtask'])
    t = t.append_column('subtask', pa.array(labels, type=pa.string()))
    method = 'auto:event-segmentation' + (f'+manual({",".join(ovr)})' if ovr else '')
    new_md = {k: v for k, v in (t.schema.metadata or {}).items()}
    new_md[b'subtask_method'] = method.encode()
    t = t.replace_schema_metadata(new_md)
    out = a.out or a.episode
    pq.write_table(t, out, compression='snappy')
    print(f'\nwrote subtask labels [{method}] -> {out}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
