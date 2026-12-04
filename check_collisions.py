import mujoco
import numpy as np

import sys; sys.path.insert(0, '/robot-arm-simulator/src/extend_sim')
from extend_sim.scene_builder import load_robot_config, build_from_config
model = build_from_config(load_robot_config('gripper')).model

print("Geoms collision info:")
for i in range(model.ngeom):
    name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, i)
    name = name if name else f"id_{i}"
    contype = model.geom_contype[i]
    conaffinity = model.geom_conaffinity[i]
    group = model.geom_group[i]
    print(f"  Geom {i}: {name:20} | group: {group} | contype: {contype:4} | conaffinity: {conaffinity:4}")
