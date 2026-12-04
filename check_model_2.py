import mujoco
import numpy as np

import sys; sys.path.insert(0, '/robot-arm-simulator/src/extend_sim')
from extend_sim.scene_builder import load_robot_config, build_from_config
model = build_from_config(load_robot_config('gripper')).model

print(f"Number of actuators (na): {model.na}")
print(f"Number of joints (njnt): {model.njnt}")

for i in range(model.na):
    print(f"Actuator {i}: {mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, i)}")

mujoco.mj_saveLastXML('/tmp/last.xml', model)
with open('/tmp/last.xml', 'r') as f:
    xml_content = f.read()
    print("\nSaved XML length:", len(xml_content))
    if '<actuator>' in xml_content:
        print("Found <actuator> in saved XML")
        # Print a bit of it
        start = xml_content.find('<actuator>')
        print(xml_content[start:start+500])
    else:
        print("MISSING <actuator> in saved XML")
