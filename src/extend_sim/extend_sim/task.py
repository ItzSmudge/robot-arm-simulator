"""Ground-truth task-success detection for the pick-and-place task.

`sim_node` owns the authoritative MjData, so it can judge success directly from
physics state instead of inferring it from images. Success = the object is
resting on the target, upright, released, and settled. Thresholds were validated
against the `tools/test_grasp.py` benchmark (good placements land 4–11 mm from
the target; a held/carried object is moving and not released).

Object and target positions are read from the model by body name (no hardcoded
coordinates), so this works for any scene that names them.
"""
import math

import numpy as np
import mujoco


class TaskChecker:
    def __init__(self, model, *, object_body='cylinder_obj', target_body='target_site',
                 place_radius=0.05, height_tol=0.02, tilt_tol_deg=20.0,
                 lin_speed_tol=0.02, ang_speed_tol=0.5, release_below=0.2):
        self.model = model
        self.obj_bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, object_body)
        self.tgt_bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, target_body)
        if self.obj_bid < 0 or self.tgt_bid < 0:
            raise ValueError(f'task bodies not found: {object_body!r}/{target_body!r}')
        # Freejoint dof address for the object's velocity.
        jid = model.body_jntadr[self.obj_bid]
        self.obj_dofadr = model.jnt_dofadr[jid]
        # Resting centre height = the object's half-height (cylinder on its flat end).
        gid = model.body_geomadr[self.obj_bid]
        self.rest_z = float(model.geom_size[gid][1])
        # Target xy (static body) — exposed so spawn sampling can keep clear of it.
        self.target_xy = np.array(model.body_pos[self.tgt_bid][:2], dtype=float)

        self.place_radius = place_radius
        self.height_tol = height_tol
        self.cos_tilt = math.cos(math.radians(tilt_tol_deg))
        self.lin_speed_tol = lin_speed_tol
        self.ang_speed_tol = ang_speed_tol
        self.release_below = release_below

    def check(self, data, hand_cmd):
        """Return ``(success: bool, conditions: dict[str, bool])`` for the state."""
        pos = data.xpos[self.obj_bid]
        tgt = data.xpos[self.tgt_bid]
        lin = data.qvel[self.obj_dofadr:self.obj_dofadr + 3]
        ang = data.qvel[self.obj_dofadr + 3:self.obj_dofadr + 6]
        axis_z = data.xmat[self.obj_bid].reshape(3, 3)[2, 2]  # object axis · world z

        cond = {
            'on_target': math.hypot(pos[0] - tgt[0], pos[1] - tgt[1]) <= self.place_radius,
            'resting':   abs(pos[2] - self.rest_z) <= self.height_tol,
            'upright':   abs(axis_z) >= self.cos_tilt,
            'released':  hand_cmd < self.release_below,
            'stable':    (np.linalg.norm(lin) < self.lin_speed_tol
                          and np.linalg.norm(ang) < self.ang_speed_tol),
        }
        return all(cond.values()), cond
