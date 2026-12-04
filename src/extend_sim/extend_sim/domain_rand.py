"""Domain randomization for the VLA sim.

Randomization is a **pure function of (config, seed)**: `draw()` samples every
axis without touching MuJoCo, so publishing the seed alone is enough for another
process (the viewer) or a later replay to reproduce a scene exactly.

Applying the result splits into two tiers, because MuJoCo derives some
quantities at compile time:

* **Tier 1 — `apply_in_place(model, params)`**: lighting, camera pose/fovy,
  material colours, friction. These are plain `MjModel` fields; writing them
  leaves `nq/nv/nu` untouched, so a live `MjData` stays valid.
* **Tier 2 — `apply_to_spec(spec, params)`**: object size and mass. These CANNOT
  be done in place — writing `geom_size`/`body_mass` leaves `body_inertia`
  stale (`mj_setConst` does not recompute it), giving physically wrong dynamics.
  Editing the `MjSpec` and recompiling recomputes inertia correctly.

Tier 2 therefore requires a rebuild, and tier 1 must be applied *after* it
(a rebuild resets every field to its file value).

Consumers that only need visuals (the viewer, which never steps physics) can
apply everything in place and ignore the stale inertia — nothing integrates it.
Because in-place writes are absolute offsets from the nominal model, such a
consumer must `restore()` a `snapshot()` before applying a new draw, or the
jitter accumulates across episodes.
"""
from __future__ import annotations

import colorsys
import json
from dataclasses import dataclass, field, asdict
from typing import Dict, List, Optional

import numpy as np


# --------------------------------------------------------------------------
# Parameters
# --------------------------------------------------------------------------

@dataclass
class DomainParams:
    """One episode's resolved randomization. Fully describes the scene draw."""
    seed: int = 0
    # per-light: {'pos_offset': [3], 'diffuse_scale': f}
    lights: List[dict] = field(default_factory=list)
    headlight: dict = field(default_factory=dict)      # {'diffuse': f, 'ambient': f}
    # per-camera name: {'pos_offset': [3], 'rot_axis': [3], 'rot_angle': f, 'fovy_delta': f}
    cameras: Dict[str, dict] = field(default_factory=dict)
    materials: Dict[str, list] = field(default_factory=dict)   # name -> rgba
    obj: dict = field(default_factory=dict)  # {radius, half_height, mass, friction}
    target: dict = field(default_factory=dict)  # {'xy': [x, y]} — placement target

    def to_json(self) -> str:
        return json.dumps(asdict(self), sort_keys=True)

    @staticmethod
    def from_json(s: str) -> 'DomainParams':
        return DomainParams(**json.loads(s))


def _rng_uniform(rng, spec, default=None):
    """Sample `[lo, hi]` config ranges; a scalar means 'fixed', None means skip."""
    if spec is None:
        return default
    if isinstance(spec, (int, float)):
        return float(spec)
    lo, hi = float(spec[0]), float(spec[1])
    return float(rng.uniform(lo, hi))


# --------------------------------------------------------------------------
# Draw (pure — no MuJoCo)
# --------------------------------------------------------------------------

def draw(dr_cfg: dict, seed: int, *, n_lights: int = 1,
         camera_names: Optional[List[str]] = None) -> DomainParams:
    """Sample a `DomainParams` from the config ranges for `seed`.

    `dr_cfg` is the robot YAML's `domain_randomization` block. Missing sections
    are simply not randomized, so axes can be enabled piecemeal.
    """
    rng = np.random.default_rng(seed)
    p = DomainParams(seed=int(seed))

    light = dr_cfg.get('lighting') or {}
    if light:
        jitter = float(light.get('pos_jitter', 0.0))
        for _ in range(max(n_lights, 0)):
            p.lights.append({
                'pos_offset': rng.uniform(-jitter, jitter, 3).tolist(),
                'diffuse_scale': _rng_uniform(rng, light.get('diffuse_scale'), 1.0),
            })
        p.headlight = {
            'diffuse': _rng_uniform(rng, light.get('headlight_diffuse'), None),
            'ambient': _rng_uniform(rng, light.get('headlight_ambient'), None),
        }

    cam = dr_cfg.get('cameras') or {}
    if cam and camera_names:
        skip = set(cam.get('exclude') or [])
        pos_j = float(cam.get('pos_jitter', 0.0))
        rot_j = np.radians(float(cam.get('rot_jitter_deg', 0.0)))
        fovy_j = float(cam.get('fovy_jitter', 0.0))
        for name in camera_names:
            if name in skip:
                continue
            axis = rng.normal(size=3)
            axis = (axis / np.linalg.norm(axis)) if np.linalg.norm(axis) > 1e-9 \
                else np.array([0.0, 0.0, 1.0])
            p.cameras[name] = {
                'pos_offset': rng.uniform(-pos_j, pos_j, 3).tolist(),
                'rot_axis': axis.tolist(),
                'rot_angle': float(rng.uniform(-rot_j, rot_j)),
                'fovy_delta': float(rng.uniform(-fovy_j, fovy_j)),
            }

    mats = dr_cfg.get('materials') or {}
    for mat_name, hsv in mats.items():
        h = _rng_uniform(rng, hsv.get('hue'), 0.5)
        s = _rng_uniform(rng, hsv.get('sat'), 0.8)
        v = _rng_uniform(rng, hsv.get('val'), 0.8)
        a = _rng_uniform(rng, hsv.get('alpha'), 1.0)
        r, g, b = colorsys.hsv_to_rgb(h % 1.0, np.clip(s, 0, 1), np.clip(v, 0, 1))
        p.materials[mat_name] = [float(r), float(g), float(b), float(a)]

    obj = dr_cfg.get('object') or {}
    if obj:
        p.obj = {
            'radius':      _rng_uniform(rng, obj.get('radius')),
            'half_height': _rng_uniform(rng, obj.get('half_height')),
            'mass':        _rng_uniform(rng, obj.get('mass')),
            'friction':    _rng_uniform(rng, obj.get('friction_slide')),
        }

    # Drawn LAST so adding it does not shift the rng sequence the other axes
    # consume: a seed recorded before target randomization existed still
    # reproduces the same lights, cameras, colours and object.
    tgt = dr_cfg.get('target') or {}
    if tgt:
        xy = _draw_target_xy(rng, tgt)
        if xy is not None:
            p.target = {'xy': xy}
    return p


def _draw_target_xy(rng, tgt_cfg) -> Optional[List[float]]:
    """Sample a target xy inside the configured box AND the reach annulus.

    Rejection sampling, but still a pure function of the rng: the same seed
    always draws the same point (the loop consumes a deterministic sequence).
    A target outside the arm's reach would make the episode unsolvable, so the
    annulus is a hard constraint, not a preference — after `tries` failures we
    fall back to the configured nominal rather than emit an unreachable target.
    """
    x_range = tgt_cfg.get('x')
    y_range = tgt_cfg.get('y')
    if not x_range or not y_range:
        return None
    reach = tgt_cfg.get('reach')
    lo, hi = (float(reach[0]), float(reach[1])) if reach else (0.0, np.inf)
    for _ in range(int(tgt_cfg.get('tries', 200))):
        x = float(rng.uniform(x_range[0], x_range[1]))
        y = float(rng.uniform(y_range[0], y_range[1]))
        if lo <= np.hypot(x, y) <= hi:
            return [x, y]
    fb = tgt_cfg.get('fallback', [0.35, 0.35])
    return [float(fb[0]), float(fb[1])]


# --------------------------------------------------------------------------
# Tier 2 — spec edits (require recompile; the only correct path for size/mass)
# --------------------------------------------------------------------------

def apply_to_spec(spec, params: DomainParams, *, body: str = 'cylinder_obj') -> None:
    """Apply object size/mass to the MjSpec. Caller must recompile afterwards."""
    if not params.obj:
        return
    try:
        b = spec.body(body)
    except (KeyError, ValueError):
        return
    if not b.geoms:
        return
    g = b.geoms[0]
    size = list(g.size)
    if params.obj.get('radius') is not None:
        size[0] = params.obj['radius']
    if params.obj.get('half_height') is not None:
        size[1] = params.obj['half_height']
    g.size = size
    if params.obj.get('mass') is not None:
        g.mass = params.obj['mass']
    if params.obj.get('friction') is not None:
        fr = list(g.friction)
        fr[0] = params.obj['friction']
        g.friction = fr


# --------------------------------------------------------------------------
# Tier 1 — in-place model writes
# --------------------------------------------------------------------------

_SNAP_FIELDS = ('light_pos', 'light_diffuse', 'cam_pos', 'cam_quat', 'cam_fovy',
                'mat_rgba', 'geom_size', 'geom_friction', 'body_pos')


def snapshot(model) -> dict:
    """Copy the fields `apply_in_place` writes, so they can be restored.

    In-place jitter is an offset from nominal; without restoring first, repeated
    application across episodes would accumulate (drifting cameras, ever-darker
    lights). The sim avoids this by rebuilding, but the viewer cannot.
    """
    snap = {f: getattr(model, f).copy() for f in _SNAP_FIELDS}
    snap['headlight_diffuse'] = np.array(model.vis.headlight.diffuse).copy()
    snap['headlight_ambient'] = np.array(model.vis.headlight.ambient).copy()
    return snap


def restore(model, snap: dict) -> None:
    for f in _SNAP_FIELDS:
        getattr(model, f)[:] = snap[f]
    model.vis.headlight.diffuse[:] = snap['headlight_diffuse']
    model.vis.headlight.ambient[:] = snap['headlight_ambient']


def _quat_mul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array([
        w1*w2 - x1*x2 - y1*y2 - z1*z2,
        w1*x2 + x1*w2 + y1*z2 - z1*y2,
        w1*y2 - x1*z2 + y1*w2 + z1*x2,
        w1*z2 + x1*y2 - y1*x2 + z1*w2,
    ])


def apply_in_place(model, params: DomainParams, *,
                   include_geometry: bool = True,
                   body: str = 'cylinder_obj',
                   target_body: str = 'target_site') -> None:
    """Write the tier-1 (and optionally visual geometry) fields onto `model`.

    `include_geometry` writes `geom_size` too: correct for a consumer that only
    renders (the viewer), and a harmless no-op in the sim, where the rebuilt
    model already carries that size. It does NOT fix inertia — never rely on it
    for a model that steps physics.
    """
    import mujoco  # local import keeps `draw` usable without MuJoCo

    for i, lp in enumerate(params.lights):
        if i >= model.nlight:
            break
        model.light_pos[i] = np.asarray(model.light_pos[i]) + np.array(lp['pos_offset'])
        if lp.get('diffuse_scale') is not None:
            model.light_diffuse[i] = np.clip(
                np.asarray(model.light_diffuse[i]) * lp['diffuse_scale'], 0.0, 1.0)

    if params.headlight.get('diffuse') is not None:
        model.vis.headlight.diffuse[:] = params.headlight['diffuse']
    if params.headlight.get('ambient') is not None:
        model.vis.headlight.ambient[:] = params.headlight['ambient']

    for name, c in params.cameras.items():
        cid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, name)
        if cid < 0:
            continue
        model.cam_pos[cid] = np.asarray(model.cam_pos[cid]) + np.array(c['pos_offset'])
        ang, axis = c['rot_angle'], np.array(c['rot_axis'])
        dq = np.concatenate([[np.cos(ang / 2)], np.sin(ang / 2) * axis])
        model.cam_quat[cid] = _quat_mul(dq, np.asarray(model.cam_quat[cid]))
        model.cam_fovy[cid] = float(model.cam_fovy[cid]) + c['fovy_delta']

    # The placement target is a static body, so moving it is a plain body_pos
    # write — mj_kinematics recomputes its xpos on the next forward/step. Unlike
    # the object's size this needs no recompile (no mass or inertia depends on
    # it), so it stays tier 1 and a live MjData remains valid.
    if params.target.get('xy') is not None:
        tid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, target_body)
        if tid >= 0:
            model.body_pos[tid][:2] = params.target['xy']

    for mat_name, rgba in params.materials.items():
        mid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_MATERIAL, mat_name)
        if mid >= 0:
            model.mat_rgba[mid] = rgba

    if not params.obj:
        return
    bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, body)
    if bid < 0:
        return
    gid = model.body_geomadr[bid]
    if params.obj.get('friction') is not None:
        model.geom_friction[gid][0] = params.obj['friction']
    if include_geometry:
        if params.obj.get('radius') is not None:
            model.geom_size[gid][0] = params.obj['radius']
        if params.obj.get('half_height') is not None:
            model.geom_size[gid][1] = params.obj['half_height']
