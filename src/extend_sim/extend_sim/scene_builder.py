"""Config-driven scene assembly via MuJoCo MjSpec.attach.

Phase 0 foundation. Replaces the hand-fused `mjcf/scene_*.xml` files: a scene is
built at runtime by attaching an end-effector spec onto an arm spec, then
attaching that assembled robot into a shared `world.xml` chrome spec, and finally
adding a `scene_home` keyframe whose qpos layout is derived from the compiled
model (so it works for any arm+EE combination without hand-counting qpos).

Element naming is kept verbatim (``prefix=''``/``suffix=''``) so existing
`sim_node` lookups (`gripper`, `link_tcp`, `act1`-`act7`, joint names, …) keep
resolving. See `tools/build_scene_poc.py` for the equivalence check against the
old scene files.
"""
from __future__ import annotations

import os
from dataclasses import dataclass, field
from typing import List, Optional

import numpy as np
import yaml
import mujoco

# Workspace root that relative paths in robot configs resolve against. The MJCF
# assets themselves hardcode `/robot-arm-simulator/...` meshdirs, so the workspace
# location is fixed in-container; override via $EXTEND_WS if it ever moves.
WORKSPACE_ROOT = os.environ.get('EXTEND_WS', '/robot-arm-simulator')


def arm_interface(arm_xml: str):
    """Return ``(joint_names, actuator_names)`` of the bare arm spec.

    Lets `sim_node` drive IK over exactly the arm's joints/actuators without a
    hardcoded count or name list (kills the magic ``7``).
    """
    arm = mujoco.MjSpec.from_file(arm_xml)
    return [j.name for j in arm.joints], [a.name for a in arm.actuators]


def assemble_robot(arm_xml: str, ee_xml: str,
                   attach_site: str = 'attachment_site') -> mujoco.MjSpec:
    """Attach an end-effector spec onto an arm spec at ``attach_site``.

    Returns the (modified) arm spec with the EE merged in. The leftover
    attachment site is deleted to keep the result identical to a hand-fused
    model that never had such a site.
    """
    arm = mujoco.MjSpec.from_file(arm_xml)
    ee = mujoco.MjSpec.from_file(ee_xml)
    arm.attach(ee, prefix='', suffix='', site=attach_site)
    arm.delete(arm.site(attach_site))
    return arm


def build_scene_spec(world_xml: str, arm_xml: str, ee_xml: str, *,
                     objects_xml: Optional[str] = None,
                     attach_site: str = 'attachment_site',
                     mount_frame: str = 'robot_mount') -> mujoco.MjSpec:
    """Assemble arm+EE and attach the robot (then task objects) into the world.

    The world spec is the attach *parent* so its option/visual/skybox/assets are
    preserved. The robot is attached into ``mount_frame``; the optional task
    objects are attached *afterwards* (MjSpec.attach appends to the worldbody) so
    their freejoints land behind the robot joints in qpos order. No keyframe is
    added here.
    """
    world = mujoco.MjSpec.from_file(world_xml)
    robot = assemble_robot(arm_xml, ee_xml, attach_site)
    world.attach(robot, prefix='', suffix='', frame=mount_frame)
    if objects_xml is not None:
        objects = mujoco.MjSpec.from_file(objects_xml)
        world.attach(objects, prefix='', suffix='', frame=mount_frame)
    return world


def _set_joint_qpos(model: mujoco.MjModel, qpos: np.ndarray,
                    joint_name: str, values) -> None:
    jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, joint_name)
    if jid < 0:
        raise KeyError(f'home config references unknown joint {joint_name!r}')
    adr = model.jnt_qposadr[jid]
    values = np.atleast_1d(np.asarray(values, dtype=float))
    qpos[adr:adr + values.size] = values


def home_vectors(model: mujoco.MjModel,
                 arm_home: Optional[dict] = None,
                 objects_home: Optional[dict] = None):
    """Build (qpos, ctrl) for the `scene_home` keyframe of a compiled model.

    ``arm_home``     : {joint_name: angle} for arm joints (others keep model
                       defaults; EE joints stay at their default = open).
    ``objects_home`` : {joint_name: [px,py,pz,qw,qx,qy,qz]} freejoint poses.

    Position actuators driving an arm joint listed in ``arm_home`` get their
    ctrl set to that angle; every other actuator (EE/gripper) stays at 0 (open).
    """
    arm_home = arm_home or {}
    objects_home = objects_home or {}

    qpos = model.qpos0.copy()
    for jname, angle in arm_home.items():
        _set_joint_qpos(model, qpos, jname, angle)
    for jname, pose in objects_home.items():
        _set_joint_qpos(model, qpos, jname, pose)

    ctrl = np.zeros(model.nu)
    for aid in range(model.nu):
        if model.actuator_trntype[aid] != mujoco.mjtTrn.mjTRN_JOINT:
            continue  # tendon-driven gripper etc. -> leave at 0 (open)
        jid = model.actuator_trnid[aid, 0]
        jname = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, jid)
        if jname in arm_home:
            ctrl[aid] = arm_home[jname]
    return qpos, ctrl


@dataclass
class AssembledScene:
    """Result of building a scene: the compiled model + the metadata `sim_node`
    needs to drive it generically (no hardcoded joint/actuator names)."""
    model: mujoco.MjModel
    spec: mujoco.MjSpec
    arm_joints: List[str]
    arm_actuators: List[str]


def build_scene(world_xml: str, arm_xml: str, ee_xml: str, *,
                objects_xml: Optional[str] = None,
                arm_home: Optional[dict] = None,
                objects_home: Optional[dict] = None,
                add_home_key: bool = True,
                attach_site: str = 'attachment_site',
                mount_frame: str = 'robot_mount',
                spec_hook=None) -> AssembledScene:
    """Build a complete scene and return an :class:`AssembledScene`.

    With ``add_home_key`` (default), a `scene_home` keyframe is appended built
    from ``arm_home``/``objects_home`` against the compiled qpos layout.
    """
    arm_joints, arm_actuators = arm_interface(arm_xml)
    spec = build_scene_spec(world_xml, arm_xml, ee_xml, objects_xml=objects_xml,
                            attach_site=attach_site, mount_frame=mount_frame)
    if spec_hook is not None:
        spec_hook(spec)
    model = spec.compile()
    if add_home_key:
        qpos, ctrl = home_vectors(model, arm_home, objects_home)
        key = spec.add_key()
        key.name = 'scene_home'
        key.qpos = qpos.tolist()
        key.ctrl = ctrl.tolist()
        model = spec.compile()
    return AssembledScene(model, spec, arm_joints, arm_actuators)


@dataclass
class RobotConfig:
    """A robot scene description loaded from ``config/robots/<name>.yaml``."""
    name: str
    arm_xml: str
    ee_xml: str
    world_xml: str
    objects_xml: Optional[str]
    ee_site: str
    wrist_camera: str
    attach_site: str = 'attachment_site'
    arm_home: dict = field(default_factory=dict)
    objects_home: dict = field(default_factory=dict)
    hand_open: dict = field(default_factory=dict)   # actuator_name -> ctrl when open (hand_cmd=0)
    hand_close: dict = field(default_factory=dict)  # actuator_name -> ctrl when closed (hand_cmd=1)
    render_width: int = 224
    render_height: int = 224
    cameras: list = field(default_factory=list)     # [{key, name, topic}, …]
    # Finger-pad geoms, if the EE has them. Only the scripted benchmark uses
    # these (to measure the EE-site -> pad offset); the sim itself does not.
    grasp_pads: list = field(default_factory=list)
    # Per-scene <option> overrides applied to the assembled spec. The world spec
    # is the attach parent, so an EE's own <option> is dropped on attach — this
    # is how a piece that needs e.g. an elliptic friction cone gets it back
    # without imposing it on every other scene.
    physics: dict = field(default_factory=dict)
    # Object spawn sampling. Lives in config (not sim_node) because the reach
    # annulus is arm-specific — a different arm needs different bounds.
    spawn: dict = field(default_factory=dict)
    # Per-episode domain randomization ranges; see extend_sim/domain_rand.py.
    # Empty/absent = disabled.
    domain: dict = field(default_factory=dict)


def load_robot_config(scene_name: str, *, config_dir: Optional[str] = None,
                      workspace_root: str = WORKSPACE_ROOT) -> RobotConfig:
    """Load and path-resolve ``config/robots/<scene_name>.yaml``."""
    config_dir = config_dir or os.path.join(workspace_root, 'config', 'robots')
    path = os.path.join(config_dir, f'{scene_name}.yaml')
    if not os.path.isfile(path):
        raise FileNotFoundError(f'No robot config for scene {scene_name!r}: {path}')
    with open(path) as f:
        raw = yaml.safe_load(f)

    def resolve(p):
        return None if p is None else (p if os.path.isabs(p)
                                       else os.path.join(workspace_root, p))

    render = raw.get('render', {})
    # Default to the legacy wrist+overhead pair if no cameras are configured.
    cameras = raw.get('cameras') or [
        {'key': 'wrist',    'name': raw.get('wrist_camera', 'wrist_cam'), 'topic': '/rgb_image'},
        {'key': 'overhead', 'name': 'overhead_cam',                       'topic': '/overhead_image'},
    ]

    return RobotConfig(
        name=scene_name,
        arm_xml=resolve(raw['arm']),
        ee_xml=resolve(raw['ee']),
        world_xml=resolve(raw['world']),
        objects_xml=resolve(raw.get('objects')),
        ee_site=raw['ee_site'],
        wrist_camera=raw.get('wrist_camera', 'wrist_cam'),
        attach_site=raw.get('attach_site', 'attachment_site'),
        arm_home=raw.get('arm_home', {}),
        objects_home=raw.get('objects_home', {}),
        hand_open=raw.get('hand_open', {}),
        hand_close=raw.get('hand_close', {}),
        render_width=int(render.get('width', 224)),
        render_height=int(render.get('height', 224)),
        cameras=cameras,
        grasp_pads=raw.get('grasp_pads', []),
        physics=raw.get('physics', {}),
        spawn=raw.get('spawn', {}),
        domain=raw.get('domain_randomization', {}),
    )


# <option> fields whose YAML value is an enum name rather than a number.
_OPTION_ENUMS = {'integrator': mujoco.mjtIntegrator, 'cone': mujoco.mjtCone,
                 'jacobian': mujoco.mjtJacobian, 'solver': mujoco.mjtSolver}


def apply_physics(spec: mujoco.MjSpec, physics: dict) -> None:
    """Apply a config `physics` block to ``spec.option`` before compilation.

    Enum fields are given by name (``cone: elliptic``); everything else is set
    as-is (``impratio: 10``).
    """
    for key, value in (physics or {}).items():
        if not hasattr(spec.option, key):
            raise KeyError(f'unknown <option> field {key!r} in physics config')
        enum = _OPTION_ENUMS.get(key)
        if enum is not None and isinstance(value, str):
            # YAML gives the bare name (`elliptic`); MuJoCo spells it mjCONE_ELLIPTIC.
            match = [m for n, m in enum.__members__.items()
                     if n.upper().endswith('_' + value.upper())]
            if not match:
                raise ValueError(f'{key}={value!r} is not one of '
                                 f'{sorted(enum.__members__)}')
            value = match[0]
        setattr(spec.option, key, value)


def build_from_config(cfg: RobotConfig, *, spec_hook=None) -> AssembledScene:
    """Build the scene described by a :class:`RobotConfig`.

    ``spec_hook(spec)`` runs on the assembled MjSpec *before* it is compiled —
    the injection point for domain randomization of object size/mass, which must
    happen pre-compile so MuJoCo recomputes inertia (writing those fields on a
    compiled model leaves inertia stale).
    """
    def hook(spec):
        apply_physics(spec, cfg.physics)
        if spec_hook is not None:
            spec_hook(spec)

    return build_scene(cfg.world_xml, cfg.arm_xml, cfg.ee_xml,
                       objects_xml=cfg.objects_xml,
                       arm_home=cfg.arm_home, objects_home=cfg.objects_home,
                       attach_site=cfg.attach_site, spec_hook=hook)
