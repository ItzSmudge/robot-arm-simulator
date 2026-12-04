# Extend Robotics VLA Workspace

A ROS 2 (Humble) workspace for the **Extend Robotics VLA (Vision-Language-Action)** project.
It is a simulation-to-data pipeline: teleoperate an xArm7 in MuJoCo, render cameras, and
record demonstration episodes to Parquet for training VLA policies.

Everything runs inside a Docker container (`osrf/ros:humble-desktop-full`). The host
workspace is bind-mounted, so source edits are visible immediately — but Python changes
require `colcon build` because `install/` holds copies, not symlinks.

---

## Layout

```text
extend_robotics_ws/
├── assets/             # Robot parts (decomposed A+E pieces) + meshes
│   ├── xarm7/          # xarm7_arm.xml (arm only, `attachment_site` on link7) + gripper.xml (EE)
│   ├── xhand1/         # xhand_right.xml (12-DOF EE) + xHand1 meshes/urdf/config
│   ├── xhand1_left/    # xHand1 left-hand assets (unused)
│   ├── ur5e/           # ur5e_arm.xml (arm only, Menagerie; `attachment_site` on wrist_3)
│   ├── panda/          # panda_arm.xml (arm only, Menagerie `panda_nohand.xml`)
│   └── robotiq_2f85/   # robotiq_2f85.xml (2-finger EE, Menagerie) — all vendored by
│                       #   tools/vendor_menagerie.py, which namespaces their internal names
├── mjcf/               # Scene pieces assembled at runtime via MjSpec.attach
│   ├── world.xml       # shared chrome: option/visual/skybox/ground/lights/overhead cam + robot_mount frame
│   └── objects.xml     # task objects: cylinder (freejoint), target disc, spawn border
├── config/robots/      # Per-robot YAML (gripper, xhand, ur5e, xarm7_robotiq): which arm/EE/world/objects
│                       #   + home/hand/spawn/physics/randomization config
├── data/               # Recorded episodes (*.parquet); one legacy *.hdf5 from an old format
├── docker/             # Dockerfile + docker-compose.yml
├── build/ install/ log/  # colcon output (generated; do not edit by hand)
├── src/
│   ├── extend_sim/       # MuJoCo physics + rendering (sim_node), live viewer (viewer_node), scene_builder.py
│   ├── extend_teleop/    # Keyboard teleop (teleop_node)
│   ├── extend_recorder/  # Episode recording to Parquet (recorder_node)
│   └── extend_bringup/   # Launch files (sim.launch.py)
├── COMMANDS.md           # Copy-paste command reference (the practical companion to this file)
└── check_*.py            # Standalone MuJoCo model/collision inspection scripts (build via config)
```

### ROS 2 packages

| Package | Node(s) | Role |
|---------|---------|------|
| `extend_sim` | `sim_node`, `viewer_node` | Headless physics + IK + dual-camera rendering; optional GLFW 3D viewer |
| `extend_teleop` | `teleop_node` | Raw-terminal keyboard control → Cartesian EE deltas |
| `extend_recorder` | `recorder_node` | Subscribes to obs/action topics, writes Parquet episodes at 10 Hz |
| `extend_bringup` | (launch only) | `sim.launch.py` brings up sim + viewer + recorder together |

---

## Common commands

All commands run **inside the container** unless marked `[host]`. Source the overlay in
every new shell: `source /robot-arm-simulator/install/setup.bash`.

```bash
# [host] build + start the container
cd ~/robot-arm-simulator/docker && docker compose build   # first time only
docker compose up -d
docker exec -it extend_robotics bash

# launch sim + viewer + recorder (Terminal 1)
ros2 launch extend_bringup sim.launch.py scene:=gripper      # or xhand / ur5e /
                                                             # xarm7_robotiq / panda_robotiq
ros2 launch extend_bringup sim.launch.py use_viewer:=false   # headless, physics only

# teleop (Terminal 2)
ros2 run extend_teleop teleop_node

# record an episode (Terminal 3)
ros2 topic pub --once /recorder_cmd std_msgs/msg/String "data: 'start'"
ros2 topic pub --once /recorder_cmd std_msgs/msg/String "data: 'stop'"     # save
ros2 topic pub --once /recorder_cmd std_msgs/msg/String "data: 'discard'"  # drop

# rebuild after editing src/ (required even though the dir is bind-mounted)
cd /robot-arm-simulator && colcon build && source install/setup.bash
```

`mjcf/`, `assets/`, and `config/` are read at runtime — editing scene XML, models, or robot
YAML needs **no** rebuild. Editing `src/` Python (incl. `scene_builder.py`) **does**.
See `COMMANDS.md` for the full reference (topic monitoring, episode inspection, teardown).

### Scene assembly (`extend_sim/scene_builder.py`)

Scenes are **assembled at runtime** from decomposed pieces via MuJoCo `MjSpec.attach` — there
are no hand-fused scene files. `sim_node`/`viewer_node` call `load_robot_config(scene)` then
`build_from_config(cfg)`:

1. attach the EE spec (`gripper.xml` / `xhand_right.xml`) onto the arm spec (`xarm7_arm.xml`)
   at its `attachment_site`, deleting the leftover site;
2. attach that robot into `world.xml`, then attach `objects.xml` — **order matters**:
   `MjSpec.attach` always *appends* to the worldbody, so attaching objects last puts the
   cylinder freejoint behind the robot joints in qpos order (the `robot_mount` frame only
   sets the mount transform, not tree position);
3. add a `scene_home` keyframe built from the compiled qpos layout by joint/actuator name
   (robot-agnostic — no hand-counting).

Element names are preserved (`prefix=''`/`suffix=''`) so lookups like `gripper`, `link_tcp`,
`act1`–`act7` still resolve. Adding a new arm or EE = drop in spec files + a `config/robots`
YAML; no `sim_node` code changes.

A per-scene `physics` block in the robot YAML is applied to `spec.option` **pre-compile**
(`scene_builder.apply_physics`; enum fields by name, e.g. `cone: elliptic`). It exists because
`world.xml` is the attach *parent*, so an EE's own `<option>` is dropped on attach — the
Robotiq 2F-85 needs its elliptic friction cone back without imposing it on every other scene.

#### Importing a model (`tools/vendor_menagerie.py`)

`MjSpec.attach(prefix='', suffix='')` makes every name **global** across the merged spec, and
Menagerie models all reuse the same generic names — so combining any two fails at compile
(`repeated name 'black' in material`, plus colliding `visual`/`collision` default classes and
a shared `base` body). The vendoring script copies a Menagerie model into `assets/` and
namespaces its *internal* names (materials, meshes, textures, default classes, bodies,
tendons) with a prefix, while leaving the names a robot YAML refers to alone (joints,
actuators, sites, cameras). It also rewrites `meshdir` to the in-container absolute path and
strips the model's own `<light>`/`<keyframe>` (they belong to the standalone model, not to a
scene piece):

```bash
python3 tools/vendor_menagerie.py <menagerie_dir>/universal_robots_ur5e ur5e \
    --prefix ur5e --xml ur5e.xml --out ur5e_arm.xml
python3 tools/vendor_menagerie.py <menagerie_dir>/franka_emika_panda panda \
    --prefix panda --xml panda_nohand.xml --out panda_arm.xml
```

Menagerie is ~0.56 GB packed / 2.5 GB checked out, and a vendored piece needs one 37 MB
directory of it, so clone it narrowly and delete it afterwards:

```bash
git clone --filter=blob:none --no-checkout --depth 1 \
    https://github.com/google-deepmind/mujoco_menagerie ~/mujoco_menagerie
cd ~/mujoco_menagerie && git sparse-checkout set franka_emika_panda && git checkout main
```

An EE additionally needs two hand-added elements (see `assets/robotiq_2f85/robotiq_2f85.xml`):
the site the IK servos to (`ee_site` in the config) and a `wrist_cam`. Mount the camera **beside**
the EE body, not on the tool axis — on-axis inside a finger cage it renders nothing (the 2F-85's
is offset 0.05 m perpendicular to the finger travel and tilted 7° back onto the axis). Each
vendored model keeps its upstream `LICENSE`/`README.md` alongside the XML.

---

## Simulation mechanics (`extend_sim/sim_node.py`)

The sim node owns the authoritative `MjModel`/`MjData`. A daemon **physics thread** steps
MuJoCo in real time while ROS timers publish state and images. All shared state is guarded
by `self.lock`.

- **Engine**: MuJoCo, `integrator=implicitfast`, `timestep=0.001` (1000 Hz). The physics loop
  paces each step to wall-clock real time against an **absolute deadline** (not `start + dt`,
  which accumulates the loop's own overhead as drift): it sleeps the bulk of the remaining
  budget and busy-waits only the last `SPIN_MARGIN` (250 µs), since `time.sleep` overshoots
  by up to ~235 µs. This holds a real-time factor of 1.000 at **~0.6 cores** (a pure busy-wait
  was 1.00). Shrinking the margin barely helps (80 µs → 0.57) — at 1 kHz the per-step
  interpreter overhead and sleep syscall dominate, not the spin. The figure is load-dependent
  *inversely*: a busy machine overshoots `sleep` more, shortening the spin tail and lowering
  measured CPU, so ~0.6 is the idle-machine worst case. Falling more than `MAX_LAG` (50 ms) behind —
  e.g. during a settle — resyncs the deadline instead of running a burst of catch-up steps.
- **Control**: differential inverse kinematics over a **pose servo** (`extend_sim/ik.py`). The
  node holds a target pose (`target_pos`, `target_quat`); teleop deltas move the target, and
  each step it servos the EE toward it. Servoing position (not velocity-integrating) is what
  keeps the arm from drooping — the IK's damped solve doesn't exactly preserve position, so the
  error must feed back. The arm's joints/actuators come from the arm spec
  (`scene_builder.arm_interface`) — no hardcoded DOF count.
- **IK**: **6-DOF** damped least-squares on the stacked translational+rotational Jacobian
  (`jacp`+`jacr` from `mj_jacSite`) at the EE site. `dq = Jᵀ(JJᵀ + λ²I)⁻¹·[dpos; drot]`,
  **λ = 0.05**.
- **Orientation lock** (default ON, mirrors AMAS VR teleop): `drot` servos the EE back to
  `target_quat` (world-frame error via `ik.orientation_error`), so the wrist holds its downward
  home orientation while translating (drift ≈0.03° vs ~19° for the old translation-only IK).
  Toggle via `/orient_lock` (`std_msgs/Bool`) or teleop `T`; when unlocked, `/ee_pose_cmd`
  angular deltas steer `target_quat`.
- **Smoothing**: first-order servo, per-step fraction `= 1 − e^(−k·dt)` with **POS_K = 10.0**
  (position, ~0.1 s) and **ORIENT_K = 50.0** (orientation — stiffer to push past joint friction).
- **Speed limits** (match the real xArm7):
  - Max EE Cartesian speed **0.5 m/s** — `dpos` per step capped to `MAX_EE_SPEED·dt`.
  - Max joint speed **π rad/s** — `dq` scaled down (direction preserved) if exceeded.
- **Anti-windup** (`ik.integrate_ctrl`, `MAX_TRACK_ERR = 0.35` rad): the servo integrates
  `ctrl += dq`, so an EE the arm cannot reach — pressed into the table, a joint on its limit —
  used to run the command away from the arm without bound and release it as a lurch. Measured:
  pressing 5 cm into the floor stored **1.5 rad** and swung the EE **242 mm sideways** on
  release. Clamping `ctrl` to `qpos ± MAX_TRACK_ERR` bounds it (242 → 121 mm). The band sits
  just above the **0.31 rad** peak lead of free motion, so it never engages in normal servoing;
  tightening it to 0.20 starts costing cells at the near edge of the workspace.
- Per-step pipeline: fold teleop deltas into targets → servo to target pose → 6-DOF IK →
  clamp joint speed → `ctrl[arm] += dq` (clamped to joint limits **and to `qpos ± 0.35`**) →
  `mj_step`.

### Hands

The per-robot YAML (`config/robots/<scene>.yaml`) is the single source of truth for the EE
site (`ee_site`), wrist camera, home pose, and hand control. Hand control is **generic**:
`hand_open`/`hand_close` give per-actuator ctrl at `hand_cmd=0`/`1`, and `_apply_hand` linearly
blends them — the same code path for any EE, no `hand_type` branching.

- **Parallel gripper** (`gripper.yaml`): one position actuator named `gripper` driving a
  `split` tendon. `hand_open: {gripper: 0.0}`, `hand_close: {gripper: 0.85}` (`0` opens,
  `0.85` closes). EE site **`link_tcp`**.
- **xHand1** (`xhand.yaml`): 12 position-controlled finger actuators with per-finger
  open/close ctrl. EE site `right_hand_tcp`.

### Cameras / rendering

Cameras are **config-driven**: the robot YAML's `cameras` list (key/MJCF-name/topic) and
`render` size (default 256×256) drive a single shared offscreen `mujoco.Renderer` (EGL,
headless); `sim_node._render_loop` renders + publishes each at 10 Hz. Adding a view = add a
`<camera>` to `world.xml` + a line in the config (and the recorder picks it up automatically).
The four configured views:

| Camera | MJCF name | Definition | Topic |
|--------|-----------|------------|-------|
| Wrist | `wrist_cam` | On the gripper/hand link, `pos="0 0 0.15" euler="3.14159 0 0" fovy=60` (points down) | `/rgb_image` |
| Overhead | `overhead_cam` | Fixed corner view, `pos="-0.6 -0.5 1.0"`, `fovy=60` (in `world.xml`) | `/overhead_image` |
| Front | `front_cam` | `pos="1.1 0.35 0.5"` aimed at the workspace centre, `fovy=58` (in `world.xml`) | `/front_image` |
| Side | `side_cam` | `pos="0.35 1.1 0.5"` aimed at the workspace centre, `fovy=58` (in `world.xml`) | `/side_image` |

`viewer_node.py` is a separate process using `MUJOCO_GL=glfw`; it owns its own
`MjModel`/`MjData` and merely mirrors `/joint_states` into a passive viewer (no physics).
`sim_node` forces `MUJOCO_GL=egl` in-process so it never touches the display.

---

## Scenes

All scenes share a pick task (defined once in `mjcf/objects.xml`): an orange cylinder
(radius 0.025 m, height 0.06 m, mass 0.3 kg) on a ground plane, a translucent green target disc
at `[0.35, 0.35]`, and a yellow non-collidable border marking the spawn zone.

Three arms × three end-effectors are available as A+E pieces; five combinations ship as configs:

| Scene | Arm | End-effector | EE site | Scripted benchmark |
|-------|-----|--------------|---------|--------------------|
| `gripper` | xArm7 | xArm parallel gripper | `link_tcp` | 29/29 pick + place |
| `xhand` | xArm7 | xHand1 (12-DOF) | `right_hand_tcp` | — |
| `ur5e` | UR5e | Robotiq 2F-85 | `robotiq_tcp` | 29/29 pick + place |
| `xarm7_robotiq` | xArm7 | Robotiq 2F-85 | `robotiq_tcp` | 29/29 pick + place |
| `panda_robotiq` | Franka Panda | Robotiq 2F-85 | `robotiq_tcp` | 29/29 pick + place |

- **gripper** / **xhand** — the `arm_home` `joint2/4/6` angles point the EE downward at home.
- **ur5e** — the UR5e base is yawed 180°, so its stock Menagerie home puts the EE *behind* the
  robot. The shipped `arm_home` was **solved, not guessed**: servo the EE to `[0.35, 0.35, 0.35]`
  (workspace centre, tool down) with the same IK the sim uses, then read the joint angles back.
  Its hand is one tendon actuator on a 0–255 ctrl range (`hand_open`/`hand_close`).
- **xarm7_robotiq** — the cross-combination that proves the decomposition: it shares its EE file
  with `ur5e` and its arm file with `gripper`/`xhand`, and needed no code change to work.
- **panda_robotiq** — Franka Emika Panda (Menagerie `panda_nohand.xml`, which already carries an
  `attachment_site`) behind the same 2F-85. Adding it was **config only**: vendor, write the YAML,
  solve `arm_home`, scan — 29/29 pick + place on the first run. Its stock home already points the
  tool down (unlike the UR5e's), it just sits out at `x=0.55`, so the solve only re-centres it.
  Both pieces lose their `<option>` on attach, so the config's `physics` block restores the
  elliptic cone (2F-85) *and* `impratio: 10` (Panda).

Each scene's `scene_home` keyframe is generated by `scene_builder` from the YAML `arm_home`
(arm joint angles) and `objects_home` (cylinder freejoint pose).

On launch and on every reset, `_randomize_cylinder()` samples a position in the 50×50 cm
square `x,y ∈ [0.10, 0.60]`, rejecting samples outside the reliable reach annulus
`0.28–0.62 m` from the base **and** within `0.15 m` of the target (so every episode needs a
real transport — otherwise the cylinder can spawn already on the target). Falls back to a
known-good `[0.50, 0.05]` after 200 tries. The generated `scene_home` keyframe is loaded at
startup and on reset.

`_settle()` then runs immediately after (both at startup and on reset): it steps physics with
the arm held at home until every free-floating object is at rest (`|qvel| < 1e-3` for 10
consecutive steps, cap 1 s — typically **0.145 s**). Objects spawn 1 mm above the ground, so
without this an episode would begin mid-drop and its first frames would record a falling,
bouncing object. The settle holds `self.lock`, so a reset briefly (~150 ms) stalls publishing;
the physics deadline resync absorbs it. The servo targets are re-captured afterwards.

### Task success (`extend_sim/task.py`)

`TaskChecker` judges success from ground-truth physics (not images): the object is **on the
target** (≤ 0.05 m), **resting** (centre at its half-height), **upright** (axis within 20°),
**released** (`hand_cmd` < 0.2), and **stable** (low lin/ang speed). Object/target positions are
read from the model by body name (no hardcoded coordinates). `sim_node` publishes the result on
`/task_success` at 10 Hz and logs `TASK SUCCESS ✓` on the rising edge. Thresholds were validated
against `tools/test_grasp.py` (good placements land 4–11 mm from target).

---

### Domain randomization (`extend_sim/domain_rand.py`)

**Opt-in** (`randomize:=true`, or the `randomize` node param) so the deterministic scene stays
the benchmark baseline. Randomization is a **pure function of `(config, seed)`** — `draw()`
samples every axis without touching MuJoCo — so publishing the seed is enough for anyone to
reproduce a scene. A fresh seed is drawn per reset; `seed:=<n>` pins one.

Applying the draw splits into two tiers, and the split is forced by MuJoCo, not preference:

- **Tier 1 `apply_in_place(model, params)`** — lighting, camera pose/fovy, material RGBA,
  friction. Plain `MjModel` fields; `nq/nv/nu` are unchanged so a live `MjData` stays valid.
- **Tier 2 `apply_to_spec(spec, params)`** — object radius/half-height/mass. These **cannot**
  be written in place: setting `geom_size`/`body_mass` on a compiled model leaves
  `body_inertia` stale (`mj_setConst` does *not* recompute it), so the object would have the
  wrong dynamics. Editing the `MjSpec` and recompiling fixes inertia. Hence `build_from_config`
  takes a `spec_hook` that runs pre-compile.

A randomized reset therefore **rebuilds the model** (~59 ms recompile + ~146 ms `Renderer`),
which invalidates every cached id — hence `sim_node._bind_model()`, which re-derives ids,
renderer, cameras, and `TaskChecker` in one call. Tier 1 is applied *after* the rebuild, since
a rebuild resets fields to their file values.

`viewer_node` mirrors the draw from `/domain_params` but applies **everything in place**,
including `geom_size`: `launch_passive` binds to a model object, so the viewer can't adopt a
rebuilt one — but it never steps physics, so the stale inertia that rules this out for the sim
is irrelevant there. It `restore()`s a `snapshot()` of the nominal model first, or jitter would
accumulate across episodes.

Ranges live in each robot YAML under `domain_randomization` (lighting, cameras, materials as
HSV, object). The object ranges are **measured, not guessed** — see `tools/test_dr_envelope.py`.
Under the shipped ranges the scripted benchmark places **70/73** across 24 random draws (target
position included in the draw). Every miss is a 0.044–0.050 m error at a near-base target — the
xArm-gripper rig's own transport weakness, and inside the 0.05 m `TaskChecker` threshold for
three of them — not the fling that used to floor `half_height` at 0.028 (see below).


## Topics

| Topic | Type | Direction | Notes |
|-------|------|-----------|-------|
| `/joint_states` | `sensor_msgs/JointState` | sim → all | **150 Hz** (measured 150.0, max gap 9.7 ms). Full `qpos`: arm + hand + freejoint objects. Freejoints expand to 7 named entries (`_px._py._pz._qx._qy._qz._qw`). |
| `/rgb_image` | `sensor_msgs/Image` | sim → all | 256×256 `rgb8` wrist cam, 10 Hz |
| `/overhead_image` | `sensor_msgs/Image` | sim → all | 256×256 `rgb8` overhead cam, 10 Hz |
| `/front_image` | `sensor_msgs/Image` | sim → all | 256×256 `rgb8` front cam, 10 Hz |
| `/side_image` | `sensor_msgs/Image` | sim → all | 256×256 `rgb8` side cam, 10 Hz |
| `/task_success` | `std_msgs/Bool` | sim → all | 10 Hz ground-truth success (object on target, upright, released, settled) |
| `/domain_params` | `std_msgs/String` | sim → all | JSON domain-randomization draw for the current episode; **transient-local** (latched) so late joiners get it. `{}` when randomization is off |
| `/ee_pose_cmd` | `geometry_msgs/Twist` | teleop → sim | EE delta: `linear.{x,y,z}` (always); `angular.{x,y,z}` (world-axis rotation, only when unlocked) |
| `/hand_cmd` | `std_msgs/Float32` | teleop → sim/recorder | 0.0 = open, 1.0 = closed (clamped) |
| `/orient_lock` | `std_msgs/Bool` | teleop → sim | Freeze EE orientation (True, default) vs allow rotation (False) |
| `/reset_sim` | `std_msgs/Empty` | teleop → sim | Reload `scene_home` + re-randomise cylinder |
| `/recorder_cmd` | `std_msgs/String` | user → recorder | `start` / `stop` / `discard` |

---

## Teleop keys (`extend_teleop/teleop_node.py`)

Uses raw terminal input (`tty`/`termios`), so the teleop terminal must be focused.

| Key | Action |
|-----|--------|
| `W`/`S` | EE ±X (forward/back) |
| `A`/`D` | EE ±Y (left/right) |
| `Q`/`E` | EE ±Z (up/down) |
| `U`/`O` | Roll EE ±X (must unlock first) |
| `I`/`K` | Pitch EE ±Y (must unlock first) |
| `J`/`L` | Yaw EE ±Z (must unlock first) |
| `T` | Toggle orientation lock (default: locked) |
| `Space` | Toggle hand open/closed |
| `R` | Reset sim + re-randomise cylinder |
| `P` | Toggle precision mode (1 mm) vs normal (`STEP` = 20 mm) |
| `X` / `Esc` | Quit |

---

## Data format (`extend_recorder/recorder_node.py`)

Episodes save to `data/episode_<scene>_<YYYYMMDD_HHMMSS>.parquet` (Snappy). The recorder
samples the latest cached observation/action at 10 Hz between `start` and `stop`. Images are
JPEG-encoded (quality 90) and stored as `binary` columns.

| Column | Type | Description |
|--------|------|-------------|
| `frame_index` | `int32` | 0-based counter |
| `timestamp` | `float64` | Unix wall-clock seconds |
| `observation.joint_positions` | `list<float32>` | Full `qpos` (arm + hand + 7-per object freejoint) |
| `observation.<key>_image` | `binary` | JPEG bytes, one column per configured camera (`wrist`, `overhead`, `front`, `side`) |
| `action.ee_cmd` | `list<float32>` | `[dx, dy, dz]` metres |
| `action.hand_cmd` | `float32` | 0.0 open / 1.0 closed |
| `task_success` | `bool` | per-frame ground-truth success (from `/task_success`) |
| `subtask` | `string` | per-frame phase, added offline by `tools/label_episode.py` (not by the recorder) |

Schema metadata: `scene`, `timestamp`, `n_frames`, `img_width`, `img_height`, `jpeg_quality`,
`success` (episode outcome — True if the task held in the final frames), `n_success_frames`,
`domain_seed` + `domain_params` (the episode's randomization draw; the seed alone reproduces
the scene), and `subtask_method` once labeled. The recorder **tags** outcomes (it never auto-discards):
failed demos are saved with `success=False` so you can filter or keep them.

### Subtask labeling (`extend_sim/labeling.py`, `tools/label_episode.py`)

Episodes are segmented into **approach → grasp → transport → place** from ground-truth state
(gripper command + object trajectory), via three causal boundary events: gripper closes
(`grasp`) → object lifts off the ground (`transport`) → object arrives over the target
(`place`). `labeling.segment()` is a pure function; failed/partial episodes degrade gracefully
(missing events ⇒ later phases never start). `tools/label_episode.py` reconstructs the object
trajectory from `observation.joint_positions` (the object qpos index/target/rest-height come
from the scene model — nothing hardcoded), prints a review summary, supports **manual
correction** of any boundary (`--grasp-at/--lift-at/--place-at`), and writes the `subtask`
column back to the Parquet (`--dry-run` to review only).

Decode an image:
```python
import pyarrow.parquet as pq, numpy as np, cv2
df  = pq.read_table('data/episode_gripper_....parquet').to_pandas()
raw = np.frombuffer(df['observation.wrist_image'].iloc[0], np.uint8)
rgb = cv2.cvtColor(cv2.imdecode(raw, cv2.IMREAD_COLOR), cv2.COLOR_BGR2RGB)
```

> The `.hdf5` file in `data/` is from a superseded format; current code only writes Parquet.

---

## Docker / dependencies

`docker/docker-compose.yml`: container `extend_robotics`, `network_mode: host`, `privileged`,
bind-mounts `../ → /robot-arm-simulator` and the X11 socket + `~/.Xauthority` for the viewer.
`MUJOCO_GL=egl` is set in the environment (the viewer node overrides it to `glfw` in-process).

Pinned Python deps (versions matter — see `docker/Dockerfile`):

| Package | Why |
|---------|-----|
| `mujoco` | Physics + rendering |
| `numpy<2` | NumPy 2.x breaks MuJoCo's C bindings |
| `opencv-python-headless<4.10` | JPEG encode/decode |
| `pyarrow` | Parquet I/O |
| `pandas`, `scipy`, `pynput` | Inspection / utilities |
| `ros-humble-cv-bridge`, `vision-opencv` | ROS ↔ OpenCV image conversion |

---

## Debug scripts

Standalone (run with `python3 /robot-arm-simulator/<script>.py` in the container; they build
the gripper model from config via `scene_builder`): `check_model.py` / `check_model_2.py` dump
actuators, sites, joints, ranges, and keyframe `qpos`; `check_collisions.py` /
`check_collisions_v2.py` inspect geom collision groups. `MJDATA.TXT` / `MUJOCO_LOG.TXT` are
MuJoCo diagnostic dumps.

## Regression tests (`tools/`)

`tools/run_all_tests.py` runs the whole suite (13 tests), bringing up and tearing down the nodes
the live tests need; `--quick` skips the slow scans (the four per-rig grasp scans and the launch
guard), `-k <substr>` selects one. Tests run
**serially** — each needs exclusive use of the sim (single-instance guard), so any sim you have
running must be stopped first. See COMMANDS.md §9 for the manual checks the suite can't cover
(viewer, teleop keys, camera views, a real recorded episode).

Run in the container after sourcing both `/opt/ros/humble/setup.bash` and the overlay (the
overlay alone does not pull in `rclpy`):

| Script | Checks |
|--------|--------|
| `run_all_tests.py` | Runs everything below and prints a pass/fail summary |
| `test_grasp.py` | Scripted pick-and-place over the whole reach annulus, for any rig (`--scene`) — asserts the **29/29** baseline for `gripper`, `ur5e`, and `xarm7_robotiq` (the suite runs one scan per rig). Rig specifics come from the config, incl. the optional `grasp_pads` geoms it measures the EE-site→pad offset from |
| `test_ik.py` / `test_hold.py` / `test_orient_runtime.py` | 6-DOF IK gain sweep, pose-hold drift, live orientation lock |
| `test_task.py` | `TaskChecker` sub-conditions (untouched / held / off-target / placed) |
| `test_labeling.py` | Subtask segmentation on synthetic + real trajectories |
| `test_recorder.py` | Success-aware recording columns + metadata |
| `test_realtime.py` | Settle-on-startup/reset, real-time factor, and physics-loop CPU |
| `test_launch_guard.py` | Launch aborts on an orphan `sim_node`; comes up cleanly without one |
| `test_domain_rand.py` | DR determinism, config ranges, inertia recompute, model integrity, JSON round-trip |
| `solve_arm_home.py` | **Not a test.** Solves a scene's `arm_home` with the sim's own servo + IK (workspace centre, tool down) and prints the YAML block |
| `test_dr_envelope.py` | **Calibration, not a pass/fail test.** Measures where the task stays reliable: per-axis sweeps, `--grid` for radius×height, `--seeds N` for full draws |

---

## Conventions & gotchas

- After any `src/` Python edit, **`colcon build` + re-source** — the bind mount is not enough.
- The physics thread sleeps-then-spins to pace real time; expect **~0.7 core** per running sim
  (physics ~0.6 + the camera render thread).
- `sim.launch.py` refuses to start if another `sim_node` holds the abstract socket
  `\0extend_sim_node`, so a stale orphan can't be silently wired to a fresh viewer/recorder;
  `sim_node` exiting shuts the whole launch down (`on_exit=Shutdown`).
- A process whose own cmdline contains `extend_sim/sim_node` will match its own `ps`/`pkill -f`
  scan and kill itself — keep such scans in a **file**, never in `bash -lc` or `python -c`.
- IK is 6-DOF with an orientation lock (default ON, holds the home orientation); unlock (`T` /
  `/orient_lock`) to command EE rotation.
- Object size/mass **must** be randomized pre-compile via the `spec_hook`; writing `geom_size`
  or `body_mass` on a compiled model silently leaves `body_inertia` stale.
- One-axis-at-a-time calibration can miss interactions and non-monotonic behaviour — the
  `half_height` floor had to be raised after full draws failed where the 1-D sweep passed.
- **Never command the EE below the height its own geometry can reach.** The xArm gripper's
  `link_tcp` sits ~39 mm *below* the finger pads, so servoing the pads to a short object's
  mid-height drives the fingertips through the floor. The arm is then blocked, the position
  servo winds up (0.44–1.09 rad measured), and the next move unwinds it as a ~0.19 m lateral
  sweep — which is what "flung on release" turned out to be. `tools/test_grasp.py` clamps the
  grasp height to a rig-measured `min_site_z`; `ik.integrate_ctrl` bounds the windup itself.
- Attaching with `prefix=''` makes **every** name global: a new arm or EE must be namespaced on
  import (`tools/vendor_menagerie.py`) or it will collide with the piece it is attached to —
  materials, default classes and the body `base` are the usual offenders.
- An EE spec's `<option>` is **dropped** on attach (the world spec is the attach parent). If a
  piece needs different contact physics, put it in the config's `physics` block.
- Camera rendering runs on its **own thread**, not a ROS timer — never move it back. A 256²
  render costs ~8 ms (readback-bound on the Intel iGPU, not fill-bound), so four cameras on the
  single-threaded executor blocked the 150 Hz `/joint_states` timer for ~32 ms out of every
  100 ms. `mjr_render` releases the GIL, so a dedicated thread genuinely overlaps.
- Anything else added to a `sim_node` **timer** shares one single-threaded executor with the
  150 Hz state publisher: a callback costing more than ~1 ms will show up as a `/joint_states`
  gap. Put it on a thread.
- Don't hand-edit `build/`, `install/`, or `log/` — they're colcon-generated.
- `COMMANDS.md.save` is a backup of `COMMANDS.md`; keep `COMMANDS.md` as the canonical one.
