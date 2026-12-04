# Extend Robotics — Command Reference

## Legend
- `[host]` — run on your Linux machine
- `[docker]` — run inside the container

---

## 1 — Environment setup

```bash
# [host] start container (X11 is handled automatically via .Xauthority)
cd ~/robot-arm-simulator/docker && docker compose up -d

# [host] enter container (repeat for each new terminal)
docker exec -it extend_robotics bash

# [docker] source workspace (run in every terminal you open)
source /robot-arm-simulator/install/setup.bash
```

---

## 2 — Launch Sim + Recorder + Viewer (Terminal 1)

This command starts the MuJoCo physics engine, the data recorder, and the integrated 3D viewer.

```bash
# xArm7 + parallel gripper (Viewer opens automatically)
ros2 launch extend_bringup sim.launch.py scene:=gripper

# xArm7 + xHand1
ros2 launch extend_bringup sim.launch.py scene:=xhand

# UR5e + Robotiq 2F-85 (both from MuJoCo Menagerie)
ros2 launch extend_bringup sim.launch.py scene:=ur5e

# xArm7 + Robotiq 2F-85 (cross-combination)
ros2 launch extend_bringup sim.launch.py scene:=xarm7_robotiq

# Franka Emika Panda + Robotiq 2F-85
ros2 launch extend_bringup sim.launch.py scene:=panda_robotiq

# To run headless (physics only, no viewer window):
ros2 launch extend_bringup sim.launch.py use_viewer:=false

# Per-episode domain randomization (lighting, camera jitter, colours, object
# size/mass/friction). Off by default so the benchmarks stay deterministic.
ros2 launch extend_bringup sim.launch.py randomize:=true

# Reproduce one exact scene (the seed is stored in every recorded episode's
# metadata as `domain_seed`)
ros2 launch extend_bringup sim.launch.py randomize:=true seed:=1907943445
```

---

## 3 — Launch Teleop (Terminal 2)

```bash
# keyboard control (works for every scene)
ros2 run extend_teleop teleop_node
```

---

## 4 — Teleop controls

| Key | Action |
|-----|--------|
| `W` / `S` | move EE forward / backward (X axis) |
| `A` / `D` | move EE left / right (Y axis) |
| `Q` / `E` | move EE up / down (Z axis) |
| `U` / `O` | roll EE ±X (unlock with `T` first) |
| `I` / `K` | pitch EE ±Y (unlock with `T` first) |
| `J` / `L` | yaw EE ±Z (unlock with `T` first) |
| `T` | toggle orientation lock (default: locked) |
| `SPACE` | toggle hand open / closed |
| `R` | reset simulation (robot + objects) |
| `P` | toggle precision mode (1 mm steps vs. 20 mm default) |
| `X` or `ESC` | quit teleop |

---

## 5 — Data recording (Terminal 3)

```bash
# begin recording an episode
ros2 topic pub --once /recorder_cmd std_msgs/msg/String "data: 'start'"

# save the episode
ros2 topic pub --once /recorder_cmd std_msgs/msg/String "data: 'stop'"

# discard the episode
ros2 topic pub --once /recorder_cmd std_msgs/msg/String "data: 'discard'"

# list saved episodes
ls -lh /robot-arm-simulator/data/*.parquet
```

---

## 6 — Inspect a saved episode

```bash
python3 -c "
import pyarrow.parquet as pq, numpy as np, cv2

table = pq.read_table('/robot-arm-simulator/data/FILENAME.parquet')
meta  = {k.decode(): v.decode() for k, v in table.schema.metadata.items()}
df    = table.to_pandas()

print('Scene:   ', meta['scene'])
print('Frames:  ', meta['n_frames'])
print('Columns: ', df.columns.tolist())
print(df[['frame_index','timestamp','action.hand_cmd']].head())

# Decode a wrist camera frame
raw = np.frombuffer(df['observation.wrist_image'].iloc[0], np.uint8)
rgb = cv2.cvtColor(cv2.imdecode(raw, cv2.IMREAD_COLOR), cv2.COLOR_BGR2RGB)
print('Wrist frame shape:', rgb.shape)
"
```

---

## 7 — Topic monitoring

```bash
# list all active topics
ros2 topic list

# check camera publish rate (10Hz)
ros2 topic hz /rgb_image

# check joint state publish rate (150Hz)
ros2 topic hz /joint_states
```

---

## 8 — Rebuild packages

```bash
# rebuild all packages
cd /robot-arm-simulator && colcon build

# re-source after rebuild
source /robot-arm-simulator/install/setup.bash
```

---

## 9 — Testing

### Adding a robot

A new arm or end-effector is imported first (namespacing its internal names so it
can be attached to anything), then described by a `config/robots/<scene>.yaml`:

```bash
python3 tools/vendor_menagerie.py <menagerie>/universal_robots_ur5e ur5e \
    --prefix ur5e --xml ur5e.xml --out ur5e_arm.xml
python3 tools/test_grasp.py --scene ur5e     # benchmark the new rig
```

### Automated suite


```bash
# [docker] BOTH lines are needed — the overlay alone does not provide rclpy
source /opt/ros/humble/setup.bash
source /robot-arm-simulator/install/setup.bash

cd /robot-arm-simulator
python3 tools/run_all_tests.py             # all 13 tests
python3 tools/run_all_tests.py --quick     # skip the slow scans, ~30 s
python3 tools/run_all_tests.py -k orient   # single test by name
```

The runner brings up and tears down the nodes the live tests need, and cleans up
between tests. **Close any running sim first** — every test needs exclusive use
of the sim (single-instance guard), so a launch you left open will fail the run.

| Test | Covers |
|------|--------|
| `ik`, `hold` | 6-DOF IK accuracy; pose-hold drift |
| `task` | Ground-truth success detection |
| `labeling` | Subtask segmentation |
| `realtime` | Settle-on-reset, real-time factor, physics CPU |
| `orient` | Orientation lock against a live sim |
| `recorder` | Success-aware recording columns + metadata |
| `launch_guard` | Orphan guard aborts; clean launch works |
| `grasp`, `grasp_ur5e`, `grasp_xarm7_robotiq`, `grasp_panda_robotiq` | Full pick-and-place scan per rig — baseline **29/29** each |
| `domain_rand` | DR determinism, ranges, inertia recompute, model integrity |

Calibration (not part of the suite — it measures, it doesn't assert):

```bash
python3 tools/test_dr_envelope.py             # per-axis reliable spans
python3 tools/test_dr_envelope.py --grid      # radius x half-height interaction
python3 tools/test_dr_envelope.py --seeds 12  # reliability across full draws
```

### Manual checks (what the suite can't cover)

The suite is headless and never looks at an image or presses a key. After it
passes, do one interactive pass:

1. **Viewer + settle** — `ros2 launch extend_bringup sim.launch.py`. The arm
   should hold its home pose with the gripper pointing down, and the cylinder
   should already be **still** on the ground at startup (not dropping). Press
   `R` in teleop a few times: each reset re-spawns it somewhere new, clear of
   the green target, and it settles immediately.
2. **Teleop feel** — `W/A/S/D/Q/E` move the EE smoothly and the wrist stays
   pointing down throughout (that's the orientation lock). `T` unlocks; then
   `U/O I/K J/L` rotate. `Space` opens/closes the hand. `P` gives 1 mm steps.
3. **Camera views** — check all four look sane and show the cylinder:
   `ros2 run rqt_image_view rqt_image_view`, or see §7 for topic checks.
4. **Full episode** — teleop a real pick-and-place; confirm `TASK SUCCESS ✓`
   appears in the sim log when you release the cylinder on the target. Record it
   (§5), then inspect it (§6) and label it:
   `python3 tools/label_episode.py data/episode_*.parquet --dry-run`
5. **Every robot** — repeat 1–2 with `scene:=xhand`, `scene:=ur5e`,
   `scene:=xarm7_robotiq`, and `scene:=panda_robotiq`.
6. **Randomization** — `randomize:=true`, then press `R` a few times: lighting,
   colours and object size should visibly change each reset, and the viewer
   should match the sim. Check `ros2 topic echo /domain_params` shows a new
   seed per reset.

---

## 10 — Stop container

```bash
# [host]
cd ~/robot-arm-simulator/docker && docker compose down
```

---

## Topic reference

| Topic | Type | Direction | Description |
|-------|------|-----------|-------------|
| `/joint_states` | `sensor_msgs/JointState` | sim → all | Full qpos: arm + hand + object freejoints (150 Hz) |
| `/rgb_image` | `sensor_msgs/Image` | sim → all | 256×256 RGB wrist camera (10 Hz) |
| `/overhead_image` | `sensor_msgs/Image` | sim → all | 256×256 RGB static overhead camera (10 Hz) |
| `/front_image` | `sensor_msgs/Image` | sim → all | 256×256 RGB front camera (10 Hz) |
| `/side_image` | `sensor_msgs/Image` | sim → all | 256×256 RGB side camera (10 Hz) |
| `/task_success` | `std_msgs/Bool` | sim → all | Ground-truth task success (10 Hz) |
| `/ee_pose_cmd` | `geometry_msgs/Twist` | teleop → sim | EE delta: linear always; angular only when unlocked |
| `/hand_cmd` | `std_msgs/Float32` | teleop → sim | hand 0.0=open 1.0=closed |
| `/orient_lock` | `std_msgs/Bool` | teleop → sim | Freeze EE orientation (True = default) |
| `/reset_sim` | `std_msgs/Empty` | teleop → sim | Reset + re-randomise the cylinder |
| `/domain_params` | `std_msgs/String` | sim → all | JSON randomization draw, latched; `{}` when off |
| `/recorder_cmd` | `std_msgs/String` | user → recorder | start / stop / discard |
