# Robot Arm Simulator

**A configurable MuJoCo + ROS 2 simulator for teleoperating robot arms and recording demonstration data for Vision-Language-Action (VLA) policies.**

<p align="center">
  <img src="docs/media/arm-sim-grid.gif" alt="xArm7, UR5e and Franka Panda rigs with parallel grippers performing the same pick-and-place task" width="800">
</p>

You teleoperate an arm in MuJoCo, render up to four camera views, and record each demonstration as a Parquet episode. Every frame has ground-truth success labels and subtask labels, ready for VLA training. The simulator was built alongside the [Extend Robotics VLA project](https://github.com/ItzSmudge/IXN-Project-Team-Extensify), where we trained SmolVLA on a real xArm 7.

## Highlights

- **Any arm, any end-effector.** Scenes are assembled at runtime with MuJoCo `MjSpec.attach`, from one file per arm and one file per end-effector. Adding a robot only needs a YAML config, with no simulator code changes. Five rigs ship:

  | Scene | Arm | End-effector | Scripted pick + place |
  |---|---|---|---|
  | `gripper` | xArm7 | xArm parallel gripper | 29 / 29 |
  | `xarm7_robotiq` | xArm7 | Robotiq 2F-85 | 29 / 29 |
  | `ur5e` | UR5e | Robotiq 2F-85 | 29 / 29 |
  | `panda_robotiq` | Franka Panda | Robotiq 2F-85 | 29 / 29 (first run) |
  | `xhand` | xArm7 | xHand1 (12-DOF dexterous hand) | n/a |

- **6-DOF IK with orientation lock.** This mirrors the lock toggle in VR teleop. The lock holds orientation to within 0.03°.
- **Real-time physics.** The simulator steps at 1 kHz against an absolute deadline and holds a real-time factor of 1.000 on about 0.6 CPU cores. Camera rendering runs on its own thread, so `/joint_states` publishes at a steady 150 Hz.
- **Ground-truth task success.** The `TaskChecker` reads the physics state rather than images. An episode succeeds when the object is on the target, resting, upright, released and stable.
- **Automatic subtask labels.** Each episode is split into *approach → grasp → transport → place* from sim state. You can review and correct the boundaries by hand before saving.
- **Domain randomisation you can reproduce.** Four randomised axes: lighting, camera pose, colours, and object physics and geometry. Each draw is a pure function of `(config, seed)`, so the seed alone reproduces a scene. The randomisation ranges were measured, not guessed. Under them, the scripted benchmark places 70 of 73 cylinders across 24 random draws.
- **Multi-view recording.** Wrist, overhead, front and side cameras are set in config. Episodes are saved as Parquet with JPEG frames, actions, success flags and randomisation metadata.
- **Regression suite.** 13 tests cover IK, grasping on every rig, task success, labelling, recording, real-time performance and domain randomisation.

<p align="center">
  <img src="docs/media/arm-sim-xarm7-robotiq.gif" alt="xArm7 with a Robotiq 2F-85 picking a cylinder and placing it on the target" width="560">
</p>

## Architecture

| ROS 2 package | Node(s) | Role |
|---|---|---|
| `extend_sim` | `sim_node`, `viewer_node` | Headless physics, IK, multi-camera rendering, and an optional 3D viewer |
| `extend_teleop` | `teleop_node` | Keyboard teleop that sends Cartesian end-effector deltas |
| `extend_recorder` | `recorder_node` | Writes Parquet episodes at 10 Hz |
| `extend_bringup` | launch only | `sim.launch.py` starts the sim, viewer and recorder together |

```text
assets/        arm + end-effector MJCF pieces (xArm7, UR5e, Panda, Robotiq 2F-85, xHand1)
mjcf/          shared world + task objects, attached at runtime
config/robots/ one YAML per scene: arm, EE, cameras, home pose, physics, randomisation
src/           ROS 2 packages
tools/         regression tests, episode labelling, Menagerie vendoring, arm-home solver
docker/        ROS 2 Humble container
```

## Quick start

Everything runs in a ROS 2 Humble Docker container.

```bash
# host
cd docker && docker compose build && docker compose up -d
docker exec -it robot-arm-simulator bash

# container
cd /robot-arm-simulator && colcon build && source install/setup.bash

# Terminal 1: sim + viewer + recorder
ros2 launch extend_bringup sim.launch.py scene:=xarm7_robotiq   # gripper | xhand | ur5e | panda_robotiq
#   add randomize:=true for domain randomisation, seed:=<n> to pin a draw

# Terminal 2: keyboard teleop
ros2 run extend_teleop teleop_node

# Terminal 3: record an episode
ros2 topic pub --once /recorder_cmd std_msgs/msg/String "data: 'start'"
ros2 topic pub --once /recorder_cmd std_msgs/msg/String "data: 'stop'"     # or 'discard'
```

See [`COMMANDS.md`](COMMANDS.md) for the full command reference. See [`CLAUDE.md`](CLAUDE.md) for detailed design notes and [`timeline.md`](timeline.md) for the development log.

## Episode format

Each episode is saved as `data/episode_<scene>_<timestamp>.parquet` and contains:

- `observation.joint_positions`
- one JPEG column per camera (`observation.<cam>_image`)
- `action.ee_cmd` (xyz deltas) and `action.hand_cmd`
- per-frame `task_success`
- a `subtask` label

The file metadata records the scene, the episode outcome and the domain-randomisation seed and parameters.

## Tech

MuJoCo 3 · ROS 2 Humble · Python · PyArrow / Parquet · OpenCV · Docker

Robot models for the UR5e, Franka Panda and Robotiq 2F-85 are vendored from [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie). Each one keeps its upstream licence in its `assets/` folder.
