# Extend Robotics VLA — Progress Timeline

> Running log of work on the simulation. Most recent entries at the bottom of each section.
> Claude reads this at the start of every session (via a SessionStart hook).

## Project goal

Evolve the MuJoCo VLA sim (currently xArm7 + 2-finger gripper / xHand1, pick-orange-cylinder-and-place-on-green-target) into a **highly configurable** simulation that supports **multiple arms and end-effectors**, with a **more reliable task setup**. Data is recorded for training VLA (Vision-Language-Action) policies.

## Locked-in design decisions

1. **EE control** — build full 6-DOF IK, default to **orientation-locked** (mirrors AMAS VR teleop's lock toggle). Current code is translation-only 3-DOF.
2. **Cameras** — keep wrist + overhead and **add more views** (front, side), improve render quality.
3. **Subtask labeling** — **auto-segment** from sim ground-truth state into `approach → grasp → transport → place`, **plus a manual review/correct** step before saving.
4. **Arm+EE assembly** — committed to MuJoCo **`MjSpec` attach** (one file per arm + one per EE; A+E files, not A×E). `assets/xarm7/hand.xml` is a standalone gripper; `xarm7_nohand.xml` has `attachment_site` on link7 → attach is viable. mujoco 3.8.1 in-container has `MjSpec`. ✓

## Phased plan

- **Phase 0** — Config-driven foundation + `MjSpec` attach assembly (reproduce current 2 robots, no behaviour change). Kill hardcoded `SCENES`/absolute paths; generic IK + hand control from specs.
- **Phase 1** — Reliability: 6-DOF IK + orientation lock; success detection; spawn/target geometry fixes; grasp tuning; settle-on-reset; replace busy-wait loop; duplicate-instance guard.
- **Phase 2** — Perception & labeling: config-driven cameras (+front/side, higher res), auto subtask segmentation + manual review, success-aware recording.
- **Phase 3** — Tweakability / domain randomization; add new arms & end-effectors.

---

## Log

### 2026-06-10
- Built full understanding of the workspace; replaced `GEMINI.md` with a fresh, verified **`CLAUDE.md`** (corrected stale overhead-camera and gripper-EE-site details).
- Planned the improvement effort; settled the four design decisions above.

### 2026-06-11
- **Investigated "cylinder never settles" in the viewer.** Diagnosis path:
  - Pure headless physics settles to zero velocity in ~0.5 s — model/contacts fine.
  - **Root cause: multiple `sim_node` processes** running at once (host networking → shared ROS graph → several publishers on `/joint_states`, each with its own randomized cylinder). Viewer flickered between 4 settled positions. Killed all stale/orphaned processes; a single `sim_node` is rock-steady. ✓
- **Code changes made (committed to working tree):**
  - `mjcf/scene_gripper.xml`, `mjcf/scene_xhand.xml`: cylinder `solref="0.001 1"` → `"0.02 1"` (contact was too stiff; valid fix though not the cause of the symptom).
  - `sim_node.py`: cylinder spawn z `0.03` → `0.031` (1 mm clearance).
  - `sim_node.py`: added `self.lock` guards around `mj_step`, renderer `update_scene`, and the state-publisher qpos read — fixes the `mj_copyDataVisual: ... stack is in use` data race from the log.
  - Rebuilt `extend_sim` (`colcon build`).
- **Operational gotcha learned:** always `ros2 node list` / `pkill -9 -f 'lib/extend_sim/sim_node'` before relaunching; stop launches with Ctrl-C in their own terminal. The busy-wait physics loop pins a full CPU core per stale process.
- Created **`timeline.md`** (this file) as the running progress tracker and added a **SessionStart hook** in `.claude/settings.json` so it auto-loads into context every session.

### 2026-06-13 (Phase 0 kickoff — MjSpec attach)
- **Audited the assembly files; corrected a wrong locked-in assumption.** The "one file per arm + one per EE" decomposition Decision #4 assumed **did not exist**: `xarm7.xml` = arm+gripper fused; `xarm7_nohand.xml` = arm with the **xhand bodies baked in** (no actuators/meshes) + an `attachment_site`; `scene_xhand.xml` supplies the 28 hand meshes + 12 actuators; and `hand.xml` is a **different** gripper (Menagerie original: actuator `fingers_actuator`, ctrlrange 0–255, no `link_tcp`/`wrist_cam`) used by nothing. → Decided the gripper EE must be **extracted from `xarm7.xml`**, not `hand.xml` (which becomes dead/deletable). User confirmed.
- **Authored decomposed source files:** `assets/xarm7/xarm7_arm.xml` (arm-only: link_base→link7, act1–7, `attachment_site`) and `assets/xarm7/gripper.xml` (gripper EE extracted from `xarm7.xml`: `gripper` actuator, split tendon, equality/contact, `link_tcp`/`grasp_target`/`wrist_cam`).
- **Wrote `tools/attach_poc.py`** (throwaway): attaches arm+gripper via `MjSpec.attach`, deletes the leftover `attachment_site`, and **diffs the compiled model field-by-field** (counts, joints, actuators, tendons, sites, bodies, equality, world poses at qpos=0) against fused `xarm7.xml`.
- **Result: assembled gripper model is EQUIVALENT to `xarm7.xml` ✓** (all 10 counts match; zero per-element diffs). MjSpec attach reproduces the current gripper robot exactly.
  - Two gotchas solved: `attach(prefix=None)` namespaces every child element with a `/` prefix → pass `prefix='', suffix=''` to keep names (so `sim_node` lookups like `gripper`/`link_tcp` still resolve); duplicate material `white` across specs collides under empty prefix → renamed gripper's to `grip_white` (visual-only).
- **Authored `assets/xhand1/xhand_right.xml`** (xhand EE: hand bodies + 28 meshes + 12 actuators consolidated from `xarm7_nohand.xml` + `scene_xhand.xml`) and **`tools/attach_xhand_poc.py`** (intersection diff vs `scene_xhand.xml`, ignoring scene objects).
- **Result: assembled arm+xhand matches `scene_xhand.xml` on the arm+hand subset ✓** (joints, actuators, sites, bodies, world poses all identical; only reference-only scene objects — cylinder/target/border/overhead — ignored as expected).
- **Phase 0 attach core is PROVEN for both robots.** Both EEs reproduce the current models exactly via `MjSpec.attach`. Source files now exist as clean A+E pieces. `hand.xml` is dead (Menagerie gripper, wrong actuator) — deletable.
- **Next (Phase 0 cont.):** (a) build the **world/scene wrapping** (attach arm+EE into a world spec with cylinder/target/cameras/`scene_home` keyframe) to replace `scene_gripper.xml`/`scene_xhand.xml`; (b) add a **config layer** (YAML per robot) and **wire MjSpec attach into `sim_node.py`**, killing the hardcoded `SCENES` dict, absolute paths, the magic `7`, and the `if hand_type==` branches (generic IK + hand control from the assembled spec/config).
- **Implemented the duplicate-instance guard** in `sim_node.py` (the direct fix for the 06-11 root cause). `SimNode.__init__` now binds an **abstract unix socket** (`'\0extend_sim_node'`) before doing anything else; a second instance fails the bind and raises a clear error pointing at `pkill -9 -f 'lib/extend_sim/sim_node'`. Released in `destroy_node`.
  - Chose abstract socket over a PID/lock file: atomic, and the **kernel auto-releases it on process death** — no stale lock after a crash/SIGKILL.
  - Verified standalone (guard logic only, no ROS): 2nd bind refused (EADDRINUSE), and a new bind succeeds after the holder is **SIGKILL**ed (stale-orphan case) and after a clean close. Syntax-checked with `py_compile`.
  - **Not yet `colcon build`-ed** — container was down this session. Next session: `cd /robot-arm-simulator && colcon build && source install/setup.bash` to put it in `install/`.
- **Deferred the busy-wait loop fix to Phase 1** (pure efficiency optimization with a timing-precision trade-off worth testing deliberately; the physics loop gets reworked in Phase 1 anyway).

### 2026-06-14 (Phase 0 cont. — world/scene wrapping)
- **`colcon build`-ed the duplicate-instance guard** (container was back up). Verified the abstract-socket bind code is now in `install/.../sim_node.py` (lines 82–87). Open item ✓.
- **Built the world/scene wrapping** (Phase 0 item (a)) — replaces `scene_gripper.xml`/`scene_xhand.xml` with a generic builder:
  - **`mjcf/world.xml`** — shared static chrome (option/visual/skybox/ground/light/overhead_cam + a `robot_mount` frame). Kept as the attach **parent** so its option/visual/skybox/assets survive the merge (a child spec's are dropped).
  - **`mjcf/objects.xml`** — task objects (cylinder+freejoint, target disc, spawn border) split into a separate spec.
  - **`src/extend_sim/extend_sim/scene_builder.py`** (permanent) — `assemble_robot` (arm+EE attach), `build_scene_spec` (attach robot then objects into world), `home_vectors` (builds `scene_home` qpos/ctrl from the **compiled** model by joint/actuator name — robot-agnostic, no hand-counting), and `build_scene` (→ `(model, spec)` with the keyframe).
  - **`tools/build_scene_poc.py`** (throwaway) — diffs the built scene vs the old scene files incl. an **ordered joint-name (qpos-layout) check** and a **keyframe qpos/ctrl check**.
- **KEY GOTCHA:** `MjSpec.attach` **always appends to the worldbody** — the `frame=` target sets the mount *transform*, NOT tree/qpos position. First attempt (cylinder defined in `world.xml`) put `cylinder_joint` *first* in qpos, breaking the layout. Fix: keep task objects out of `world.xml` and attach `objects.xml` **after** the robot → object freejoints land behind robot joints, matching the old `include`-robot-first order.
- **Result: both built scenes EQUIVALENT to the old scene files ✓** — gripper: full (all 10 counts, joint order, joints/actuators/sites/bodies, world poses, **scene_home qpos+ctrl**); xhand: intersection (joint order + all arm+hand geometry; only the inert `attachment_site` differs, intentionally deleted).
- **Phase 0 item (a) DONE.** Both robots now build entirely from clean A+E+world+objects specs via code, no hand-fused scene files needed.

### 2026-06-14 (Phase 0 (b) — config layer + sim_node/viewer rewire)
- **Added the config layer.** `config/robots/gripper.yaml` + `xhand.yaml` (arm/ee/world/objects xml paths, `ee_site`, `wrist_camera`, `arm_home`, `objects_home`, and per-actuator `hand_open`/`hand_close` ctrl). Paths resolve against `$EXTEND_WS` (default `/robot-arm-simulator`).
- **Extended `scene_builder.py`:** `arm_interface()` (arm joint/actuator names from the arm spec → kills the magic `7`), `AssembledScene` dataclass (model+spec+arm metadata), `RobotConfig` + `load_robot_config()` (YAML loader, path-resolving), and `build_from_config()`. `build_scene()` now returns `AssembledScene`.
- **Rewired `sim_node.py`:** deleted the hardcoded `SCENES` dict, `XHAND_OPEN/CLOSE` constants, absolute scene paths, the magic `7` (arm DOF now from spec), and the dead `hand_joint_ids`. Model now comes from `build_from_config`. `_apply_hand` is now a **generic open→closed blend** over precomputed `(actuator_id, lo, hi)` tuples — no `if hand_type==` branches; works for the 1-DOF tendon gripper and the 12-DOF hand identically.
- **Rewired `viewer_node.py`** to build the same config model (dropped its own `SCENES` scene-xml dict) so the `/joint_states` mirror maps 1:1.
- **Verified:** PoC still proves both built scenes EQUIVALENT to the old scene files ✓. Ran `sim_node` for both scenes → `ready — arm_dof=7, hand_dof=1` (gripper) / `hand_dof=12` (xhand); `/joint_states` publishes the exact expected joint order (arm → gripper joints → cylinder freejoint ×7); `/rgb_image`+`/overhead_image` present. Both node modules import cleanly; viewer builds gripper nq=20 / xhand nq=26 models from config.
- **Phase 0 (b) core DONE.** The whole sim is now config-driven; adding a new arm/EE = new spec files + a YAML, no code edits.

### 2026-06-14 (Phase 0 — full cleanup, DONE)
- **Repointed the 4 `check_*.py`** debug scripts to build the gripper model via `scene_builder` (config), so they no longer depend on a scene file. Verified `check_model.py` (scene_home qpos length 20 ✓) and `check_collisions_v2.py` (26 geoms ✓).
- **Deleted the dead files** (kept Menagerie LICENSE/README/CHANGELOG/png + the shared `assets/xarm7/assets/` mesh dir):
  - `mjcf/scene_gripper.xml`, `mjcf/scene_xhand.xml`, `mjcf/xhand1_right.xml`
  - `assets/xarm7/xarm7.xml` (fused), `xarm7_nohand.xml`, `hand.xml`, `scene.xml`
  - `tools/attach_poc.py`, `tools/attach_xhand_poc.py`, `tools/build_scene_poc.py`
- **Updated CLAUDE.md** — new Layout, a "Scene assembly (`scene_builder.py`)" subsection, generic hand-control + config-as-source-of-truth in Hands, config-driven Scenes/cameras/check-scripts. Verified no stale `SCENES`/`hand_type`/scene-file refs remain (COMMANDS.md was already clean).
- **Re-validated after deletion:** `sim_node` comes up for both scenes (`ready — arm_dof=7, hand_dof=1`/`12`); check scripts run. Nothing broken.
- **Gotcha (operational):** `pkill -9 -f 'lib/extend_sim/sim_node'` run inside a `docker exec bash -lc "..."` **self-matches the wrapper** (the pattern string is in the shell's own cmdline) and kills the shell (exit 137). Use `ps`+targeted kill, or run pkill in an interactive shell, not via `-lc` containing the literal pattern.
- **PHASE 0 COMPLETE.** ✓ Config-driven foundation + MjSpec attach assembly, both robots reproduced exactly, no hand-fused scene files, duplicate-instance guard shipped. Ready for Phase 1.

### 2026-06-14 (Phase 1 kickoff — 6-DOF IK + orientation lock)
- **Built 6-DOF orientation-locked IK** (Decision #1; biggest reliability lever). New `extend_sim/ik.py` (pure, testable): `site_quat`, `orientation_error` (world-frame, via `quat2Vel(target·cur⁻¹)` — matches `jacr`'s frame; verified vs `mju_subQuat` which is body-frame), `diff_ik` (6-DOF damped-LS on stacked `jacp`+`jacr`), `clamp_joint_speed`, `integrate_quat`.
- **Refactored `sim_node` from velocity-integration to a POSE SERVO.** Holds `target_pos`+`target_quat`; teleop deltas move the targets; each step servos toward them. Orientation lock (default ON) freezes `target_quat` so the wrist holds its downward home pose while translating; unlock → `/ee_pose_cmd` angular deltas steer it. New `/orient_lock` (Bool) topic; separate gains `POS_K=10`, `ORIENT_K=50`.
- **Teleop:** added `U/O I/K J/L` rotation keys + `T` lock toggle; publishes `/orient_lock` and `angular.{x,y,z}` (ignored while locked).
- **Two real bugs found & fixed during verification:**
  1. **Position droop.** Always-on orientation servo + no position hold → the damped-LS position residual & gravity slowly drooped the arm to the floor. Fix = servo position too (pose servo), so error feeds back. *First* attempt at the speed cap **rewrote `target_pos = cur_pos + capped_err`**, which let the target *chase* the drooping EE → free-fall; fixed by capping `dpos` per step only, never the target.
  2. **Stale orphan masking everything.** Every "runtime" test was hitting an **orphan `sim_node` (running old buggy code)** — my new launches were silently rejected by the duplicate-instance guard ("Address already in use"). The guard worked; I didn't notice. Killing the orphan made runtime match standalone.
- **Verified:** standalone pose-hold = **0.0 mm / 0.00°** drift; standalone sweep orientation lock settles **<0.02°** (vs 3-DOF **~20°**); clean runtime = **0.03°** drift on a locked translation sweep, **57°** yaw when unlocked. Both scenes come up with `orient_lock=True`. `ik`/`teleop`/CLAUDE.md updated.
- **Regression tests kept** in `tools/`: `test_ik.py` (gain sweep, 3-DOF-vs-6-DOF), `test_hold.py` (pose-hold), `test_orient_runtime.py` (end-to-end via a live node).
- **Op gotcha:** `ros2 run` spawns the node as a *child* — killing the `ros2 run` PID leaves the python orphan alive. Kill by path: `ps -eo pid,cmd | grep extend_sim/sim_node | grep -v grep | awk '{print $1}' | xargs -r kill -9` (and `pkill -f` self-matches a `bash -lc` wrapper that contains the pattern). Always confirm `ps` shows no `sim_node` before relaunching.

### 2026-06-15 (Phase 1 — grasp + geometry investigation)
- **Built `tools/test_grasp.py`** — scripted pick-and-place benchmark using the SAME pose-servo + 6-DOF IK control as `sim_node` (no ROS). Open → above cylinder → descend → close → lift → transport → place; checks lifted (z>0.10) and placed (within 0.04 m of target, upright). Scans the whole spawn zone (reach-annulus points).
- **Finding: grasp + geometry are already RELIABLE post-IK-work — no tuning needed.**
  - Geometry is sound: cylinder Ø0.05 m fits the open pads (gap 0.093 m) and the closed gap (0.007 m) pinches it firmly.
  - **Pick: 29/29** across the entire 0.28–0.62 m reach annulus (orientation-locked). The spawn annulus needs no change — every spawn is pickable while holding the down-orientation.
  - **Grasp capture tolerance ≈ ±1.5 cm** (misses at 2 cm) in both axes — limited by pad size, matches the real gripper. Fine with the wrist cam.
- **Real failure mode found & fixed (in the harness, not the sim): the PLACE.** First scan was place 2/29 — the cylinder landed ~5 cm off (always −y). Traced it: pick + transport are perfect (cylinder centered, EE on target to <1 mm), but **retracting before the gripper finished opening dragged the cylinder** (open gap leaves only ~2 cm side clearance). Fix = open + **settle in place before retracting**, and release ~5 mm high so it drops free → placement accurate to **4–11 mm**. Re-scan: **place 29/29**.
- **Conclusion:** the pick-and-place is reliable; the remaining levers are execution-level (approach centering within ~1.5 cm, settle-before-retract on release), not sim geometry. `test_grasp.py` kept as a regression benchmark (29/29). Temp experiment scripts removed.

### 2026-06-15 (Phase 1 — task success detection)
- **Built `extend_sim/task.py` `TaskChecker`** — ground-truth success from physics: object **on target** (≤0.05 m), **resting** (centre ≈ half-height), **upright** (axis <20°), **released** (`hand_cmd`<0.2), **stable** (low lin/ang speed). Object/target read from the model by body name (no hardcoded coords); exposes `target_xy`.
- **Wired into `sim_node`** — publishes `/task_success` (Bool) at 10 Hz, logs `TASK SUCCESS ✓` on the rising edge, resets the latch on `/reset_sim`. Guarded: scenes without the task bodies just skip it.
- **Validated** with `tools/test_task.py` (drives the grasp harness): untouched / held / off-target → False, completed place → True — all 5 sub-conditions behave. ✓
- **Success detector caught a real task-design bug:** at home `/task_success` was `true` because the spawn zone *contains* the target, so the cylinder spawned on it (0.335, 0.333) — a degenerate already-solved episode. **Fixed `_randomize_cylinder`** to also reject spawns within **0.15 m** of the target (target read from `task.target_xy`), fallback `[0.50, 0.05]`. Re-verified: 5 resets all 0.18–0.28 m clear, `/task_success`=false at home.
- **Kept** `tools/test_grasp.py` (pick-place benchmark) + `tools/test_task.py` (success-checker regression).

### 2026-06-15 (Phase 2 — success-aware recording)
- **`recorder_node` now consumes `/task_success`.** Subscribes to it, records a per-frame **`task_success`** (bool) column, and on save writes episode-level **`success`** + **`n_success_frames`** to the Parquet schema metadata; logs `Episode saved [SUCCESS|FAILURE] …`. Episode `success = any(last 3 frames)` (the checker is already stability-gated; the window guards a 1-frame flicker at the stop instant).
- **Design choice: tag, don't auto-discard.** Failed demos are saved with `success=False` so they can be filtered or kept — silent deletion would be surprising and loses useful negatives.
- **Verified** with `tools/test_recorder.py` (feeds synthetic `/joint_states` + `/task_success`, flips success partway): column present (10/26 True), metadata `success=True n_success_frames=10`, save log `[SUCCESS]`. ✓
- CLAUDE.md data-format table + metadata updated.

### 2026-06-15 (Phase 2 — auto subtask labeling + manual review)
- **`extend_sim/labeling.py`** — pure segmentation into **approach→grasp→transport→place** from ground truth via three causal boundary events: `detect_events` (gripper closes → object lifts off ground → object arrives over target), `labels_from_events`, `segment`, `phase_spans`. Failed/partial episodes degrade gracefully (missing event ⇒ later phases never start). Synergy with the spawn fix: spawn ≥0.15 m from target > the 0.08 m arrival radius, so `place` can't trigger early.
- **`tools/label_episode.py`** — offline labeler: reconstructs the object trajectory from `observation.joint_positions` (object qpos index/target/rest-height from the scene model — nothing hardcoded), prints a review summary, supports **manual correction** of any boundary (`--grasp-at/--lift-at/--place-at`), and writes a `subtask` column + `subtask_method` metadata (`--dry-run` to review only). Kept offline (not in the recorder) so it naturally supports the manual review/correct step before the data is used.
- **Validated** (`tools/test_labeling.py`): synthetic trajectory (exact spans), degenerate never-grasped (all approach), and a real traced pick-place (all 4 phases in order). End-to-end on a generated episode parquet: dry-run summary, write adds `subtask` (all 4 phases), and `--lift-at` override re-segments correctly. ✓
- CLAUDE.md data-format + a Subtask-labeling subsection updated.

### 2026-06-15 (Phase 2 — config-driven cameras, +front/side, higher res)
- **Cameras are now fully config-driven.** Robot YAML gets a `render` size (256×256) + a `cameras` list (`{key, name, topic}`); `RobotConfig`/`load_robot_config` parse them (legacy wrist+overhead default if absent).
- **`world.xml`:** added `front_cam` (`pos 1.1 0.35 0.5`) and `side_cam` (`pos 0.35 1.1 0.5`), both aimed at the workspace centre `[0.35 0.35 0.1]` via hand-computed `xyaxes`. Verified by rendering — both see the orange cylinder at the target (222 orange px each); all 4 views have good scene content.
- **`sim_node`:** dropped hardcoded `IMG_W/H` + the two per-camera publish methods; one `_publish_cameras` renders every configured camera (resolved cam_id + per-topic publisher) at the config resolution, 10 Hz. Publishes `/rgb_image /overhead_image /front_image /side_image` @ 256².
- **`recorder_node`:** now reads the same config (cameras + render size) and records **one `observation.<key>_image` column per camera** generically (was hardcoded wrist+overhead). Added `extend_sim` dep. Backward-compatible column names (`wrist`,`overhead`) + new `front`,`side`.
- **Verified end-to-end:** both scenes publish all 4 topics @256²; recorder logs `cameras=[wrist, overhead, front, side] @ 256x256`; a recorded episode has all 4 image columns and `front` decodes to (256,256,3). CLAUDE.md cameras/topics/data-format updated.
- **PHASE 2 COMPLETE.** ✓ Success-aware recording, subtask labeling, and config-driven multi-camera capture all done.

### 2026-08-27 (Phase 1 polish — settle-on-reset, physics pacing, launch guard)
- **Measured first, then designed.** Throwaway bench: a control+`mj_step` iteration costs **~75 µs** of the 1 ms budget (p99 88 µs), and `time.sleep` overshoots a sub-ms request by ~50 µs (200 µs) up to **235 µs** (500 µs). So the old loop spun ~93% of a core for nothing, and any sleep-based pacer needs a >235 µs spin margin.
- **Replaced the busy-wait** with a sleep-then-spin pacer on an **absolute deadline**: sleep `remaining − SPIN_MARGIN` (350 µs), busy-wait only the tail, `deadline += dt`. The old `start_t + dt` form restarted per iteration, so loop overhead accumulated as drift. Added `MAX_LAG` (50 ms): fall further behind and the deadline **resyncs** rather than firing a burst of catch-up steps faster than real time (matters because settle-on-reset stalls the loop ~150 ms).
  - **Result: 1.00 → ~0.6 cores, real-time factor 1.000 either way.** Baseline measured by monkeypatching `SPIN_MARGIN=1.0` (never sleeps ⇒ reproduces the old loop exactly), not assumed.
  - **Correction (08-28):** the first reading of 0.476 was taken while the machine was still loaded from a build, and I reported it as the headline figure. It was optimistic — CPU here is **inversely** load-dependent (a busy machine overshoots `sleep` more, which shortens the spin tail), so the idle-machine worst case is what counts: **~0.6 cores**. Also swept the margin: 350→80 µs only moves CPU 0.67→0.57, i.e. the spin is *not* the dominant cost (per-step interpreter + sleep syscall overhead is), so settled on **250 µs** — still above the 235 µs worst-case overshoot. `test_realtime.py` threshold set to 0.85, sized to catch a regression to busy-waiting (1.00) rather than to pin an exact figure.
- **Settle-on-reset (`_settle`).** Steps physics with the arm held at home until every free-floating object is at rest (`|qvel|<1e-3` for 10 consecutive steps, 1 s cap); typically **0.145 s**. Objects spawn 1 mm above ground, so episodes previously *began mid-drop* — the first recorded frames showed a falling/bouncing object, contradicting the "object sitting on the table" premise. Runs at startup **and** on `/reset_sim`, then re-captures the servo targets. Watches all `mjJNT_FREE` joints generically (no cylinder hardcoding).
- **Launch-level orphan guard.** `sim.launch.py` now probes the same abstract socket `sim_node` guards with and aborts early with a clear message + the exact `kill -9 <pids>` (scanned from `/proc`). Previously the launch would still bring up the **viewer and recorder against the stale sim** — a system that looks alive but ignores you. Also added `on_exit=Shutdown()` on `sim_node` so its death takes the launch down instead of leaving orphans.
- **Verified** (both new tests kept in `tools/`): `test_realtime.py` 4/4 — settled at startup (`|qvel|max=6.0e-4`, z=0.02986 vs 0.030 rest), RTF 1.000, CPU ~0.6 cores (see correction below), settled again after reset. `test_launch_guard.py` 2/2 — guard aborts (rc=1, no other node started) with a real orphan running; clean launch brings up all nodes + all 6 topics. No regressions: xhand comes up (`hand_dof=12`, settled), `test_grasp.py` still **29/29 pick, 29/29 place**.
- **Gotcha (new form of an old one):** the self-match footgun isn't specific to `pkill -f` — a `python -c` whose *source* contains `extend_sim/sim_node` matches its own `ps` scan and SIGKILLs itself (silent, no output). Any process-scan cleanup must live in a **file**. Noted in CLAUDE.md.
- **PHASE 1 COMPLETE.** ✓
- **Made the suite runnable in one command.** `tools/run_all_tests.py` — brings up/tears down the nodes the live tests need (`orient` needs a sim, `recorder` needs a recorder on `data_dir:=/tmp/rec_test`), runs serially (single-instance guard forbids parallel), prints a summary. **9/9 pass in ~106 s.**
  - **Found a silent hole:** `test_grasp.py` printed its score but always `return 0` — it would have passed a runner at 0/29. Now asserts the 29/29 baseline.
  - COMMANDS.md §9 added (automated suite + a manual checklist for what headless tests can't cover: viewer, teleop keys, camera views, a real recorded+labeled episode, both robots). Also fixed COMMANDS.md's stale reference tables (224×224 → 256×256; added front/side/task_success/orient_lock/reset_sim topics and the rotation + `T` teleop keys).

### 2026-08-28 (Phase 3a — domain randomization)

- **Prerequisite refactor:** extracted `sim_node._bind_model(scene)` — every model-derived handle (ids, renderer, cameras, `TaskChecker`, `object_dof_slices`) now re-derives in one call, because a randomized reset rebuilds the model and invalidates all of them. Camera *publishers* stay created-once (rebuilding them each episode would churn the ROS graph). Verified 9/9 before wiring any DR.
- **Key finding that shaped the design — geometry/mass CANNOT be randomized in place.** Writing `geom_size`/`body_mass` on a compiled model leaves `body_inertia` stale, and **`mj_setConst` does not recompute it** (measured: inertia stayed `1.369e-4` after radius 0.025→0.035, mass 0.3→0.5). Editing the `MjSpec` and recompiling gives the correct `4.906e-4`. So DR is two-tier: tier 1 in-place (lighting, cameras, materials, friction — `nq/nv/nu` unchanged so live `MjData` stays valid), tier 2 pre-compile via a new `build_from_config(spec_hook=…)`. Costs: recompile 59 ms + `Renderer` recreate 146 ms per randomized reset.
- **Randomization is a pure function of `(config, seed)`** (`extend_sim/domain_rand.py`: `draw`/`apply_to_spec`/`apply_in_place`/`snapshot`/`restore`), so publishing the seed alone reproduces a scene. Sim publishes `/domain_params` (JSON, **transient-local** so late joiners get it); recorder stores `domain_seed` + `domain_params` in episode metadata.
- **Viewer sync solved without relaunching its window:** `launch_passive` binds to a model object, so the viewer can't adopt a rebuilt one — but it never steps physics, so it applies *everything* in place including `geom_size`; the stale inertia that disqualifies this for the sim is irrelevant where nothing integrates. It `restore()`s a nominal `snapshot()` first, or jitter would accumulate across episodes.
- **Opt-in** (`randomize:=true`, `seed:=<n>` to pin one). Default off keeps the deterministic scene as the benchmark baseline. Launch args needed `ParameterValue(..., value_type=bool/int)` — a `LaunchConfiguration` substitutes as a *string* and would collide with the declared param types.
- Moved the hardcoded spawn constants (reach annulus, x/y, min-target-dist) into a config `spawn` block — they're arm-specific and would have blocked Phase 3b. Spawn height now reads the object's actual half-height instead of assuming 0.03.
- **Calibrated the ranges instead of guessing** (`tools/test_dr_envelope.py`). 1-D sweeps gave radius 0.020–0.040 reliable (0.016 and 0.044 fail), half_height 0.018–0.042, and **no failure anywhere** for mass (0.05–1.10) or friction (0.3–2.2).
  - **Then the 1-D result proved wrong.** Full draws from those ranges scored place **52/60 (87%)**, failing on short objects. A radius×height `--grid` showed the culprit is `half_height` alone (radius irrelevant), and that behaviour is **non-monotonic** — 0.018 passes, 0.020 fails, 0.024 passes. Final xy errors of **0.11–0.36 m** show the object is *flung*, a release/retract contact instability, not a graceful miss; pick stays 100% throughout. One-axis-at-a-time calibration structurally cannot see this.
  - Raised the `half_height` floor to **0.028**, above which every measurement is ≤8 mm. Re-validated: **60/60 pick and place (100%)** across 12 draws × 5 positions.
- **Verified:** suite now **10/10** with DR off (`test_domain_rand.py` added: determinism, ranges over 200 draws, inertia recompute vs the analytic `m·r²/2`, model integrity after rebuild, JSON round-trip). End-to-end with `randomize:=true`: new seed per reset, settles in ~0.15 s, recorded episode carries the matching `domain_seed`. `tools/inspect_episode.py` surfaces the draw.
- **Regression caught by the suite:** generalizing the grasp harness (`GRASP_PAD_Z` const → per-rig `grasp_pad_z`, so heights follow the object size) broke `test_task.py`, which referenced the module constant. Fixed.

### 2026-08-28 (Phase 3b — new arms & end-effectors)

- **The blocker was name collisions, not attachment.** `MjSpec.attach(prefix='', suffix='')` —
  which scene_builder uses so config-facing names stay verbatim — makes every name **global**.
  Menagerie models all reuse generic names, so every cross-combination failed at compile:
  `xarm7+2f85` → `repeated name 'gray' in material`, `ur5e+2f85` / `ur5e+xarm_gripper` →
  `repeated name 'black'`, and behind those the default classes `visual`/`collision` and a
  shared body `base`.
- **`tools/vendor_menagerie.py`** imports a Menagerie model into `assets/` and namespaces its
  *internal* names (materials, meshes, textures, default classes, bodies, tendons) with a
  prefix, while leaving the names a robot YAML refers to alone (joints, actuators, sites,
  cameras). It also rewrites `meshdir` and strips the model's own `<light>`/`<keyframe>`.
  Doing this at import time (not at runtime) keeps the result inspectable in the XML and makes
  the next import one command.
- **Added UR5e (arm) + Robotiq 2F-85 (EE)**, and four scenes now ship: `gripper`, `xhand`,
  **`ur5e`** (both pieces new) and **`xarm7_robotiq`** (the cross-combination — same EE file as
  `ur5e`, same arm file as `gripper`). The cross rig needed **no code change**, which is the
  actual proof that the A+E decomposition holds.
- **UR5e home was solved, not guessed.** Its base is yawed 180°, so the stock Menagerie home
  puts the EE behind the robot at `[-0.134, 0.492, 0.325]`. Servoing to `[0.35, 0.35, 0.35]`
  with the sim's own IK and reading the joint angles back gives the shipped `arm_home`.
- **Two config additions, both forced by the new pieces:**
  - `physics:` — a per-scene `<option>` override applied pre-compile. The world spec is the
    attach *parent*, so an EE's own `<option>` is **dropped** on attach; the 2F-85 is authored
    for an elliptic friction cone and needs it back without imposing it on the other scenes.
  - `grasp_pads:` — the finger-pad geoms the scripted benchmark measures the EE-site→pad offset
    from (was hardcoded to the xArm gripper's pads).
- **`tools/test_grasp.py` is now rig-generic** (`--scene`): arm joints/actuators from the arm
  spec, EE site, hand open/close blend, reach annulus and pads all from the config. Baselines
  are per rig, and the runner scans all three (`grasp`, `grasp_ur5e`, `grasp_xarm7_robotiq`).
- **Both new rigs scored 29/29 pick and 29/29 place on the first run** — no grasp tuning was
  needed. Full suite **12/12** (~4.7 min). End-to-end on `ur5e`: settles in 0.147 s, all six
  topics publish, `randomize:=true` draws a new seed per reset, and a recorded episode carries
  all four camera columns plus the matching `domain_seed`.
- **The wrist camera had to be moved off the tool axis.** Copying the xArm gripper's on-axis
  mount (`0 0 0.12`) put the lens *inside* the 2F-85's finger cage: measured **0 object pixels**
  with the cylinder directly under the pads, and a height sweep showed the view only clears past
  `z=0.25` (beyond the fingers, far too close). Final mount is beside the body — `0 0.05 0.05`,
  perpendicular to the finger travel, tilted **7°** back onto the axis (tilt chosen by centring
  the object's pixel centroid: 0°→y=99, 7°→y≈128, 14°→y=154). The fingers now frame the top
  corners, as a wrist view should.
- **Found (pre-existing, not from this work): `/joint_states` publishes at ~7 Hz, not the
  documented 150 Hz.** Header stamps are 165 ms apart (min 135, max 197), identical on
  `gripper` and `ur5e`, so it is not scene-specific. It is *not* explained by camera rendering
  (4 × 256² costs ~20 ms of the 100 ms budget) and the physics loop is healthy (RTF 1.000,
  0.62 cores). The recorder is unaffected in cadence (it samples its cache at 10 Hz) but is
  therefore recording repeated joint states. Left as an open item — untouched so far.

### 2026-09-04 (`/joint_states` rate — camera rendering moved off the executor)

- **The reported "~7 Hz" was a measurement artifact.** A subscriber that actually drains its
  queue (and `ros2 topic hz`) both read **111 Hz**, with header stamps matching arrival times.
  The 165 ms figure came from an ad-hoc probe that *sampled* rather than drained. So the
  headline symptom — "a 150 Hz timer firing at 7 Hz" — never existed. Corrected in CLAUDE.md.
- **The real defect was in the gap distribution, not the mean:** median 6.6 ms (exactly 150 Hz),
  p95 36 ms, max 45 ms — one stall per 100 ms. Instrumenting the timer callbacks in-process:
  `_publish_states` 0.43 ms, `_publish_success` 0.15 ms, **`_publish_cameras` 29.9 ms** (max 45.5).
- **Broken down further it is all `Renderer.render()`** — 8.0 ms per 256² camera × 4 = 32 ms;
  `update_scene` 0.08 ms, lock wait 0.00 ms, msg build 0.11 ms, publish 0.13 ms. The GL vendor
  is a real Intel iGPU (`Mesa Intel RPL-P`), not llvmpipe, so 8 ms is readback/sync-bound rather
  than fill-bound. CLAUDE.md's "4 × 256² costs only ~20 ms" was the estimate that wrongly
  *cleared* rendering as the cause last session.
- **Checked that a thread would actually help before writing one.** Moving work off a
  single-threaded executor is pointless if it holds the GIL. A busy Python counter thread keeps
  full throughput (21.7 M iter/s, unchanged from idle) across a render loop ⇒ `mjr_render`
  **releases the GIL**, so the render genuinely overlaps rather than relocating the stall.
- **Fix:** `sim_node._render_loop`, a dedicated thread at `RENDER_HZ = 10`, replaces the camera
  ROS timer. It **owns the EGL renderer** (an EGL context belongs to its creating thread), so
  `_bind_model` no longer builds one — it just resolves camera ids and bumps a new
  `_model_epoch`; the loop notices the epoch change and rebuilds its renderer in-thread. That is
  what keeps a domain-randomized reset working. Only `update_scene` (~0.1 ms) touches mjData
  under `self.lock`; `render()` stays outside it, as before. `destroy_node` joins the thread
  instead of closing the renderer from the wrong thread.
- **Result:** `/joint_states` **111.6 → 150.0 Hz**, max gap **44.8 → 9.7 ms**, p95 36.2 → 7.7 ms.
  Camera topics still 10.00 Hz. CPU 0.62 → **0.71 cores** (the render thread's own overhead;
  `test_realtime`'s 0.85 threshold still passes).
- **Full suite 12/12**, including all three 29/29 pick+place scans. Probe scripts were throwaway
  and deleted.

### 2026-09-05 (release/retract instability — the `half_height` floor)

- **"Flung on release" was never a release instability.** The scripted place servos the EE
  *site* to the object's mid-height, and the xArm gripper's `link_tcp` sits **39 mm below the
  finger pads** — so for a short object the commanded site height is **below the floor**
  (−0.014 m at `half_height` 0.020). The fingertips press into the ground, the arm is blocked,
  and the pose servo's `ctrl += dq` integrates without bound (**0.44–1.09 rad** of windup
  measured). Retracting unwinds it as a **0.19 m lateral sweep** that plows the object off the
  target. The apparent non-monotonicity (0.018 ok, 0.020 fails, 0.024 ok) was only whether the
  swept pads happened to intersect the object — below 0.024 the arm *always* misbehaves.
- **Fix 1 — don't command into the floor** (`tools/test_grasp.py`): grasp height clamped to a
  rig-measured `min_site_z`, derived from the lowest EE geom's AABB relative to the EE site
  (gripper −0.005 m, 2F-85 rigs −0.001 m) plus 2 mm clearance. **This alone fixes it**: 5/5 at
  every height 0.016–0.036, all three rigs still 29/29.
- **Fix 2 — anti-windup** (`ik.integrate_ctrl`, `MAX_TRACK_ERR = 0.35`): `ctrl` clamped to
  `qpos ± band`. Not needed for the benchmark; kept for **teleop**, where the same press is a
  user action — pressing 5 cm into the table stored **1.5–1.7 rad** and swung the EE **242 mm**
  sideways on release, now **121 mm** (gripper) / **21 mm** (ur5e). Band sized from data: free
  motion peaks at **0.31 rad** of lead, so 0.35 never engages in normal servoing. Tighter is
  not better — 0.20 costs cells at the near workspace edge (gripper 28/29, ur5e 27/29), and
  0.05 makes the arm droop. Attribution was measured both ways (clamp alone, band alone).
- **Envelope re-measured.** 1-D `half_height` reliable span **0.028–0.036 → 0.016–0.042**; the
  wide+short corner recovers from 0/5 to 5/5 between h=0.020 and h=0.022 at r=0.036. What binds
  now is placement *accuracy*, which degrades gradually: over 24 full draws (73 attempts) the
  place rate is **99% at floor 0.028, 96% at 0.026, 93% at 0.024**, every miss a 0.044–0.050 m
  near-base-target error (three of them inside `TaskChecker`'s own 0.05 m threshold). Shipped
  floor **0.026** in all four robot YAMLs — the wider range at a measured, gentle cost.
- **Suite 12/12** with the change, including all three 29/29 pick+place scans.

### 2026-09-07 (Franka Emika Panda — a third arm, config only)

- **Added `panda_robotiq`** (Franka Emika Panda + the already-vendored Robotiq 2F-85). Pairing
  the new arm with an existing EE keeps it an *arm-only* change, so anything that broke would
  be the arm's fault. **No code changes were needed** — vendor, write the YAML, solve the home,
  scan.
- Menagerie is no longer kept on disk, and a full clone is ~0.56 GB packed / 2.5 GB checked out
  for the 37 MB the Panda needs, so the import used a **blobless sparse clone**
  (`--filter=blob:none --no-checkout --depth 1` + `sparse-checkout set franka_emika_panda`,
  44 MB total). Recipe is now in CLAUDE.md.
- `panda_nohand.xml` already carries an `attachment_site`, so `vendor_menagerie.py` handled it
  unchanged (7 joints `joint1..7`, 7 `general` position actuators `actuator1..7`).
- **`tools/solve_arm_home.py`** (new): servos the EE to the workspace centre with the sim's own
  pose servo + 6-DOF IK and prints the `arm_home` YAML block. The UR5e's home was solved this
  way ad-hoc back in Phase 3b; this makes it a repeatable tool. Panda solved to **0.0 mm** with
  the tool axis **0.00°** off straight down.
- Unlike the UR5e, the Panda's stock Menagerie home already points the tool **down** — it just
  sits out at `x=0.55`, so the solve only re-centres it.
- Both pieces lose their own `<option>` on attach (world.xml is the attach parent), so the
  config's `physics` block carries the 2F-85's elliptic cone **and** the Panda's `impratio: 10`.
- **29/29 pick + place on the first scan**, promoted to an asserted baseline
  (`grasp_panda_robotiq`); suite is now **13/13**. Live end-to-end with `randomize:=true`:
  all four cameras at 10 Hz, `/joint_states` 145.5 Hz under probe load, settle 0.147 s, a fresh
  seed per reset.
- **Not done for this rig:** its `domain_randomization` object/target ranges are copied from
  `ur5e.yaml`, not measured on the Panda. `test_dr_envelope.py --seeds` is still gripper-only.

---

## Open items / next up

- [x] **`colcon build` the duplicate-instance guard** — done 06-14, verified in `install/`.
- [x] **Phase 0 (a) world/scene wrapping** — done 06-14, both scenes proven equivalent.
- [x] **Phase 0 (b) config layer + sim_node/viewer rewire** — done 06-14, verified.
- [x] **Phase 0 cleanup** — done 06-14: dead files deleted, `check_*.py` repointed, CLAUDE.md updated. **PHASE 0 COMPLETE.**
- [x] **Phase 1: 6-DOF IK + orientation lock** — done 06-14, verified (pose servo, lock holds <0.03°).
- [x] **Grasp + geometry** — investigated 06-15; already reliable (29/29 pick+place), no tuning needed.
- [x] **Success detection** — done 06-15 (`/task_success`, ground-truth `TaskChecker`); also fixed spawn-on-target degenerate episodes.
- [x] **Phase 1 cont.:** settle-on-reset; replace busy-wait loop; launch-level orphan guard — all done 08-27.
- [x] **Phase 2: success-aware recording** — done 06-15 (`task_success` column + `success`/`n_success_frames` metadata; tags, never auto-discards).
- [x] **Phase 2: auto subtask labeling + manual review** — done 06-15 (`labeling.py` + `label_episode.py`; offline, correctable).
- [x] **Phase 2: config-driven cameras (+front/side, higher res)** — done 06-15. **PHASE 2 COMPLETE.**
- [x] **Phase 1 polish** — done 08-27 (settle 0.145 s; 1.00→~0.6 cores at RTF 1.000; launch guard + `on_exit=Shutdown`). **PHASE 1 COMPLETE.**
- [x] **Phase 3a: domain randomization** — done 08-28. Four axes (lighting, cameras, colours, object physics+geometry), opt-in, seed-reproducible, recorded in episode metadata. Ranges measured, not guessed. **100% pick+place under randomization.**
- [x] **Phase 3b: new arms & end-effectors** — done 08-28. UR5e + Robotiq 2F-85 vendored from
  Menagerie with an import-time namespacing script; four scenes ship (incl. the xarm7+robotiq
  cross-combination, which needed no code change). Both new rigs 29/29 pick+place, suite 12/12.
- [x] **`/joint_states` rate** — done 09-04. The ~7 Hz reading was a bad probe (real rate was
  111 Hz); the actual defect was the 32 ms camera render blocking the single-threaded executor
  every 100 ms. Rendering now runs on its own thread: **150.0 Hz, max gap 9.7 ms**, suite 12/12.
- [x] **Release/retract instability** — done 09-05. Root cause was commanding the EE below the
  floor (windup → lateral sweep), not a contact instability. Grasp height now clamped to a
  rig-measured ground clearance, plus an anti-windup band for teleop. `half_height` floor
  0.028 → **0.026**; the 1-D reliable span is now 0.016–0.042.
- [x] **Franka Emika Panda** — done 09-07. `panda_robotiq` ships, 29/29 first run, suite 13/13.
  Added `tools/solve_arm_home.py` on the way.
- [ ] **Possible follow-ons:** the Panda's own hand as a second EE (needs the two hand-added
  elements: `ee_site` + an off-axis `wrist_cam`); per-rig DR calibration (the Panda's ranges are
  inherited from `ur5e.yaml`, and `--seeds` is gripper-only); distractor objects; arm-dynamics
  randomization. The gripper's transport weakness at near-base targets (0.044–0.057 m misses) is
  now the accuracy limit worth attacking — and the Panda is a clean way to test whether it is
  rig-specific or systemic in the IK.
